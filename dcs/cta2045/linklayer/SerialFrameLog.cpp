#include "SerialFrameLog.h"
#include "../util/Checksum.h"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <utility>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>
#include <sys/stat.h>

namespace cea2045 {
namespace SerialFrameLog {
namespace {
using Clock = std::chrono::system_clock;
struct Frame {
    Clock::time_point time;
    unsigned long long sequence;
    bool tx;
    std::string status;
    std::vector<unsigned char> bytes; // Only the public prefix enters the queue.
    unsigned count;
    int requested;
    bool checksumValid;
};

std::string timestamp(Clock::time_point time)
{
    const auto seconds = Clock::to_time_t(time);
    std::tm local{};
    localtime_r(&seconds, &local);
    char zone[8]{};
    std::strftime(zone, sizeof(zone), "%z", &local);
    std::string offset(zone);
    if (offset.size() == 5) offset.insert(3, ":");
    std::ostringstream out;
    out << std::put_time(&local, "%Y-%m-%dT%H:%M:%S") << '.'
        << std::setw(3) << std::setfill('0')
        << std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count() % 1000
        << offset;
    return out.str();
}

// Table 12-1 and section 13. The logger must never interpret opaque
// pass-through data as opcodes, even when the frame has a bad checksum.
unsigned publicPrefix(const unsigned char* b, unsigned n, bool valid)
{
    if (n < 2) return n;
    const unsigned length = n >= 4 ? (unsigned(b[2]) << 8) | b[3] : 0;
    if (b[0] == 9)
        return valid && length == 0 ? n : std::min(n, 4u);
    if (b[0] != 8) return n;
    if (b[1] == 4)
    {
        if (valid && length == 0) return n; // Message Type Supported probe
        if (n <= 4) return n;
        if (length == 0) return 4;
        const unsigned opcode = b[4];
        if (length == 1 || n == 5 || opcode < 1 || opcode > 8) return 5;
        const bool selector = opcode <= 3 || opcode == 6 || opcode == 8;
        if (b[5] > (selector ? 1 : 0)) return 5;
        // Only the defined two-byte control messages have a public checksum.
        return valid && length == 2 && opcode >= 4 ? n : 6;
    }
    if (b[1] == 2 && n >= 6)
    {
        if (b[4] == 1 && b[5] == 0x81 && !(valid && length == 3))
            return std::min(n, 7u); // Device Information reply
        if (b[4] == 0x0A && b[5] == 1 && !(valid && length == 4))
            return std::min(n, 8u); // Set Activation Status with a key
    }
    return n;
}

void writeFrame(std::ostream& out, const Frame& f)
{
    const auto& b = f.bytes;
    const size_t n = f.count;
    const bool hidden = b.empty() && n != 0;
    const bool link = !hidden && n && (b[0] == 6 || b[0] == 0x15);
    const bool header = !hidden && !link && n >= 4;
    const size_t length = header ? (b[2] << 8) | b[3] : 0;
    const bool full = header && length + 6 == n;
    const bool passThrough = !hidden && n >= 2 && b[0] == 9;
    const char* type = "unknown";
    if (link) type = b[0] == 6 ? "ack" : "nak";
    else if (passThrough) type = "pass_through";
    else if (!hidden && n >= 2 && b[0] == 8)
        type = b[1] == 1 ? "basic" : b[1] == 2 ? "intermediate" :
            b[1] == 3 ? "data_link" : b[1] == 4 ? "commissioning" : "unknown";

    const auto hex = [&](size_t start, size_t end) {
        std::ostringstream value;
        value << std::uppercase << std::hex << std::setfill('0');
        for (size_t i = start; i < end && i < n; ++i) {
            if (i != start) value << ' ';
            if (i >= b.size())
                value << "XX";
            else
                value << std::setw(2) << unsigned(b[i]);
        }
        return value.str();
    };
    const size_t end = header ? std::min(n, length + 4) : 0;
    out << timestamp(f.time) << ',' << f.sequence << ',' << (f.tx ? "TX" : "RX") << ','
        << type << ',' << (hidden ? "" : hex(0, 1)) << ',' << (hidden ? "" : hex(1, 2))
        << ',' << (header ? std::to_string(length) : "") << ','
        << (!passThrough && end >= 5 ? hex(4, 5) : "") << ',' << (!passThrough && end >= 6 ? hex(5, 6) : "") << ','
        << hex(4, end) << ',' << (full ? hex(n - 2, n) : "") << ','
        << (full ? (f.checksumValid ? "true" : "false") : "") << ','
        << n << ',' << hex(0, n) << ',' << f.status << ','
        << (f.tx ? std::to_string(f.requested) : "") << ',' << (b.size() < n ? "true" : "false") << '\n';
}

// Keep filesystem writes off the serial thread, including the time-critical ACK path.
class Writer {
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<Frame> queue;
    std::thread worker;
    std::ofstream output;
    std::string path;
    bool running = false;
    FailureHandler onFailure = nullptr;
    bool overflow = false;
    bool maskContinuation = false;
    unsigned long long sequence = 0;

    void drain()
    {
        std::unique_lock<std::mutex> lock(mutex);
        while (running || !queue.empty()) {
            ready.wait(lock, [&]{ return !running || !queue.empty(); });
            // Keep event-file I/O off the serial thread and outside the queue lock.
            if (overflow) {
                overflow = false;
                const auto lastQueued = sequence;
                lock.unlock();
                if (onFailure) onFailure("queue_full", lastQueued);
                lock.lock();
            }
            if (queue.empty()) break;
            Frame frame = std::move(queue.front());
            queue.pop_front();
            lock.unlock();
            writeFrame(output, frame);
            output.flush();
            lock.lock();
            if (!output) {
                std::cerr << "Serial frame recording failed at sequence " << frame.sequence << ": " << path << '\n';
                running = false;
                queue.clear();
                lock.unlock();
                if (onFailure) onFailure("write_failed", frame.sequence);
                break;
            }
        }
    }
public:
    ~Writer() { close(); }
    bool open(FailureHandler handler)
    {
        close();
        onFailure = handler;
        overflow = false;
        const char* events = std::getenv("CTA_EVENT_LOG_PATH");
        const char* configured = std::getenv("CTA_SERIAL_FRAME_LOG_PATH");
        std::string base = events && *events ? events : "logs/cta_events.csv";
        if ((!events || !*events) && (!configured || !*configured)) mkdir("logs", 0755);
        path = configured && *configured ? configured :
            base.substr(0, base.find_last_of('/') + 1) + "cta_serial_frames.csv";
        output.open(path, std::ios::app | std::ios::ate);
        if (output && output.tellp() == 0)
            output << "timestamp_pacific,sequence_number,direction,message_type,message_type_1,message_type_2,"
                      "payload_length,opcode1,opcode2,payload_hex,checksum_hex,checksum_valid,frame_length,"
                      "frame_hex,frame_status,requested_length,redacted\n";
        output.flush();
        if (!output) {
            std::cerr << "Cannot start serial frame recording: " << path << '\n';
            if (onFailure) onFailure("open_failed", 0);
            return false;
        }
        sequence = 0;
        maskContinuation = false;
        running = true;
        worker = std::thread(&Writer::drain, this);
        return true;
    }
    void close()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            running = false;
        }
        ready.notify_one();
        if (worker.joinable()) worker.join();
        if (output.is_open()) output.close();
    }
    void add(bool tx, const unsigned char* bytes, unsigned count, const char* status, int requested = 0)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (!running) return;
        if (queue.size() >= 4096) {
            running = false;
            overflow = true;
            ready.notify_one();
            std::cerr << "Serial frame recording stopped: write queue full at sequence " << sequence << '\n';
            return;
        }
        const std::string state(status);
        const bool discarded = state == "discarded";
        const bool full = !discarded && count >= 6 &&
            ((unsigned(bytes[2]) << 8) | bytes[3]) + 6 == count;
        const bool valid = full && Checksum::validate(bytes, count);
        unsigned visible = publicPrefix(bytes, count, valid);
        if (!tx)
        {
            // A truncated sensitive frame can leave bytes that look like a new
            // header. Resume normal recording only at a verified frame boundary.
            const bool sensitive = count && (bytes[0] == 9 || (bytes[0] == 8 &&
                (count == 1 || bytes[1] == 4 || (bytes[1] == 2 &&
                (count < 5 || bytes[4] == 1 || bytes[4] == 0x0A)))));
            if (discarded || (maskContinuation && !valid)) visible = 0;
            if (valid) maskContinuation = false;
            else if (sensitive) maskContinuation = true;
        }
        queue.push_back({Clock::now(), ++sequence, tx, state, {bytes, bytes + visible},
            count, requested, valid});
        ready.notify_one();
    }
};
Writer writer;
}

bool start(FailureHandler handler) { return writer.open(handler); }
void stop() { writer.close(); }
void received(const unsigned char* bytes, unsigned count, const char* status)
{
    if (count) writer.add(false, bytes, count, status);
}
void transmitted(const unsigned char* bytes, int requested, int written)
{
    writer.add(true, bytes, written > 0 ? std::min(requested, written) : 0,
        written < 0 ? "write_error" : written != requested ? "short_write" : "complete", requested);
}
}
}
