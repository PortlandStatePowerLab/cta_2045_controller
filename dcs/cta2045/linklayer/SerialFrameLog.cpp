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
    std::vector<unsigned char> bytes;
    int requested;
    bool keyed;
    bool originalChecksumValid;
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

void writeFrame(std::ostream& out, const Frame& f, bool& maskDiscarded)
{
    const auto& b = f.bytes;
    const size_t n = b.size();
    const bool discarded = f.status == "discarded";
    const bool link = !discarded && n && (b[0] == 6 || b[0] == 0x15);
    const bool header = !discarded && !link && n >= 4;
    const size_t length = header ? (b[2] << 8) | b[3] : 0;
    const bool full = header && length + 6 == n;
    const char* type = "unknown";
    if (link) type = b[0] == 6 ? "ack" : "nak";
    else if (!discarded && n >= 2 && b[0] == 8)
        type = b[1] == 1 ? "basic" : b[1] == 2 ? "intermediate" : b[1] == 3 ? "data_link" : "unknown";

    // Public logs must exclude vendor, model, serial, revision and firmware.
    // A damaged device-information frame may lack a reliable payload boundary.
    const bool possibleInfo = n >= 2 && b[0] == 8 && b[1] == 2 &&
        (n < 5 || b[4] == 1) && (n < 6 || b[5] == 0x81);
    if (!f.tx && !discarded)
        maskDiscarded = possibleInfo && f.status == "invalid_length";
    const bool continuation = discarded && maskDiscarded;
    const size_t privateStart = continuation ? 0 : 7;
    const size_t privateEnd = full ? n - 2 : n;
    const bool privateBytes = continuation || (possibleInfo && privateEnd > privateStart);
    const auto hex = [&](size_t start, size_t end) {
        std::ostringstream value;
        value << std::uppercase << std::hex << std::setfill('0');
        for (size_t i = start; i < end && i < n; ++i) {
            if (i != start) value << ' ';
            if ((privateBytes && i >= privateStart && i < privateEnd) || (f.keyed && i >= 8))
                value << "XX";
            else
                value << std::setw(2) << unsigned(b[i]);
        }
        return value.str();
    };
    const size_t end = header ? std::min(n, length + 4) : 0;
    out << timestamp(f.time) << ',' << f.sequence << ',' << (f.tx ? "TX" : "RX") << ','
        << type << ',' << (discarded ? "" : hex(0, 1)) << ',' << (discarded ? "" : hex(1, 2))
        << ',' << (header ? std::to_string(length) : "") << ','
        << (end >= 5 ? hex(4, 5) : "") << ',' << (end >= 6 ? hex(5, 6) : "") << ','
        << hex(4, end) << ',' << (full ? hex(n - 2, n) : "") << ','
        << (full ? ((f.keyed ? f.originalChecksumValid : Checksum::validate(b.data(), n)) ? "true" : "false") : "") << ','
        << n << ',' << hex(0, n) << ',' << f.status << ','
        << (f.tx ? std::to_string(f.requested) : "") << ',' << (privateBytes || f.keyed ? "true" : "false") << '\n';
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
    unsigned long long sequence = 0;

    void drain()
    {
        bool maskDiscarded = false;
        std::unique_lock<std::mutex> lock(mutex);
        while (running || !queue.empty()) {
            ready.wait(lock, [&]{ return !running || !queue.empty(); });
            if (queue.empty()) break;
            Frame frame = std::move(queue.front());
            queue.pop_front();
            lock.unlock();
            writeFrame(output, frame, maskDiscarded);
            output.flush();
            lock.lock();
            if (!output) {
                std::cerr << "Serial frame recording failed at sequence " << frame.sequence << ": " << path << '\n';
                running = false;
                queue.clear();
                break;
            }
        }
    }
public:
    ~Writer() { close(); }
    bool open()
    {
        close();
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
            return false;
        }
        sequence = 0;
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
            std::cerr << "Serial frame recording stopped: write queue full at sequence " << sequence << '\n';
            return;
        }
        // Keep activation keys and their checksum out of the queue and both hex columns.
        const bool keyed = count > 8 && bytes[0] == 8 && bytes[1] == 2 &&
            bytes[4] == 0x0A && bytes[5] == 1 && (bytes[2] != 0 || bytes[3] > 4);
        const unsigned visible = keyed ? 8 : count;
        queue.push_back({Clock::now(), ++sequence, tx, status, {bytes, bytes + visible}, requested,
            keyed, keyed && Checksum::validate(bytes, count)});
        if (keyed) queue.back().bytes.resize(count);
        ready.notify_one();
    }
};
Writer writer;
}

bool start() { return writer.open(); }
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
