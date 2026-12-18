#pragma once

#include <cta2045/device/message/Message.h>
#include <chrono>
#include <random>

// Section 6.1.5.2. Called only for discovery and the three periodic reads.
inline bool retryReadLink(const cea2045::ResponseCodes& result, int attempt)
{
    using namespace cea2045;
    return attempt < 4 && (result.responesCode == ResponseCode::NO_ACK_RECEIVED ||
        (result.responesCode == ResponseCode::NAK &&
         (result.nak == LinkLayerNakCode::INVALID_BYTE || result.nak == LinkLayerNakCode::CHECKSUM_ERROR)));
}

inline std::chrono::milliseconds readRetryDelay()
{
    static thread_local std::mt19937 generator(std::random_device{}());
    return std::chrono::milliseconds(std::uniform_int_distribution<int>(100, 2000)(generator));
}

// Keep the regular poll clock independent of retry delays. Only the service
// loop owns this state. No request is queued while waiting for the retry.
struct PeriodicRead
{
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    const char* command;
    const char* opcode1;
    const char* opcode2;
    std::chrono::seconds interval;
    Time next, retryAt{};
    unsigned generation = 0;
    int attempt = 0;
    cea2045::ResponseCodes failure{};

    PeriodicRead(const char* name, const char* op1, const char* op2, int seconds, Time start)
        : command(name), opcode1(op1), opcode2(op2), interval(seconds), next(start) {}

    bool pending() const { return attempt != 0; }
    bool due(Time now) const { return now >= (pending() ? retryAt : next); }

    void begin(Time now, unsigned reset)
    {
        if (!pending()) {
            next += interval;
            if (next <= now) next = now + interval;
            generation = reset;
        }
        ++attempt;
    }

    bool defer(const cea2045::ResponseCodes& result, Time now, std::chrono::milliseconds delay)
    {
        if (!retryReadLink(result, attempt) || now + delay >= next) return false;
        failure = result;
        retryAt = now + delay;
        return true;
    }
};
