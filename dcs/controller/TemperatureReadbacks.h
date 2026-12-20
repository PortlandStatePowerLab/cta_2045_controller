#pragma once
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <cta2045/device/message/Message.h>

namespace cea2045 { class ICEA2045DeviceUCM; }
class UCMImpl;

const char* responseCodeName(cea2045::ResponseCode code);
std::string queryCompletion(const cea2045::ResponseCodes& result);

struct TemperatureCheck {
    using Clock = std::chrono::steady_clock;
    Clock::time_point due;
    std::string source, eventId;
    int target = -1;
    int offset = -1;
    int units = -1;
    int deviceType = -1, first = -1, second = -1;
    TemperatureCheck(Clock::time_point when, std::string why, std::string id)
        : due(when), source(why), eventId(id) {}
};

class TemperatureReadbacks {
    using Clock = TemperatureCheck::Clock;
    std::mutex mutex;
    // Keep 64-bit deadlines in stable records. On 32-bit ARM, passing iterators
    // over the aligned records by value crosses a GCC 7.1 ABI change.
    using PendingCheck = std::unique_ptr<TemperatureCheck>;
    std::vector<PendingCheck> pending;
    void enqueue(TemperatureCheck check);
    // Only the service loop performs queries after startup, until it joins at shutdown.
    bool setpoints = true, offsets = true;
    // The session owns the UCM for the lifetime of automatic readbacks.
    // Standalone manual reads have no discovery prerequisite.
    UCMImpl* peer = nullptr;
    unsigned offsetRevision = 0;
    bool offsetEnabled();
    std::string query(cea2045::ICEA2045DeviceUCM&, const TemperatureCheck&, bool setpoint);
public:
    void rediscovered(UCMImpl&);
    void baseline(cea2045::ICEA2045DeviceUCM&, UCMImpl&);
    static unsigned durationSeconds(char command, unsigned argument);
    void command(const cea2045::ResponseCodes&, char command, unsigned argument,
        const std::string& id, Clock::time_point now = Clock::now());
    void configuration(const cea2045::ResponseCodes&, TemperatureCheck check);
    bool take(TemperatureCheck&, Clock::time_point now);
    void runDue(cea2045::ICEA2045DeviceUCM&);
    void pair(cea2045::ICEA2045DeviceUCM&, const TemperatureCheck&);
    bool enabled() { return setpoints || offsetEnabled(); }
};
