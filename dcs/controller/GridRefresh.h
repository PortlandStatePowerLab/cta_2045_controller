#pragma once
#include "CtaEventLog.h"
#include "TemperatureReadbacks.h"
#include <cta2045/device/ICEA2045DeviceUCM.h>
#include <condition_variable>
#include <cmath>

class GridRefresh {
public:
    using Clock = std::chrono::steady_clock;
    using Device = cea2045::ICEA2045DeviceUCM;
    using Result = cea2045::ResponseCodes;
    struct Load {
        char command;
        unsigned argument, value, units;
        bool hasEfficiency;
        unsigned efficiency;
        Result send(Device& d) const {
            switch (command) {
            case 's': return d.basicShed(argument).get();
            case 'l': return d.basicLoadUp(argument).get();
            case 'g': return d.basicGridEmergency(argument).get();
            case 'c': return d.basicCriticalPeakEvent(argument).get();
            case 'e': return d.basicEndShed(argument).get();
            case 'p': return d.basicPowerLevel(argument).get();
            case 'a': return hasEfficiency
                ? d.intermediateSetAdvancedLoadUp(argument, value, units, efficiency).get()
                : d.intermediateSetAdvancedLoadUp(argument, value, units).get();
            default: throw std::invalid_argument("Unknown load command");
            }
        }
        Load remaining(unsigned elapsed) const {
            Load current = *this;
            const unsigned total = TemperatureReadbacks::durationSeconds(command, argument);
            if (total) {
                const unsigned left = elapsed < total ? total - elapsed : 0;
                current.argument = command == 'a' ? left / 60 : unsigned(std::sqrt(left / 2));
                if (!current.argument) current.command = 0;
            }
            return current;
        }
    };
    struct Price {
        bool known, grouped;
        unsigned char present, next, duration;
        Price remaining(unsigned elapsed) const {
            Price current = *this;
            if (grouped && duration && duration < 255) {
                const unsigned total = 2u * duration * duration;
                if (elapsed >= total) current.present = next;
                current.duration = elapsed >= total ? 0 : unsigned(std::sqrt((total - elapsed) / 2));
                current.grouped = current.duration != 0;
            }
            return current;
        }
        Result send(Device& d) const {
            return grouped ? d.basicRelativePriceGroup(present, next, duration).get()
                           : d.basicPresentRelativePrice(present).get();
        }
    };

    // The receive thread must never wait on an outbound request.
    void signal(bool sleep, Clock::time_point arrival = Clock::now()) {
        std::lock_guard<std::mutex> guard(state);
        sleeping = sleep;
        pending = !sleep;
        received = arrival;
        changed.notify_one();
    }
    bool paused() {
        std::lock_guard<std::mutex> guard(state);
        return sleeping || pending || refreshing;
    }
    void stop() {
        std::lock_guard<std::mutex> guard(state);
        stopped = true;
        changed.notify_one();
    }
    bool wait(Clock::time_point& deadline) {
        std::unique_lock<std::mutex> guard(state);
        refreshing = false;
        changed.wait(guard, [&]{ return pending || stopped; });
        if (stopped) return false;
        pending = false;
        refreshing = true;
        deadline = received + std::chrono::seconds(10);
        return true;
    }
    bool current(Clock::time_point deadline) {
        std::lock_guard<std::mutex> guard(state);
        return !stopped && !sleeping && !pending && Clock::now() < deadline;
    }

    Result command(Device& d, Load request, const std::string& eventId = {}) {
        std::lock_guard<std::mutex> guard(outgoing);
        return sendLoad(d, request, eventId, false);
    }
    Result setPrice(Device& d, Price request) {
        std::lock_guard<std::mutex> guard(outgoing);
        const auto start = Clock::now();
        auto result = request.send(d);
        if (result.responesCode == cea2045::ResponseCode::OK) {
            price = request;
            priceStart = start;
        }
        return result;
    }
    Result found(Device& d) {
        std::lock_guard<std::mutex> guard(outgoing);
        auto result = d.basicOutsideCommConnectionStatus(cea2045::OutsideCommuncatonStatusCode::Found).get();
        if (result.responesCode == cea2045::ResponseCode::OK) connectionKnown = true;
        return result;
    }
    bool connected() {
        std::lock_guard<std::mutex> guard(outgoing);
        return connectionKnown;
    }
    template<class Report>
    void replay(Device& d, Clock::time_point deadline, Report report) {
        std::lock_guard<std::mutex> guard(outgoing);
        if (current(deadline)) {
            if (loadUncertain) {
                logCtaEvent("command_skipped", "internal", "load_control", "load_state_unknown",
                    "", "execution=unknown", loadEventId, "wake_refresh");
            } else if (load.command) {
                const auto active = load.remaining(elapsed(loadStart));
                if (active.command)
                    report("load_control", active.argument, sendLoad(d, active, loadEventId, true));
            }
        }
        auto rates = price.remaining(elapsed(priceStart));
        if (rates.known && current(deadline))
            report("relative_price", rates.present, rates.send(d));
    }
private:
    // Only an explicit rejection or a local block leaves prior knowledge intact.
    // A response length error, generic error or reserved status cannot establish
    // whether the SGD changed its load (Table 11-3).
    static bool rejectedOrBlocked(const Result& result) {
        using cea2045::ResponseCode;
        switch (result.responesCode) {
        case ResponseCode::NAK:
        case ResponseCode::APPLICATION_NAK:
        case ResponseCode::PAYLOAD_TOO_LARGE:
        case ResponseCode::PAYLOAD_NOT_NEGOTIATED:
        case ResponseCode::MESSAGE_TYPE_UNSUPPORTED:
        case ResponseCode::CAPABILITY_UNKNOWN:
        case ResponseCode::CAPABILITY_UNSUPPORTED:
            return true;
        case ResponseCode::OK:
            if (!result.hasIntermediateResponseCode) return false;
            switch (result.intermediateResponseCode) {
            case 1: case 2: case 3: case 5: case 7: case 8: return true;
            default: return false;
            }
        default: return false;
        }
    }

    // Caller holds outgoing through the exchange. A Wake arriving during a
    // replacement must see its outcome before deciding what to refresh.
    Result sendLoad(Device& d, Load request, const std::string& eventId, bool refresh) {
        const auto start = Clock::now();
        Result result{};
        try {
            result = request.send(d);
        } catch (...) {
            forgetLoad(eventId);
            throw;
        }
        if (result.responesCode == cea2045::ResponseCode::OK &&
            (request.command != 'a' || (result.hasIntermediateResponseCode && !result.intermediateResponseCode))) {
            if (!refresh) {
                load = request.command == 'e' ? Load{} : request;
                loadUncertain = false;
                loadEventId = eventId;
                loadStart = start;
            }
        } else if (!rejectedOrBlocked(result)) {
            forgetLoad(eventId);
        }
        return result;
    }

    void forgetLoad(const std::string& eventId) {
        load = Load{};
        loadUncertain = true;
        loadEventId = eventId;
    }

    static unsigned elapsed(Clock::time_point start) {
        return std::chrono::duration_cast<std::chrono::seconds>(Clock::now() - start).count();
    }
    std::mutex state, outgoing;
    std::condition_variable changed;
    bool sleeping = false, pending = false, refreshing = false, stopped = false;
    bool connectionKnown = false;
    Clock::time_point received, loadStart, priceStart;
    Load load{};
    bool loadUncertain = false;
    std::string loadEventId;
    Price price{};
};
