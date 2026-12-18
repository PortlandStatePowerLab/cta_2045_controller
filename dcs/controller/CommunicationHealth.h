#pragma once

#include <atomic>
#include <chrono>
#include <string>
#include <cta2045/message/ConvertEnums.h>
#include "CtaEventLog.h"

// One instance per UCM session. Only the serial worker updates it.
class CommunicationHealth
{
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using Signal = cea2045::CommunicationSignal;

    explicit CommunicationHealth(Time start = Clock::now()) : lastContact(start) {}

    // The service loop consumes this generation without touching worker-owned timers.
    unsigned recoveryGeneration() const { return generation.load(); }

    // Consume exactly once, even if contact returns between serial worker polls.
    bool takeSilenceReset(Time now = Clock::now())
    {
        observe(Signal::Tick, now);
        const bool due = resetPending;
        resetPending = false;
        return due;
    }

    void observe(Signal signal, Time now = Clock::now())
    {
        // Check before updating contact so even a late first frame records the gap.
        if (!silent && now - lastContact > std::chrono::minutes(15))
        {
            silent = true;
            resetPending = true;
            if (!failures) troubleSince = lastContact;
            record("communication_lost", "silence_over_15_minutes", now);
        }
        switch (signal)
        {
        case Signal::Tick:
            return;
        case Signal::SendError:
        case Signal::NoAck:
            if (++failures == 1 && !silent)
            {
                troubleSince = now;
                record("communication_degraded", signal == Signal::NoAck ? "no_ack" : "send_error", now);
            }
            return;
        case Signal::ResponseTimeout:
            if (++timeouts == 1)
                record("response_missing", "timeout", now);
            return;
        default:
            break;
        }

        const char* source = signal == Signal::LinkAck ? "link_ack" :
            signal == Signal::LinkNak ? "link_nak" :
            signal == Signal::ApplicationSuccess ? "application_success" : "valid_frame";
        if (silent || failures)
        {
            // Ignore an isolated missed ACK amid otherwise normal exchanges.
            if (silent || failures >= 2 || now - lastContact >= std::chrono::seconds(30))
                ++generation;
            lastRestored = now;
            ++restorations;
            record("communication_restored", source, now);
        }
        else if (!contacted)
            record("communication_established", source, now);

        contacted = true;
        lastContact = now;
        silent = false;
        failures = 0;
        if (signal == Signal::ApplicationSuccess)
        {
            if (timeouts) record("response_restored", source, now);
            timeouts = 0;
            lastApplication = now;
            applicationSeen = true;
        }
    }

private:
    static std::string elapsed(Time now, Time then)
    {
        return std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(now - then).count());
    }

    void record(const char* event, const char* reason, Time now) const
    {
        std::string details = "silence_ms=" + elapsed(now, lastContact)
            + " prior_contact=" + (contacted ? "yes" : "no")
            + " link_failures=" + std::to_string(failures)
            + " reply_timeouts=" + std::to_string(timeouts)
            + " last_application_ms_ago=" + (applicationSeen ? elapsed(now, lastApplication) : "none")
            + " restorations=" + std::to_string(restorations);
        if (silent || failures) details += " trouble_ms=" + elapsed(now, troubleSince);
        if (restorations) details += " last_restore_ms_ago=" + elapsed(now, lastRestored);
        logCtaEvent(event, "internal", "communication_health", reason, "", details, "", "controller");
    }

    std::atomic<unsigned> generation{0};
    Time lastContact, lastApplication{}, troubleSince{}, lastRestored{};
    unsigned failures = 0, timeouts = 0, restorations = 0;
    bool resetPending = false;
    bool contacted = false, applicationSeen = false, silent = false;
};
