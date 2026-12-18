#pragma once

#include "CtaEventLog.h"
#include "TemperatureReadbacks.h"
#include <cta2045/device/ICEA2045DeviceUCM.h>

// Driven by the service loop after scheduled commands and normal polling.
// At most one discovery request is outstanding. No waits on the scheduler thread.
class Rediscovery
{
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using Code = cea2045::ResponseCode;
    enum class Step { Idle, DataLink, Payload, Intermediate, Information };
    Step step = Step::Idle;
    unsigned generation;
    unsigned attempts = 0;
    bool retry;
    Time earliest;
    std::future<cea2045::ResponseCodes> pending;

    const char* command() const
    {
        switch (step)
        {
        case Step::DataLink: return "support_data_link_messages";
        case Step::Payload: return "query_max_payload";
        case Step::Intermediate: return "support_intermediate_messages";
        case Step::Information: return "device_information";
        default: return "rediscovery";
        }
    }

    void finish(const std::string& status, bool again, Time now)
    {
        logCtaEvent("rediscovery_completed", "internal", "rediscovery", status,
            std::to_string(attempts), again ? "retry_in_seconds=60" : "", "", "rediscovery");
        step = Step::Idle;
        retry = again;
        earliest = now + std::chrono::minutes(1);
    }

public:
    Rediscovery(unsigned initial, bool startupRetry, Time now = Clock::now())
        : generation(initial), retry(startupRetry), earliest(now + std::chrono::minutes(1)) {}

    static bool temporary(Code code)
    {
        return code == Code::NO_ACK_RECEIVED || code == Code::TIMEOUT ||
            code == Code::INVALID_RESPONSE || code == Code::BAD_CRC || code == Code::SEND_ERROR;
    }

    // True once when Intermediate service is usable again.
    bool poll(cea2045::ICEA2045DeviceUCM& device, unsigned restored, Time now = Clock::now())
    {
        if (step == Step::Idle)
        {
            if (!retry && restored == generation) return false;
            if (now < earliest && (attempts || restored == generation)) return false;
            generation = restored;
            step = Step::DataLink;
            logCtaEvent("rediscovery_started", "internal", "rediscovery", "pending",
                std::to_string(++attempts), "", "", "rediscovery");
        }
        try
        {
            if (pending.valid())
            {
                if (pending.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
                    return false;
                const auto reply = pending.get();
                const auto code = reply.responesCode;
                const auto status = queryCompletion(reply);
                logCtaEvent("query_completed", "outbound", command(), status, "", "", "",
                    "rediscovery", "", "", code == Code::NAK ? std::to_string(static_cast<int>(reply.nak)) : "",
                    "", "", "", reply.hasIntermediateResponseCode ? std::to_string(reply.intermediateResponseCode) : "",
                    reply.hasIntermediateResponseCode ? status : "");
                const bool unsupported = code == Code::MESSAGE_TYPE_UNSUPPORTED ||
                    (code == Code::NAK && (reply.nak == cea2045::LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE ||
                                         reply.nak == cea2045::LinkLayerNakCode::REQUEST_NOT_SUPPORTED));
                if (step == Step::Information)
                {
                    const bool usable = code == Code::OK || unsupported;
                    finish(usable && code == Code::OK && !reply.intermediateResponseCode ?
                        "success" : usable ? "device_information_unavailable" : status, !usable && temporary(code), now);
                    return usable;
                }
                if (code != Code::OK)
                {
                    finish(unsupported ? "unsupported" : status, !unsupported && code != Code::REBOOT_PENDING, now);
                    return false;
                }
                step = step == Step::DataLink ? Step::Payload :
                    step == Step::Payload ? Step::Intermediate : Step::Information;
            }
            logCtaEvent("query_sent", "outbound", command(), "pending", "", "", "", "rediscovery");
            switch (step)
            {
            case Step::DataLink: pending = device.querySuportDataLinkMessages(); break;
            case Step::Payload: pending = device.queryMaxPayload(); break;
            case Step::Intermediate: pending = device.querySuportIntermediateMessages(); break;
            case Step::Information: pending = device.intermediateGetDeviceInformation(); break;
            default: break;
            }
        }
        catch (const std::exception& error)
        {
            logCtaEvent("query_exception", "outbound", command(), "error", "", error.what(), "", "rediscovery");
            finish("error", true, now);
        }
        return false;
    }
};
