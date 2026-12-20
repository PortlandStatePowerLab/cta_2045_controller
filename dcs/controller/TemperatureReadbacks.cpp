#include "TemperatureReadbacks.h"
#include "CtaEventLog.h"
#include "IntermediateResponseCode.h"
#include "UCMImpl.h"
#include <cta2045/device/ICEA2045DeviceUCM.h>
#include <algorithm>
#include <utility>

using namespace cea2045;
using namespace std;

static bool accepted(const ResponseCodes& result)
{
    return result.responesCode == ResponseCode::OK &&
        (!result.hasIntermediateResponseCode || result.intermediateResponseCode == 0);
}

unsigned TemperatureReadbacks::durationSeconds(char command, unsigned arg)
{
    if (command == 'y') return 60 * arg;
    if (command == 'a')
        return arg && arg < 0xffff ? 60 * arg : 0;
    if (string("slcg").find(command) != string::npos && arg && arg < 255)
        return 2 * arg * arg;
    return 0;
}

// Caller holds mutex. Take ownership before growing the vector.
void TemperatureReadbacks::enqueue(TemperatureCheck check)
{
    pending.push_back(PendingCheck(new TemperatureCheck(std::move(check))));
}

void TemperatureReadbacks::command(const ResponseCodes& result, char cmd, unsigned arg,
    const string& id, Clock::time_point now)
{
    if (!accepted(result) || string("aslcgepyY").find(cmd) == string::npos) return;
    lock_guard<std::mutex> guard(mutex);
    // Replacement events cancel the old observation and its predicted recovery.
    // Independent SET verification remains pending until termination.
    pending.erase(remove_if(pending.begin(), pending.end(), [cmd](const PendingCheck& c) {
        return cmd == 'e' || (c->first < 0 && c->offset < 0);
    }), pending.end());
    const auto due = now + chrono::seconds(30);
    enqueue({due, cmd == 'e' ? "post_run_normal" :
        cmd == 'Y' ? "post_termination" : "post_command", id});
    const unsigned duration = durationSeconds(cmd, arg);
    if (duration)
        enqueue({due + chrono::seconds(duration), "event_expiration", id});
}

void TemperatureReadbacks::configuration(const ResponseCodes& result, TemperatureCheck check)
{
    if (!accepted(result) || !result.hasIntermediateResponseCode) return;
    lock_guard<std::mutex> guard(mutex);
    pending.erase(remove_if(pending.begin(), pending.end(), [&](const PendingCheck& old) {
        return (check.first >= 0 && old->first >= 0) ||
            (check.offset >= 0 && old->offset >= 0 && check.target == old->target);
    }), pending.end());
    check.due += chrono::seconds(30);
    enqueue(std::move(check));
}

bool TemperatureReadbacks::take(TemperatureCheck& check, Clock::time_point now)
{
    lock_guard<std::mutex> guard(mutex);
    auto it = min_element(pending.begin(), pending.end(), [](const PendingCheck& a, const PendingCheck& b) {
        return a->due < b->due;
    });
    if (it == pending.end() || (*it)->due > now) return false;
    check = std::move(**it);
    pending.erase(it);
    return true;
}

void TemperatureReadbacks::runDue(ICEA2045DeviceUCM& dev)
{
    TemperatureCheck check(Clock::now(), "", "");
    if (take(check, Clock::now())) pair(dev, check);
}

bool TemperatureReadbacks::offsetEnabled()
{
    if (!peer) return offsets;
    unsigned current;
    const int support = peer->offsetSupport(&current);
    // Interactive bitmap verification can refresh Device Information outside
    // rediscovery. Adopt its bit 3 on the service thread without adding polls.
    if (current != offsetRevision)
    {
        offsetRevision = current;
        offsets = support == 1;
    }
    return offsets;
}

void TemperatureReadbacks::rediscovered(UCMImpl& ucm)
{
    peer = &ucm;
    setpoints = true;
    offsets = ucm.offsetSupport(&offsetRevision) != 0;
    lock_guard<std::mutex> guard(mutex);
    enqueue({Clock::now(), "rediscovery", ""});
}

void TemperatureReadbacks::baseline(ICEA2045DeviceUCM& dev, UCMImpl& ucm)
{
    TemperatureCheck check(Clock::now(), "startup_baseline", "");
    peer = &ucm;
    const int capability = ucm.offsetSupport(&offsetRevision);
    offsets = capability != 0;
    ucm.finishStartupSetpoints(query(dev, check, true));
    if (!offsetEnabled()) return;
    const auto current = query(dev, check, false);
    if (capability < 0 && current != "success") offsets = false;
    if (offsetEnabled() && capability == 1)
    {
        check.target = SHED;
        check.source = "startup_shed_offset";
        query(dev, check, false);
        if (!offsetEnabled()) return;
        check.target = CPP;
        check.source = "startup_cpp_offset";
        query(dev, check, false);
    }
}

void TemperatureReadbacks::pair(ICEA2045DeviceUCM& dev, const TemperatureCheck& check)
{
    if (setpoints) query(dev, check, true);
    if (offsetEnabled()) query(dev, check, false);
}

string TemperatureReadbacks::query(ICEA2045DeviceUCM& dev, const TemperatureCheck& check, bool sp)
{
    const string name = sp ? "get_setpoints" : "get_temperature_offset";
    const string arg = !sp && check.target >= 0 ? to_string(check.target) : "";
    const string op = sp ? "3" : "2";
    logCtaEvent("query_sent", "outbound", name, "pending", arg, "", check.eventId, check.source, "3", op);
    try
    {
        const auto result = sp ? dev.intermediateGetSetPoint().get() :
            check.target < 0 ? dev.intermediateGetTemperatureOffset().get() :
            dev.intermediateGetTemperatureOffset(static_cast<unsigned char>(check.target)).get();
        const auto status = queryCompletion(result);
        const auto code = result.intermediateResponseCode;
        const auto rc = result.responesCode;
        if (rc == ResponseCode::MESSAGE_TYPE_UNSUPPORTED || rc == ResponseCode::PAYLOAD_NOT_NEGOTIATED ||
            (rc == ResponseCode::NAK && result.nak == LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE))
            setpoints = offsets = false;
        else if (sp || check.target < 0)
        {
            if ((result.hasIntermediateResponseCode && code == 1) ||
                (rc == ResponseCode::NAK && result.nak == LinkLayerNakCode::REQUEST_NOT_SUPPORTED))
                (sp ? setpoints : offsets) = false;
        }

        const auto& p = result.temperaturePayload;
        TemperatureRawFields raw;
        string offset, unit, target, details;
        if (accepted(result) && sp && (p.size() == 8 || p.size() == 10))
        {
            const auto word = [&](unsigned i) { return (p[i] << 8) | p[i + 1]; };
            raw.setpointDeviceType = to_string(word(3));
            raw.setpointUnitsRaw = to_string(p[5]);
            raw.setpointUnit = p[5] == 0 ? "F" : p[5] == 1 ? "C" : "";
            raw.setpoint1Raw = to_string(word(6));
            if (p.size() == 10) raw.setpoint2Raw = to_string(word(8));
            if (check.first >= 0)
            {
                const bool match = check.deviceType == word(3) && check.units == p[5] && (check.first == 0x8000 || check.first == word(6)) &&
                    (check.second == 0x8000 || (p.size() == 10 && check.second == word(8)));
                details = match ? "verification=match" : "verification=mismatch";
            }
        }
        if (accepted(result) && !sp && (p.size() == 5 || p.size() == 6))
        {
            offset = to_string(p[3]);
            unit = p[4] == 0 ? "F" : "C";
            if (p.size() == 6) target = to_string(p[5]);
            if (check.offset >= 0)
                details = check.offset == p[3] && check.units == p[4] ?
                    "verification=match" : "verification=mismatch";
        }
        logCtaEvent("query_completed", "outbound", name, status, arg, details, check.eventId,
            check.source, "3", op, "", "", "", "",
            result.hasIntermediateResponseCode ? to_string(code) : "",
            result.hasIntermediateResponseCode ? intermediateResponseCodeName(code) : "",
            "", "", offset, unit, target, raw);
        return status;
    }
    catch (const exception& error)
    {
        logCtaEvent("query_exception", "outbound", name, "error", arg, error.what(),
            check.eventId, check.source, "3", op);
        return "exception";
    }
}

const char* responseCodeName(ResponseCode code)
{
	switch (code)
	{
	case ResponseCode::OK: return "ok";
	case ResponseCode::TIMEOUT: return "timeout";
	case ResponseCode::BAD_CRC: return "bad_crc";
	case ResponseCode::INVALID_RESPONSE: return "invalid_response";
	case ResponseCode::NO_ACK_RECEIVED: return "no_ack_received";
	case ResponseCode::NAK: return "nak";
	case ResponseCode::APPLICATION_NAK: return "application_nak";
	case ResponseCode::CAPABILITY_UNKNOWN: return "capability_unknown";
	case ResponseCode::REBOOT_PENDING: return "reboot_pending";
	case ResponseCode::CAPABILITY_UNSUPPORTED: return "capability_unsupported";
	case ResponseCode::MESSAGE_TYPE_UNSUPPORTED: return "message_type_unsupported";
	case ResponseCode::PAYLOAD_NOT_NEGOTIATED: return "payload_not_negotiated";
	case ResponseCode::PAYLOAD_TOO_LARGE: return "payload_too_large";
	case ResponseCode::INTER_MESSAGE_TIMEOUT: return "inter_message_timeout";
	case ResponseCode::SERIAL_DISCONNECTED: return "serial_disconnected";
	case ResponseCode::SEND_ERROR: return "send_error";
	}
	return "unknown";
}

string queryCompletion(const ResponseCodes& result)
{
    if (result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode)
        return intermediateResponseCodeName(result.intermediateResponseCode);
    return responseCodeName(result.responesCode);
}
