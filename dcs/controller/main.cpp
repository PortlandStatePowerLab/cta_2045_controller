/*
 * ref: https://github.com/epri-dev/CTA-2045-UCM-CPP-Library.git
 * author: Midrar Adham
 */

#include "UCMImpl.h"
#include <poll.h>
#include "CtaEventLog.h"
#include "CommandOutcome.h"
#include "CapabilityComparison.h"
#include "CtaUtcClock.h"
#include "IntermediateResponseCode.h"
#include "PowerLevelInput.h"
#include "PendingEventInput.h"
#include "RelativePriceInput.h"
#include "SetpointInput.h"
#include "TierInput.h"
#include "ActivationInput.h"
#include "PreferenceInput.h"
#include "TemperatureReadbacks.h"
#include "Rediscovery.h"
#include "ReadRetry.h"
#include "ScheduleFile.h"

#include <easylogging++.h>

#include <cta2045/device/DeviceFactory.h>
#include <cta2045/device/message/StartCycling.h>

#include <cta2045/communicationport/CEA2045SerialPort.h>

#include <unistd.h>

#include <thread>
#include <chrono>
#include <atomic>
#include <array>

//#include <QCoreApplication>
#include <algorithm>
#include <iostream>
#include <cctype>
#include <sstream>
#include <iomanip>
#include <unistd.h>
#include <stdlib.h>
#include <time.h>

using namespace cea2045;

INITIALIZE_EASYLOGGINGPP

#include <cta2045/util/MSTimer.h>
#include <cta2045/linklayer/SerialFrameLog.h>

bool perform_command(GridRefresh& grid, TemperatureReadbacks& temperatures, char cmd, unsigned int argument, unsigned int value, unsigned int units, bool hasEfficiency, unsigned int efficiency, const string& eventId, std::shared_ptr<ICEA2045DeviceUCM> dev);
void commodity_service_loop(UCMImpl& ucm, Rediscovery& rediscovery, TemperatureReadbacks& temperatures, SimpleTimeSyncSchedule& simpleSync,
	std::shared_ptr<ICEA2045DeviceUCM> dev,
	bool scheduleEnabled, bool automaticOutsideComm, const std::atomic<bool>& stop,
	std::chrono::steady_clock::time_point nextUtcSync);

void performAdvancedLoadUpReadback(
	const string& eventId,
	unsigned int delaySeconds,
	std::shared_ptr<ICEA2045DeviceUCM> dev)
{
	const string delayArgument = "delay_seconds=" + to_string(delaySeconds);
	logCtaEvent(
		"verification_sent", "outbound", "get_advanced_load_up",
		"pending", delayArgument, "", eventId, "automatic_delayed_readback",
		"12", "0");
	ResponseCodes readback = dev->intermediateGetAdvancedLoadUp().get();
	string readbackResult = responseCodeName(readback.responesCode);
	string readbackCode;
	string readbackName;
	if (readback.hasIntermediateResponseCode)
	{
		readbackCode = to_string(
			static_cast<int>(readback.intermediateResponseCode));
		readbackName = intermediateResponseCodeName(
			readback.intermediateResponseCode);
		if (readback.responesCode == ResponseCode::OK && readback.intermediateResponseCode != 0x00)
			readbackResult = readbackName;
	}
	logCtaEvent(
		"verification_completed", "outbound", "get_advanced_load_up",
		readbackResult, delayArgument, "", eventId,
		"automatic_delayed_readback", "12", "0",
		"", "", "", "", readbackCode, readbackName);
}

const char* scheduledCommandName(char cmd)
{
	if (cmd == 'n') return "pending_event_time";
	if (cmd == 'N') return "pending_event_type";
	switch (tolower(cmd))
	{
	case 'a': return "advanced_load_up";
	case 's': return "shed";
	case 'e': return "run_normal";
	case 'l': return "load_up";
	case 'g': return "grid_emergency";
	case 'c': return "critical_peak";
	case 'o': return "outside_communication1";
	case 'v': return "get_advanced_load_up";
	default: return "unknown";
	}
}

string scheduledCommandOpcode1(char cmd)
{
	if (cmd == 'n') return "24";
	if (cmd == 'N') return "25";
	switch (tolower(cmd))
	{
	case 'a': return "12";
	case 's': return "1";
	case 'e': return "2";
	case 'c': return "10";
	case 'g': return "11";
	case 'o': return "14";
	case 'l': return "23";
	case 'v': return "12";
	default: return "";
	}
}

// Startup discovery can wait here. Periodic reads defer to the service loop.
static bool retryDiscovery(const ResponseCodes& result, int attempt, const char* command,
	const atomic<bool>& stop)
{
	if (stop || !retryReadLink(result, attempt))
		return false;

	const auto delay = readRetryDelay();
	logCtaEvent("discovery_retry", "internal", command, responseCodeName(result.responesCode),
		to_string(attempt + 1), "delay_ms=" + to_string(delay.count()), "", "startup",
		"", "", result.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(result.nak)) : "");
	const auto until = chrono::steady_clock::now() + delay;
	while (!stop && chrono::steady_clock::now() < until)
		this_thread::sleep_until(min(until, chrono::steady_clock::now() + chrono::milliseconds(50)));
	return !stop;
}

// Return false only for an explicit Unsupported Message Type NAK.
static bool probeMessageType(ICEA2045DeviceUCM& device, bool dataLink, const atomic<bool>& stop)
{
	const char* command = dataLink ? "support_data_link_messages" : "support_intermediate_messages";
	const char* target = dataLink ? "08 03" : "08 02";
	for (int attempt = 1; !stop; ++attempt)
	{
		logCtaEvent("query_sent", "outbound", command, "pending", target, "", "", "startup");
		try
		{
			const auto reply = dataLink ? device.querySuportDataLinkMessages().get()
				: device.querySuportIntermediateMessages().get();
			const bool rejected = reply.responesCode == ResponseCode::NAK;
			string status = responseCodeName(reply.responesCode);
			if (reply.responesCode == ResponseCode::OK)
				status = "supported";
			else if (rejected && reply.nak == LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE)
				status = "unsupported_message_type";

			const string nak = rejected ? to_string(static_cast<int>(reply.nak)) : "";
			logCtaEvent("query_completed", "outbound", command, status, target,
				"", "", "startup", "", "", nak);
			LOG(INFO) << "Message Type Supported " << target << ": " << status;
			if (retryDiscovery(reply, attempt, command, stop))
				continue;
			return !(rejected && reply.nak == LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE);
		}
		catch (const exception& error)
		{
			logCtaEvent("query_exception", "outbound", command, "error", target,
				error.what(), "", "startup");
			LOG(WARNING) << "Message Type Supported " << target << ": " << error.what();
			break;
		}
	}
	return true;
}

static void finishPoll(PeriodicRead& poll, const ResponseCodes& result)
{
    const bool hasCode = result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode;
    const bool nak = result.responesCode == ResponseCode::NAK;
    const bool appNak = result.responesCode == ResponseCode::APPLICATION_NAK;
    // Preserve "ok" for Commodity and "success" for Present Temperature.
    const bool temperature = string(poll.command) == "get_present_temperature";
    const string status = hasCode && (temperature || result.intermediateResponseCode)
        ? intermediateResponseCodeName(result.intermediateResponseCode) : responseCodeName(result.responesCode);
    logCtaEvent("query_completed", "outbound", poll.command, status,
        "", "", "", "periodic", poll.opcode1, poll.opcode2,
        nak ? to_string(static_cast<int>(result.nak)) : appNak ? to_string(result.applicationNakReason) : "",
        "", "", "", hasCode ? to_string(result.intermediateResponseCode) : "",
        hasCode ? intermediateResponseCodeName(result.intermediateResponseCode) : "");
    poll.attempt = 0;
}

template<class Request>
// True when a serial attempt ran, including an attempt deferred for retry.
static bool servicePoll(PeriodicRead& poll, UCMImpl& ucm, Request request)
{
    using Clock = PeriodicRead::Clock;
    const auto now = Clock::now();
    if (poll.pending() && (ucm.stopService || ucm.grid.paused() ||
            poll.generation != ucm.resetGeneration() || now >= poll.next))
        finishPoll(poll, poll.failure);
    if (ucm.stopService || ucm.grid.paused() || !poll.due(now)) return false;
    poll.begin(now, ucm.resetGeneration());
    if (poll.attempt == 1)
        logCtaEvent("query_sent", "outbound", poll.command, "pending",
            "", "", "", "periodic", poll.opcode1, poll.opcode2);
    try
    {
        const auto result = request();
        if (!ucm.stopService && !ucm.grid.paused() && poll.generation == ucm.resetGeneration() &&
            retryReadLink(result, poll.attempt))
        {
            const auto delay = readRetryDelay();
            if (poll.defer(result, Clock::now(), delay))
            {
                logCtaEvent("poll_retry", "internal", poll.command, responseCodeName(result.responesCode),
                    to_string(poll.attempt + 1), "delay_ms=" + to_string(delay.count()), "", "periodic",
                    poll.opcode1, poll.opcode2, result.responesCode == ResponseCode::NAK
                        ? to_string(static_cast<int>(result.nak)) : "");
                return true;
            }
        }
        finishPoll(poll, result);
    }
    catch (const exception& error)
    {
        poll.attempt = 0;
        logCtaEvent("query_exception", "outbound", poll.command, "error",
            "", error.what(), "", "periodic", poll.opcode1, poll.opcode2);
    }
    return true;
}

static void reportOutsideCommunication(
	ICEA2045DeviceUCM& device, OutsideCommuncatonStatusCode status, const char* source)
{
	const string opcode2 = to_string(static_cast<int>(status));
	logCtaEvent("command_sent", "outbound", "outside_communication", "pending",
		opcode2, "", "", source, "14", opcode2);
	try
	{
		const ResponseCodes result = device.basicOutsideCommConnectionStatus(status).get();
		logCtaEvent("command_completed", "outbound", "outside_communication",
			responseCodeName(result.responesCode), opcode2, "", "", source, "14", opcode2,
			result.responesCode == ResponseCode::APPLICATION_NAK
				? to_string(result.applicationNakReason) : "");
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", "outside_communication", "error",
			opcode2, error.what(), "", source, "14", opcode2);
	}
}

static void serviceSimpleTimeSync(ICEA2045DeviceUCM& device, SimpleTimeSyncSchedule& schedule)
{
	tm local{};
	bool manual = false;
	const auto now = time(nullptr);
	if (!schedule.take(now, local, manual))
		return;

	const char* source = manual ? "interactive" : "hourly";
	string error;
	time_t checked;
	if (!synchronizedSystemTime(checked, error) || checked < now - local.tm_sec ||
		checked >= now - local.tm_sec + 60)
	{
		if (error.empty()) error = "clock_changed";
		LOG(WARNING) << "Simple Time Sync skipped: " << error;
		logCtaEvent("command_skipped", "outbound", "simple_time_sync", "clock_unavailable",
			"", error, "", source, "22");
		return;
	}

	const string value = to_string((local.tm_wday << 5) | local.tm_hour);
	const string details = "weekday=" + to_string(local.tm_wday) + ";local_hour=" +
		to_string(local.tm_hour) + ";dst=" + to_string(local.tm_isdst);
	logCtaEvent("command_sent", "outbound", "simple_time_sync", "pending",
		value, details, "", source, "22", value);
	try
	{
		const auto result = device.basicSimpleTimeSync(local.tm_wday, local.tm_hour).get();
		const string status = responseCodeName(result.responesCode);
		const bool appNak = result.responesCode == ResponseCode::APPLICATION_NAK;
		const bool linkNak = result.responesCode == ResponseCode::NAK;
		const string reason = appNak ? to_string(result.applicationNakReason) :
			linkNak ? to_string(static_cast<int>(result.nak)) : "";
		logCtaEvent("command_completed", "outbound", "simple_time_sync", status,
			value, details, "", source, "22", value, reason);
		LOG(INFO) << "Simple Time Sync " << details << " " << status;
		if ((appNak && result.applicationNakReason == 1) ||
			(linkNak && (result.nak == LinkLayerNakCode::REQUEST_NOT_SUPPORTED ||
				result.nak == LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE)))
		{
			schedule.unsupported();
			LOG(INFO) << "Automatic Simple Time Sync disabled for this session";
		}
	}
	catch (const exception& failure)
	{
		logCtaEvent("command_exception", "outbound", "simple_time_sync", "error",
			value, failure.what(), "", source, "22", value);
	}
}

static chrono::steady_clock::time_point syncUtcTime(ICEA2045DeviceUCM& device, const char* source)
{
	const auto attemptTime = chrono::steady_clock::now();
	const auto retry = attemptTime + chrono::minutes(1);
	CtaUtcTime time{};
	string details;
	if (!readSystemCtaUtcTime(time, details))
	{
		LOG(WARNING) << "Set UTC Time skipped: " << details;
		logCtaEvent("command_skipped", "outbound", "set_utc_time", "clock_unavailable",
			"", details, "", source, "2", "0");
		return retry;
	}

	details = "utc_seconds=" + to_string(time.seconds)
		+ ", zone_quarter_hours=" + to_string(time.zoneQuarterHours)
		+ ", dst_quarter_hours=" + to_string(time.dstQuarterHours);
	logCtaEvent("command_sent", "outbound", "set_utc_time", "pending",
		"", details, "", source, "2", "0");
	try
	{
		const auto result = device.intermediateSetUtcTime(
			time.seconds, time.zoneQuarterHours, time.dstQuarterHours).get();
		const string status = queryCompletion(result);
		const bool hasStatus = result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode;
		logCtaEvent("command_completed", "outbound", "set_utc_time", status,
			"", details, "", source, "2", "0", "", "", "", "",
			hasStatus ? to_string(result.intermediateResponseCode) : "", hasStatus ? status : "");
		if (hasStatus && result.intermediateResponseCode == 0)
			return attemptTime + chrono::hours(23);
		if (hasStatus && result.intermediateResponseCode == 0x01)
			return chrono::steady_clock::time_point::max();
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", "set_utc_time", "error",
			"", error.what(), "", source, "2", "0");
	}
	return retry;
}

static pair<unsigned, unsigned> peerGeneration(const UCMImpl& ucm)
{
	return make_pair(ucm.resetGeneration(), ucm.recoveryGeneration());
}

static void verifyCapabilityBit(ICEA2045DeviceUCM& device, unsigned char bit, bool enabled,
	const ResponseCodes& before, const UCMImpl& ucm, pair<unsigned, unsigned> generation)
{
	const string argument = "bit=" + to_string(bit) + " requested=" + (enabled ? "1" : "0");
	const string source = "capability_readback";
	logCtaEvent("verification_sent", "outbound", "device_information", "pending",
		argument, "", "", source, "1", "1");
	try
	{
		const auto reply = device.intermediateGetDeviceInformation().get();
		const bool sameSession = generation == peerGeneration(ucm);
		const CapabilityComparison comparison(before, reply, bit, sameSession);
		const string status = queryCompletion(reply);
		string verification = "unavailable";
		string details = "readback=" + status;
		if (reply.hasCapabilityBitmap && sameSession)
		{
			const bool actual = (reply.capabilityBitmap & (1u << bit)) != 0;
			verification = actual == enabled ? "match" : "mismatch";
			details += string(" observed=") + (actual ? "1" : "0");
		}
		details += " " + comparison.details;
		logCtaEvent("verification_completed", "outbound", "device_information", verification,
			argument, details, "", source, "1", "1",
			reply.responesCode == ResponseCode::NAK ? to_string(reply.linkNakByte) : "", "", "", "",
			reply.hasIntermediateResponseCode ? to_string(reply.intermediateResponseCode) : "",
			reply.hasIntermediateResponseCode ? status : "");
		cout << capabilityNames[bit] << " capability verification: " << verification
		     << " (" << argument << " " << details << ")" << endl;
		if (!comparison.warning.empty())
			cout << "WARNING: Other bitmap bits changed between readings.\n" << comparison.warning << flush;
	}
	catch (const exception& error)
	{
		logCtaEvent("verification_completed", "outbound", "device_information", "unavailable",
			argument, string("other_bits=unavailable error=") + error.what(), "", source, "1", "1");
		cout << capabilityNames[bit] << " capability verification unavailable: " << error.what() << endl;
	}
}

static void setCapabilityBit(ICEA2045DeviceUCM& device, const UCMImpl& ucm, unsigned char bit, bool enabled)
{
	const char* action = enabled ? "enable" : "disable";
	const string argument = "bit=" + to_string(bit) + ", action=" + action;
	const auto generation = peerGeneration(ucm);
	ResponseCodes before{};
	logCtaEvent("query_sent", "outbound", "device_information", "pending",
		argument, "", "", "capability_baseline", "1", "1");
	try
	{
		before = device.intermediateGetDeviceInformation().get();
		const string status = queryCompletion(before);
		logCtaEvent("query_completed", "outbound", "device_information", status, argument,
			before.hasCapabilityBitmap ? "before=" + bitmapHex(before.capabilityBitmap) : "before=unavailable",
			"", "capability_baseline", "1", "1",
			before.responesCode == ResponseCode::NAK ? to_string(before.linkNakByte) : "", "", "", "",
			before.hasIntermediateResponseCode ? to_string(before.intermediateResponseCode) : "",
			before.hasIntermediateResponseCode ? status : "");
	}
	catch (const exception& error)
	{
		logCtaEvent("query_exception", "outbound", "device_information", "error",
			argument, error.what(), "", "capability_baseline", "1", "1");
		cout << "Capability baseline failed. No write sent: " << error.what() << endl;
		return;
	}
	if (generation != peerGeneration(ucm) || before.responesCode == ResponseCode::SERIAL_DISCONNECTED ||
	    before.responesCode == ResponseCode::REBOOT_PENDING || before.responesCode == ResponseCode::SEND_ERROR)
	{
		logCtaEvent("command_skipped", "outbound", "set_capability_bit", "baseline_interrupted",
			argument, "execution=not_sent", "", "interactive", "1", "3");
		cout << "Capability baseline interrupted. No write sent." << endl;
		return;
	}
	if (!before.hasCapabilityBitmap)
		cout << "Baseline unavailable. Other bit changes cannot be determined." << endl;
	cout << "Requesting " << capabilityNames[bit] << " capability " << argument << endl;
	logCtaEvent("command_sent", "outbound", "set_capability_bit", "pending",
		argument, "", "", "interactive", "1", "3");
	try
	{
		const auto result = device.intermediateSetCapabilityBit(bit, enabled).get();
		const string status = queryCompletion(result);
		const bool hasStatus = result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode;
		logCtaEvent("command_completed", "outbound", "set_capability_bit", status,
			argument, "", "", "interactive", "1", "3", "", "", "", "",
			hasStatus ? to_string(result.intermediateResponseCode) : "", hasStatus ? status : "");
		cout << "Set Capability Bitmap: " << status << endl;
		// Observe the current setting even after rejection or a lost reply.
		// Never replay the SET or query a disconnected/rebooting peer.
		switch (result.responesCode)
		{
		case ResponseCode::OK:
		case ResponseCode::NAK:
		case ResponseCode::NO_ACK_RECEIVED:
		case ResponseCode::BAD_CRC:
		case ResponseCode::INVALID_RESPONSE:
		case ResponseCode::TIMEOUT:
			verifyCapabilityBit(device, bit, enabled, before, ucm, generation);
			break;
		default:
			break;
		}
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", "set_capability_bit", "error",
			argument, error.what(), "", "interactive", "1", "3");
		cout << "Set Capability Bitmap failed: " << error.what() << endl;
	}
}

static bool parseDecimalByte(const string& token, unsigned char& value)
{
	istringstream digits(token);
	long parsed;
	char trailing;
	if (!(digits >> parsed) || (digits >> trailing) || parsed < 0 || parsed > 255)
		return false;
	value = static_cast<unsigned char>(parsed);
	return true;
}

static void sendPendingEvent(ICEA2045DeviceUCM& device, char cmd, const string& input,
	const PendingEventInput& notice, const string& eventId, const string& source)
{
	const string name = scheduledCommandName(cmd);
	const string opcode1 = scheduledCommandOpcode1(cmd);
	const string opcode2 = to_string(notice.code);
	logCtaEvent("command_sent", "outbound", name, "pending", input, notice.details,
		eventId, source, opcode1, opcode2);
	try
	{
		const auto result = cmd == 'n' ? device.basicPendingEventTime(notice.code).get()
			: device.basicPendingEventType(notice.code).get();
		const string status = responseCodeName(result.responesCode);
		const string reason = result.responesCode == ResponseCode::APPLICATION_NAK
			? to_string(result.applicationNakReason) : result.responesCode == ResponseCode::NAK
			? to_string(static_cast<int>(result.nak)) : "";
		const CommandOutcome outcome(result, notice.details);
		logCtaEvent("command_completed", "outbound", name, status, input,
			source == "schedule" ? outcome.details : notice.details, eventId, source, opcode1, opcode2,
			source == "schedule" ? outcome.code : reason, source == "schedule" ? outcome.reason : "");
		cout << name << " " << notice.details << ": " << status;
		if (!reason.empty()) cout << " (reason code " << reason << ')';
		cout << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", name, "error", input,
			source == "schedule" ? string("execution=unknown ") + error.what() : error.what(),
			eventId, source, opcode1, opcode2);
		cout << name << " failed: " << error.what() << endl;
	}
}

static void sendGridGuidance(ICEA2045DeviceUCM& device, const string& input)
{
	unsigned char indicator = 0;
	if (!parseDecimalByte(input, indicator) || indicator > 2)
	{
		cout << "Invalid guidance. No command sent." << endl;
		return;
	}
	const char* descriptions[] = {"bad_time", "neutral", "preferred_time"};
	const string argument = descriptions[indicator];
	const string opcode2 = to_string(indicator);
	logCtaEvent("command_sent", "outbound", "grid_guidance", "pending",
		argument, "", "", "interactive", "12", opcode2);
	try
	{
		const auto result = device.basicGridGuidance(indicator).get();
		const string status = responseCodeName(result.responesCode);
		const string reason = result.responesCode == ResponseCode::APPLICATION_NAK
			? to_string(result.applicationNakReason) : result.responesCode == ResponseCode::NAK
			? to_string(static_cast<int>(result.nak)) : "";
		logCtaEvent("command_completed", "outbound", "grid_guidance", status,
			argument, "", "", "interactive", "12", opcode2, reason);
		cout << "Grid Guidance " << argument << ": " << status;
		if (!reason.empty()) cout << " (reason code " << reason << ')';
		cout << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", "grid_guidance", "error",
			argument, error.what(), "", "interactive", "12", opcode2);
		cout << "Grid Guidance failed: " << error.what() << endl;
	}
}

static void preferenceCommand(ICEA2045DeviceUCM& device, const UserPreference& input)
{
	const bool setting = input.level >= 0;
	const string command = setting ? "set_user_preference_level" : "get_user_preference_level";
	const string opcode = setting ? "1" : "0";
	const string type = to_string(input.type);
	string details = setting ? "requested_level=" + to_string(input.level) : "";
	logCtaEvent(setting ? "command_sent" : "query_sent", "outbound", command, "pending",
		type, details, "", "interactive", "11", opcode);
	try
	{
		const auto result = setting ? device.intermediateSetUserPreferenceLevel(input.type, input.level).get()
			: device.intermediateGetUserPreferenceLevel(input.type).get();
		const auto& reply = result.preference;
		string outcome = responseCodeName(result.responesCode);
		if (result.responesCode == ResponseCode::OK)
		{
			if (setting && input.level != reply.level) outcome = "level_mismatch";
			details += (setting ? ";returned_level=" : "returned_level=") + to_string(reply.level);
		}
		logCtaEvent(setting ? "command_completed" : "query_completed", "outbound", command,
			outcome, type, details, "", "interactive", "11", opcode,
			result.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(result.nak)) : "");
		cout << command << " type=" << type << " " << outcome << " " << details << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent(setting ? "command_exception" : "query_exception", "outbound", command,
			"error", type, error.what(), "", "interactive", "11", opcode);
		cout << "Preference request failed: " << error.what() << endl;
	}
}

static void activationCommand(ICEA2045DeviceUCM& device, bool setting, const ActivationInput& input)
{
	vector<unsigned char> key;
	if (input.keyed && !readActivationKey(getenv("CTA_ACTIVATION_KEY_FILE"), key))
	{
		cout << "Expected a readable 1-32 byte CTA_ACTIVATION_KEY_FILE. No command sent." << endl;
		return;
	}
	const string command = setting ? "set_activation_status" : "get_activation_status";
	const string opcode = setting ? "1" : "0";
	const string index = to_string(input.index);
	const string details = setting ? "requested_status=" + to_string(input.status) : "";
	logCtaEvent(setting ? "command_sent" : "query_sent", "outbound", command, "pending",
		index, details, "", "interactive", "10", opcode);
	try
	{
		const auto result = setting ? device.intermediateSetActivationStatus(input.index, input.status, key).get()
			: device.intermediateGetActivationStatus(input.index).get();
		const auto& reply = result.activation;
		const string outcome = result.responesCode == ResponseCode::OK ?
			reply.name() : responseCodeName(result.responesCode);
		string observed = details;
		if (reply.index >= 0)
			observed += setting ? ";activation_response=" + to_string(reply.response)
				: "activation_status=" + to_string(reply.status);
		logCtaEvent(setting ? "command_completed" : "query_completed", "outbound", command,
			outcome, index, observed, "", "interactive", "10", opcode,
			result.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(result.nak)) : "");
		cout << command << " index=" << index << " " << outcome << " " << observed << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent(setting ? "command_exception" : "query_exception", "outbound", command,
			"error", index, error.what(), "", "interactive", "10", opcode);
		cout << "Activation request failed: " << error.what() << endl;
	}
}

static void discoverCommodities(ICEA2045DeviceUCM& device, vector<CommodityUpdate>& available)
{
	const string command = "get_commodity_subscription";
	logCtaEvent("query_sent", "outbound", command, "pending", "", "", "", "interactive", "6", "1");
	try
	{
		const auto reply = device.intermediateGetCommoditySubscription().get();
		const string status = queryCompletion(reply);
		const bool received = reply.responesCode == ResponseCode::OK && reply.hasIntermediateResponseCode;
		const string code = received ? to_string(reply.intermediateResponseCode) : "";
		if (received)
			logCtaEvent("intermediate_response", "inbound", command, status, "", "", "",
				"device_response", "6", "129", "", "", "", "", code, status);
		if (!reply.commodityUpdates.empty())
		{
			available = reply.commodityUpdates;
			cout << "Supported commodities and fastest update intervals" << endl;
			for (const auto& update : available)
			{
				const string details = UCMImpl::describeCommodityUpdate(update);
				cout << static_cast<int>(update.code()) << "  " << details << endl;
				LOG(INFO) << "Commodity " << static_cast<int>(update.code()) << " " << details;
				logCtaEvent("commodity_update_frequency", "inbound", command, status,
					to_string(update.code()), details, "", "device_response", "6", "129", "", "", "", "", code, status);
			}
		}
		else
			cout << "Commodity discovery failed: " << status << endl;
		logCtaEvent("query_completed", "outbound", command, status, "", "", "", "interactive", "6", "1",
			reply.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(reply.nak)) : "",
			"", "", "", code, received ? status : "");
	}
	catch (const exception& error)
	{
		logCtaEvent("query_exception", "outbound", command, "error", "", error.what(), "", "interactive", "6", "1");
		cout << "Commodity discovery failed: " << error.what() << endl;
	}
}

static void tierCommand(ICEA2045DeviceUCM& device, const TierValues* requested)
{
	const string command = requested ? "set_tier" : "get_tier";
	const string argument = requested ? to_string(requested->current) : "";
	const string details = requested ? tierDetails(*requested) : "";
	logCtaEvent(requested ? "command_sent" : "query_sent", "outbound", command, "pending",
		argument, details, "", "interactive", "3", "1");
	try
	{
		const auto reply = requested ? device.intermediateSetTier(*requested).get()
			: device.intermediateGetTier().get();
		const string status = queryCompletion(reply);
		const bool read = reply.tier.valid();
		logCtaEvent(requested ? "command_completed" : "query_completed", "outbound", command, status,
			read ? to_string(reply.tier.current) : argument, read ? tierDetails(reply.tier) : details,
			"", "interactive", "3", "1",
			reply.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(reply.nak)) : "",
			"", "", "", reply.hasIntermediateResponseCode ? to_string(reply.intermediateResponseCode) : "",
			reply.hasIntermediateResponseCode ? intermediateResponseCodeName(reply.intermediateResponseCode) : "");
		cout << "Tier " << (requested ? "SET" : "GET") << ": " << status;
		if (read) cout << " " << tierDetails(reply.tier);
		if (reply.responesCode == ResponseCode::CAPABILITY_UNKNOWN)
			cout << " (device capability bitmap unavailable)";
		if (reply.responesCode == ResponseCode::CAPABILITY_UNSUPPORTED)
			cout << " (capability bit 1 is clear)";
		cout << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent(requested ? "command_exception" : "query_exception", "outbound", command,
			"error", argument, error.what(), "", "interactive", "3", "1");
		cout << "Tier request failed: " << error.what() << endl;
	}
}

static void efficiencyCommand(ICEA2045DeviceUCM& device, bool setting, unsigned char requested)
{
	const string command = setting ? "set_sgd_efficiency_level" : "get_sgd_efficiency_level";
	const string argument = setting ? to_string(requested) : "";
	logCtaEvent(setting ? "command_sent" : "query_sent", "outbound", command, "pending",
		argument, "", "", "interactive", "1", "2");
	try
	{
		const auto reply = setting ? device.intermediateSetSgdEfficiencyLevel(requested).get()
			: device.intermediateGetSgdEfficiencyLevel().get();
		const string status = queryCompletion(reply);
		const string value = reply.efficiencyLevel >= 0 ? to_string(reply.efficiencyLevel) : argument;
		const bool hasCode = reply.hasIntermediateResponseCode;
		logCtaEvent(setting ? "command_completed" : "query_completed", "outbound", command,
			status, value, "", "", "interactive", "1", "2",
			reply.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(reply.nak)) : "",
			"", "", "", hasCode ? to_string(reply.intermediateResponseCode) : "",
			hasCode ? intermediateResponseCodeName(reply.intermediateResponseCode) : "");
		cout << "SGD efficiency " << (setting ? "SET" : "GET") << ": " << status;
		if (reply.efficiencyLevel >= 0) cout << ", level " << value;
		if (reply.responesCode == ResponseCode::CAPABILITY_UNKNOWN)
			cout << " (device capability bitmap unavailable)";
		if (reply.responesCode == ResponseCode::CAPABILITY_UNSUPPORTED)
			cout << " (capability bit 8 is clear)";
		cout << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent(setting ? "command_exception" : "query_exception", "outbound", command,
			"error", argument, error.what(), "", "interactive", "1", "2");
		cout << "SGD efficiency request failed: " << error.what() << endl;
	}
}

static void sendTemperatureOffset(TemperatureReadbacks& temperatures, ICEA2045DeviceUCM& device, const string& input)
{
	istringstream fields(input);
	string offsetText, unitsText, targetText, extra;
	unsigned char offset = 0, target = 0;
	if (!(fields >> offsetText >> unitsText) || !parseDecimalByte(offsetText, offset)
		|| (unitsText != "0" && unitsText != "1"))
	{
		cout << "Invalid input. No command sent." << endl;
		return;
	}
	const bool targeted = static_cast<bool>(fields >> targetText);
	if (targeted && (!parseDecimalByte(targetText, target) || (fields >> extra)))
	{
		cout << "Invalid input. No command sent." << endl;
		return;
	}

	const TemperatureUnits units = unitsText == "0" ? TemperatureUnits::F : TemperatureUnits::C;
	const string details = string("offset=") + to_string(offset)
		+ (units == TemperatureUnits::F ? " F" : " C")
		+ (targeted ? ", basic_dr_opcode=" + to_string(target) : ", mode=immediate");
	cout << "Sending Set Temperature Offset (" << details << ')' << endl;
	logCtaEvent("command_sent", "outbound", "set_temperature_offset", "pending",
		input, details, "", "interactive", "3", "2");
	try
	{
		const auto result = targeted
			? device.intermediateSetTemperatureOffset(offset, units, target).get()
			: device.intermediateSetTemperatureOffset(offset, units).get();
		const string status = queryCompletion(result);
		const bool hasStatus = result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode;
		logCtaEvent("command_completed", "outbound", "set_temperature_offset", status,
			input, details, "", "interactive", "3", "2", "", "", "", "",
			hasStatus ? to_string(result.intermediateResponseCode) : "", hasStatus ? status : "");
		TemperatureCheck check(TemperatureCheck::Clock::now(), "post_command", "");
		check.offset = offset;
		check.units = static_cast<int>(units);
		check.target = targeted ? static_cast<int>(target) : -1;
		temperatures.configuration(result, check);
		cout << "Set Temperature Offset: " << status << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", "set_temperature_offset", "error",
			input, error.what(), "", "interactive", "3", "2");
		cout << "Set Temperature Offset failed: " << error.what() << endl;
	}
}

enum class CyclingFormat { Automatic, Legacy16, Full17 };

static void sendCyclingCommand(TemperatureReadbacks& temperatures, ICEA2045DeviceUCM& device,
	const string& input, bool start, CyclingFormat format)
{
	const std::array<unsigned int, 6> limits = start
		? std::array<unsigned int, 6>{{0xffffffffu, 65535, 100, 255, 255, 255}}
		: std::array<unsigned int, 6>{{0xffffffffu, 255, 0, 0, 0, 0}};
	std::array<unsigned int, 6> values{};
	const size_t maxFields = !start ? 2 : format == CyclingFormat::Legacy16 ? 5 : 6;
	const size_t minFields = start ? 3 : 1;
	istringstream fields(input);
	string token;
	size_t count = 0;
	while (fields >> token)
	{
		istringstream number(token);
		long long value;
		char trailing;
		if (count == maxFields || !(number >> value) || (number >> trailing)
			|| value < 0 || value > limits[count])
		{
			cout << "Invalid cycling input. No command sent." << endl;
			return;
		}
		values[count++] = static_cast<unsigned int>(value);
	}
	if (count < minFields || (count == 6 && values[5] == 0))
	{
		cout << "Invalid cycling input. No command sent." << endl;
		return;
	}

	const char* command = start ? "start_cycling" : "terminate_cycling";
	const char* opcode2 = start ? "0" : "1";
	string details = "cycling_event_id=" + to_string(values[0]);
	CyclingOptions options;
	if (start)
	{
		if (format == CyclingFormat::Full17 && count < 6)
			values[5] = 60;
		options.startRandomizationMinutes = static_cast<unsigned char>(values[3]);
		options.endRandomizationMinutes = static_cast<unsigned char>(values[4]);
		options.cyclePeriodMinutes = static_cast<unsigned char>(values[5]);
		const char* name = format == CyclingFormat::Legacy16 ? "legacy" :
			format == CyclingFormat::Full17 ? "full" : "automatic";
		const unsigned length = format == CyclingFormat::Legacy16 ? 16 : options.payloadSize();
		details += ", duration_minutes=" + to_string(values[1])
			+ ", reduction_percent=" + to_string(values[2])
			+ ", start_randomization_minutes=" + to_string(values[3])
			+ ", end_randomization_minutes=" + to_string(values[4])
			+ (format == CyclingFormat::Legacy16 ? ", cycle_period_minutes=omitted" :
				", cycle_period_minutes=" + to_string(values[5] == 0 ? 60 : values[5]))
			+ ", format=" + name + ", payload_length=" + to_string(length);
		cout << "Start Cycling " << name << " payload: " << length << " bytes" << endl;
	}
	else
		details += ", end_randomization_minutes=" + to_string(values[1]);

	logCtaEvent("command_sent", "outbound", command, "pending",
		input, details, "", "interactive", "4", opcode2);
	try
	{
		future<ResponseCodes> pending;
		if (!start)
			pending = count == 2 ? device.intermediateTerminateCycling(values[0], static_cast<unsigned char>(values[1]))
				: device.intermediateTerminateCycling(values[0]);
		else if (format == CyclingFormat::Legacy16)
			// The fixed-length overload includes both randomization bytes and reserved Criticality.
			pending = device.intermediateStartCycling(values[0], 0, static_cast<unsigned short>(values[1]),
				static_cast<unsigned char>(values[2]), options.startRandomizationMinutes, options.endRandomizationMinutes, 0xff);
		else
			pending = device.intermediateStartCycling(values[0], 0, static_cast<unsigned short>(values[1]),
				static_cast<unsigned char>(values[2]), options);
		const auto result = pending.get();
		const string status = queryCompletion(result);
		const bool hasStatus = result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode;
		logCtaEvent("command_completed", "outbound", command, status,
			input, details, "", "interactive", "4", opcode2, "", "", "", "",
			hasStatus ? to_string(result.intermediateResponseCode) : "", hasStatus ? status : "");
		temperatures.command(result, start ? 'y' : 'Y', start ? values[1] : 0, to_string(values[0]));
		cout << (start ? "Start Cycling" : "Terminate Cycling") << " for event "
			 << values[0] << " returned " << status << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", command, "error",
			input, error.what(), "", "interactive", "4", opcode2);
		cout << "Cycling request failed: " << error.what() << endl;
	}
}

static string describePriceByte(unsigned char code, bool duration = false)
{
	ostringstream description;
	description << "0x" << uppercase << hex << setw(2) << setfill('0')
				<< static_cast<int>(code) << dec << " (";
	if (code == 0)
		description << "unknown";
	else if (code == 0xff)
		description << "above representable range";
	else if (duration)
		description << pricePeriodSeconds(code) << " s";
	else
		description << relativePriceRatio(code) << "x";
	return description.str() + ')';
}

static void sendRelativePrice(GridRefresh& grid, ICEA2045DeviceUCM& device, const string& input, bool grouped)
{
	istringstream fields(input);
	string current, next, seconds, extra;
	unsigned char presentCode = 0, nextCode = 0, durationCode = 0;
	if (!(fields >> current) || !parseRelativePrice(current, presentCode)
		|| (grouped && (!(fields >> next >> seconds) || !parseRelativePrice(next, nextCode)
			|| !parsePricePeriod(seconds, durationCode))) || (fields >> extra))
	{
		cout << "Invalid input. No command sent." << endl;
		return;
	}

	const string command = grouped ? "relative_price_group" : "present_relative_price";
	const string opcode1 = grouped ? "" : "7";
	const string opcode2 = grouped ? "" : to_string(presentCode);
	string details = "present " + describePriceByte(presentCode);
	if (grouped)
		details += ", next " + describePriceByte(nextCode)
			+ ", remaining " + describePriceByte(durationCode, true);
	cout << "Sending " << details << endl;
	logCtaEvent("command_sent", "outbound", command, "pending",
		input, details, "", "interactive", opcode1, opcode2);
	try
	{
		const auto result = grid.setPrice(device, {true, grouped, presentCode, nextCode, durationCode});
		const string status = responseCodeName(result.responesCode);
		string reason;
		if (result.responesCode == ResponseCode::APPLICATION_NAK)
			reason = to_string(result.applicationNakReason);
		else if (result.responesCode == ResponseCode::NAK)
			reason = to_string(static_cast<int>(result.nak));
		logCtaEvent("command_completed", "outbound", command, status,
			input, grouped ? details + ", completion=link_ack" : details,
			"", "interactive", opcode1, opcode2, reason);
		cout << "Relative Price: "
			 << (grouped && result.responesCode == ResponseCode::OK ? "all three Link ACKs received" : status)
			 << endl;
	}
	catch (const exception& error)
	{
		logCtaEvent("command_exception", "outbound", command, "error", input,
			error.what(), "", "interactive", opcode1, opcode2);
		cout << "Relative Price failed: " << error.what() << endl;
	}
}

// A peer reboot must interrupt both the menu and any secondary prompt.
// Read one line without buffering input beyond the current command.
static bool readCommand(const atomic<bool>& restart, string& line, bool requireNewline = false)
{
	cout.flush();
	line.clear();
	while (!restart)
	{
		pollfd input{STDIN_FILENO, POLLIN, 0};
		const int ready = poll(&input, 1, 100);
		if (ready < 0 && errno != EINTR) return false;
		if (ready <= 0) continue;
		char c;
		const auto count = read(STDIN_FILENO, &c, 1);
		if (count < 0 && errno == EINTR) continue;
		if (count <= 0) return !requireNewline && !line.empty();
		if (c == '\n') return !restart;
		if (c != '\r') line += c;
	}
	return false;
}

static bool waitForDelay(const atomic<bool>& restart, int seconds)
{
	for (int i = 0; i < seconds * 10 && !restart; ++i)
		this_thread::sleep_for(chrono::milliseconds(100));
	return !restart;
}

enum class SessionResult { Quit, Restart, Error };
static SessionResult runSession(CEA2045SerialPort& sp, bool scheduleEnabled,
	bool automaticOutsideComm, bool hourlySimpleSync);

int main(int argc, char* argv[])
{
	MSTimer timer;
	bool scheduleEnabled = false;
	bool automaticOutsideComm = false;
	bool hourlySimpleSync = true;
	const char* usage = "Usage: cta2045_controller [--schedule] [--outside-comm=manual|auto] [--simple-time-sync=auto|manual]";
	for (int index = 1; index < argc; ++index)
	{
		const string option(argv[index]);
		if (option == "--schedule")
			scheduleEnabled = true;
		else if (option == "--outside-comm=auto")
			automaticOutsideComm = true;
		else if (option == "--outside-comm=manual")
			automaticOutsideComm = false;
		else if (option == "--simple-time-sync=manual")
			hourlySimpleSync = false;
		else if (option == "--simple-time-sync=auto")
			hourlySimpleSync = true;
		else if (option == "--help")
		{
			cout << usage << '\n';
			return 0;
		}
		else
		{
			cerr << "Unknown option: " << option << '\n' << usage << '\n';
			return 2;
		}
	}

	SerialFrameLog::start([](const char* reason, unsigned long long sequence) {
		logCtaEvent("serial_recording_failed", "internal", "serial_frames", reason,
			sequence ? to_string(sequence) : "", "trace=incomplete", "", "controller");
	});
	CEA2045SerialPort sp("/dev/ttyUSB0");
	logCtaEvent(
		"controller_started", "internal", "controller", "started",
		"", "", "", "controller");

	if (!sp.open())
	{
		const string error = strerror(errno);
		LOG(ERROR) << "failed to open serial port: " << error;
		logCtaEvent(
			"serial_open", "internal", "serial_port", "error",
			"/dev/ttyUSB0", error, "", "controller");
		SerialFrameLog::stop();
		return 1;
	}
	logCtaEvent(
		"serial_open", "internal", "serial_port", "ok",
		"/dev/ttyUSB0", sp.recoveryAvailable() ? "recovery=identity_verified" :
			"recovery=identity_unavailable", "", "controller");
	if (!sp.recoveryAvailable())
		LOG(WARNING) << "USB adapter identity unavailable. Automatic serial reopening disabled.";

	// Keep the port, host schedule and log writers alive across protocol sessions.
	SessionResult session;
	do
	{
		session = runSession(sp, scheduleEnabled, automaticOutsideComm, hourlySimpleSync);
		if (session == SessionResult::Restart)
		{
			logCtaEvent("session_reset", "internal", "reboot", "restarting", "", "", "", "controller");
			cout << "Reboot acknowledged. Restarting CTA-2045 discovery." << endl;
		}
	} while (session == SessionResult::Restart);
	sp.close();
	SerialFrameLog::stop();
	logCtaEvent("controller_stopped", "internal", "controller", "stopped",
		"", "", "", "controller");
	return session == SessionResult::Error ? 1 : 0;
}

static SessionResult runSession(CEA2045SerialPort& sp, bool scheduleEnabled,
	bool automaticOutsideComm, bool hourlySimpleSync)
{
	UCMImpl ucm([&sp] { return sp.restoreDefaultBaud(); });
	unsigned commodityGeneration = 0, commodityReset = 0;
	vector<CommodityUpdate> availableCommodities; // Last successful discovery in this session.
	bool shutdown = false;
	auto& stopService = ucm.stopService;
	std::shared_ptr<ICEA2045DeviceUCM> device(DeviceFactory::createUCM(&sp, &ucm));

	if (!device->start())
	{
		LOG(ERROR) << "failed to start CTA-2045 device service";
		return SessionResult::Error;
	}
	logCtaEvent(
		"communication_started", "internal", "cta2045", "started",
		"", "", "", "controller");

	auto& grid = ucm.grid;
	std::thread wakeWorker([&] {
		GridRefresh::Clock::time_point deadline;
		while (grid.wait(deadline))
		{
			try
			{
				if ((automaticOutsideComm || grid.connected()) && grid.current(deadline))
					reportOutsideCommunication(*device, OutsideCommuncatonStatusCode::Found, "wake_refresh");
				grid.replay(*device, deadline, [](const char* name, unsigned argument, const ResponseCodes& result) {
					logCtaEvent("command_completed", "outbound", name, queryCompletion(result),
						to_string(argument), "", "", "wake_refresh");
				});
				if (grid.current(deadline))
					syncUtcTime(*device, "wake_refresh");
				const char* status = GridRefresh::Clock::now() >= deadline ? "deadline_exceeded" :
					grid.current(deadline) ? "finished" : "superseded";
				logCtaEvent("refresh", "internal", "wake_refresh", status, "", "", "", "controller");
			}
			catch (const exception& error)
			{
				logCtaEvent("refresh", "internal", "wake_refresh", "error", "", error.what(), "", "controller");
			}
		}
	});

	bool startupRetry = false;
	const bool allowDataLink = probeMessageType(*device, true, stopService);
	if (!allowDataLink)
	{
		LOG(WARNING) << "Data Link unsupported. Skipping payload negotiation. Using 2 bytes.";
		logCtaEvent("payload_fallback", "internal", "query_max_payload",
			"message_type_unsupported", "2", "", "", "startup");
	}
	for (int attempt = 1; allowDataLink && !stopService; ++attempt)
	{
		logCtaEvent("query_sent", "outbound", "query_max_payload", "pending",
			"", "", "", "startup", "24", "0");
		const ResponseCodes maxPayloadResult = device->queryMaxPayload().get();
		logCtaEvent("query_completed", "outbound", "query_max_payload",
			responseCodeName(maxPayloadResult.responesCode), "", "", "", "startup", "24", "0",
			maxPayloadResult.responesCode == ResponseCode::NAK
				? to_string(static_cast<int>(maxPayloadResult.nak)) : "");
		const auto status = maxPayloadResult.responesCode;
		if (status == ResponseCode::OK)
			break;
		// Preserve the existing Data Link reply timeout policy within the same attempt budget.
		if ((attempt < 3 && status == ResponseCode::TIMEOUT) ||
			retryDiscovery(maxPayloadResult, attempt, "query_max_payload", stopService))
			continue;
		startupRetry = Rediscovery::temporary(status);
		LOG(WARNING) << "Maximum payload negotiation failed (" << responseCodeName(status)
			<< ") after " << attempt << " attempt(s). Using 2 bytes. Intermediate DR disabled.";
		logCtaEvent("payload_fallback", "internal", "query_max_payload",
			responseCodeName(status), "2", "", "", "startup");
		break;
	}
	probeMessageType(*device, false, stopService);
	const auto nextUtcSync = syncUtcTime(*device, "startup");

	ResponseCodes deviceInfoResult{};
	for (int attempt = 1; ; ++attempt)
	{
		logCtaEvent(
			"query_sent", "outbound", "device_information", "pending",
			"", "", "", "startup", "1", "1");
		deviceInfoResult =
			device->intermediateGetDeviceInformation().get();
		string deviceInfoCompletion =
			responseCodeName(deviceInfoResult.responesCode);
		string deviceInfoResponseCode;
		string deviceInfoResponseName;
		if (deviceInfoResult.responesCode == ResponseCode::OK
				&& deviceInfoResult.hasIntermediateResponseCode)
		{
			deviceInfoResponseCode = to_string(
				static_cast<int>(deviceInfoResult.intermediateResponseCode));
			deviceInfoResponseName = intermediateResponseCodeName(
				deviceInfoResult.intermediateResponseCode);
			if (deviceInfoResult.intermediateResponseCode != 0x00)
				deviceInfoCompletion = deviceInfoResponseName;
		}
		logCtaEvent(
			"query_completed", "outbound", "device_information",
			deviceInfoCompletion, "", "", "", "startup", "1", "1",
			deviceInfoResult.responesCode == ResponseCode::NAK ? to_string(static_cast<int>(deviceInfoResult.nak)) : "",
			"", "", "", deviceInfoResponseCode, deviceInfoResponseName);
		if (!retryDiscovery(deviceInfoResult, attempt, "device_information", stopService))
			break;
	}

    // A recovery during baseline reads still needs a new discovery cycle.
    const unsigned discoveryGeneration = ucm.recoveryGeneration();
    TemperatureReadbacks temperatures;
    temperatures.baseline(*device, ucm);

	LOG(INFO) << "starting commodity service...";
	LOG(INFO) << "schedule processing is "
			  << (scheduleEnabled ? "enabled" : "disabled");
	LOG(INFO) << "outside communication mode is "
		<< (automaticOutsideComm ? "auto (4-minute refresh)" : "manual");
	Rediscovery rediscovery(discoveryGeneration, startupRetry ||
		Rediscovery::temporary(deviceInfoResult.responesCode));
	SimpleTimeSyncSchedule simpleSync(hourlySimpleSync);
	std::thread commodity([&] {
		commodity_service_loop(ucm, rediscovery, temperatures, simpleSync, device, scheduleEnabled, automaticOutsideComm, stopService, nextUtcSync);
	});
	bool reportedDisconnected = false;
    waitForDelay(ucm.restart, 5);
	while (!shutdown && !ucm.restart)
	{
        cout<<"B- Reboot SGD (requires confirmation)\n";
        cout<<"a- Advanced Loadup\n";
		cout<<"C- Get all commodities\n";
		cout<<"H- Discover supported commodities and update intervals\n";
		cout<<"J- Read one commodity (diagnostic)\n";
		cout<<"c- Critical Peak Event\n";
        cout<<"e- End shed/Normal\n";
        cout<<"g- Grid Emergency\n";
        cout<<"G- Grid Guidance\n";
        cout<<"h- Request Simple Time Sync on the hour\n";
		cout<<"n- Pending Event Time\n";
		cout<<"N- Pending Event Type or cancel notice\n";
        cout<<"l- Loadup\n";
        cout<<"o- Outside Communication\n";
		cout<<"p- Request power level\n";
		cout<<"r- Present relative price\n";
		cout<<"R- Present and next relative price group\n";
        cout<<"s- Shed\n";
		cout<<"f- Get temperature offset\n";
		cout<<"F- Set temperature offset\n";
		cout<<"y- Start autonomous cycling now\n";
		cout<<"Y- Terminate autonomous cycling\n";
		cout<<"t- Get present temperature\n";
		cout<<"b- Read temperature setpoints and current offset\n";
		cout<<"m- Get User Preference Level\n";
		cout<<"M- Set User Preference Level\n";
		cout<<"d- Get Activation Status\n";
		cout<<"D- Set Activation Status (authorized use only)\n";
		cout<<"k- Get Tier\n";
		cout<<"K- Set Tier\n";
		cout<<"i- Get SGD efficiency level\n";
		cout<<"I- Set SGD efficiency level\n";
		cout<<"j- Get temperature setpoints\n";
		cout<<"w- Set temperature setpoints\n";
		cout<<"u- Customer Override\n";
		cout<<"v- Set a capability bit (0-8)\n";
		cout<<"x- Clear a capability bit (0-8)\n";
		cout<<"z- Quit and return operation to normal\n";
        cout<<"q- Quit\n";
        cout<<"enter choice: ";
		string commandInput;
		if (!readCommand(ucm.restart, commandInput))
		{
			shutdown = true;
			break;
		}
		if (commandInput.empty())
			continue;
		char c = commandInput[0];

		if (commodityGeneration != ucm.recoveryGeneration() || commodityReset != ucm.resetGeneration())
		{
			availableCommodities.clear();
			commodityGeneration = ucm.recoveryGeneration();
			commodityReset = ucm.resetGeneration();
		}
		switch (c)
		{
			case 'B':
			{
				if (commandInput != "B") break;
				cout << "Type SOFT to reboot the heater or FACTORY RESET to erase its configuration "
					<< "and reboot. Anything else cancels: ";
				string confirmation;
				if (!readCommand(ucm.restart, confirmation)) { shutdown = true; break; }
				if (confirmation != "SOFT" && confirmation != "FACTORY RESET")
				{
					cout << "Reboot cancelled." << endl;
					break;
				}
				const unsigned type = confirmation == "SOFT" ? 0 : 1;
				const string code = to_string(type);
				logCtaEvent("command_sent", "outbound", "reboot", "pending",
					code, "", "", "interactive", "26", code);
				const auto result = device->basicReboot(type).get();
				const string status = responseCodeName(result.responesCode);
				logCtaEvent("command_completed", "outbound", "reboot", status,
					code, "", "", "interactive", "26", code,
					result.responesCode == ResponseCode::APPLICATION_NAK
						? to_string(result.applicationNakReason) : "");
				cout << "Reboot request: " << status << endl;
				break;
			}
			case 'a':
				{
					// Values exactly matching spec example
					unsigned short duration = 60;  // 0x3C
					unsigned short value = 10;      // 5 x 100Wh = 0.5 kWh
					unsigned char units = 0x03;    // 1000Wh units
					
					const auto result = grid.command(*device, {c, duration, value, units, false, 0});
					cout << "Advanced Load Up: " << queryCompletion(result) << endl;
					if (result.responesCode == ResponseCode::CAPABILITY_UNKNOWN ||
					    result.responesCode == ResponseCode::CAPABILITY_UNSUPPORTED) break;
					temperatures.command(result, c, duration, "");
					cout << "Loading..."<< endl;
					if (!waitForDelay(ucm.restart, 15)) break;

					cout << "Querying operational state after Advanced Load Up..." << endl;
					device->basicQueryOperationalState().get();
				}
				break;

			case 'c':
				cout << "Sending CRITICAL PEAK EVENT..." << endl;
				temperatures.command(grid.command(*device, {c, 0, 0, 0, false, 0}), c, 0, "");
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 15)) break;

				cout << "Querying operational state after CRITICAL PEAK EVENT..." << endl;
				device->basicQueryOperationalState().get();
   				break;

			case 'e':
				cout << "Sending END SHED..." << endl;
				temperatures.command(grid.command(*device, {c, 0, 0, 0, false, 0}), c, 0, "");
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 15)) break;

				cout << "Querying operational state after END SHED..." << endl;
				device->basicQueryOperationalState().get();
				break;

			case 'n':
			case 'N':
			{
				cout << (c == 'n' ? "Seconds until event (0 or unknown if unspecified): " :
					"Event type (1=Shed, 6=Power Level, 10=Critical Peak, 11=Grid Emergency, "
					"23=Load Up, 2=cancel notice): ");
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				PendingEventInput notice;
				if (!parsePendingEvent(c, input, notice))
				{
					cout << "Invalid pending event. No command sent." << endl;
					break;
				}
				sendPendingEvent(*device, c, input, notice, "", "interactive");
				break;
			}

			case 'h':
				simpleSync.request();
				cout << "Simple Time Sync requested for the next available local hour boundary." << endl;
				break;

			case 'G':
			{
				cout << "Time to use energy (0=bad, 1=neutral, 2=preferred): ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				sendGridGuidance(*device, input);
				break;
			}

			case 'g':
				cout << "Sending GRID EMERGENCY..." << endl;
				temperatures.command(grid.command(*device, {c, 0, 0, 0, false, 0}), c, 0, "");
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 15)) break;

				cout << "Querying operational state after GRID EMERGENCY..." << endl;
				device->basicQueryOperationalState().get();
				break;

			case 'l':
				cout << "Sending LOAD UP..." << endl;
				temperatures.command(grid.command(*device, {c, 0, 0, 0, false, 0}), c, 0, "");
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 15)) break;

				cout << "Querying operational state after LOAD UP..." << endl;
				device->basicQueryOperationalState().get();
   				break;

			case 'o':
				cout << "Sending outside communication command..." << endl;
				grid.found(*device);
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 10)) break;
				cout << "Querying operational state after OUTSIDE COMMUNICATION..." << endl;
				device->basicQueryOperationalState().get();
				break;

			case 'p':
			{
				cout << "Enter absorb or produce followed by a whole percentage (0-100), "
					 << "for example absorb 50: ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				PowerLevelInput power{};
				if (!parsePowerLevelInput(input, power))
				{
					cout << "Invalid input. No command sent." << endl;
					break;
				}

				ostringstream encoded;
				encoded << "0x" << uppercase << hex << setw(2) << setfill('0')
						<< static_cast<int>(power.opcode2);
				const string argument = power.direction + " " + to_string(power.percent);
				const string opcode2 = to_string(power.opcode2);
				cout << "Sending Request for Power Level " << argument << "% (Opcode2 "
					 << encoded.str() << ')' << endl;
				logCtaEvent("command_sent", "outbound", "power_level", "pending",
					argument, "", "", "interactive", "6", opcode2);
				try
				{
					const auto result = grid.command(*device, {c, power.opcode2, 0, 0, false, 0});
					temperatures.command(result, c, 0, "");
					const string status = responseCodeName(result.responesCode);
					const string reason = result.responesCode == ResponseCode::APPLICATION_NAK
						? to_string(result.applicationNakReason) : "";
					logCtaEvent("command_completed", "outbound", "power_level", status,
						argument, "", "", "interactive", "6", opcode2, reason);
					cout << "Request for Power Level: " << status;
					if (!reason.empty())
						cout << " (reason code " << reason << ')';
					cout << endl;
				}
				catch (const exception& error)
				{
					logCtaEvent("command_exception", "outbound", "power_level", "error",
						argument, error.what(), "", "interactive", "6", opcode2);
					cout << "Request for Power Level failed: " << error.what() << endl;
				}
				break;
			}
			
			case 'q':
				shutdown = true;
				break;

			case 'r':
			case 'R':
			{
				const bool grouped = c == 'R';
				cout << (grouped
					? "Enter present ratio, next ratio, and seconds remaining (e.g. 1.0 2.0 300). "
					: "Enter present price ratio (e.g. 1.0). ")
					<< "Use unknown for any unknown value: ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				sendRelativePrice(grid, *device, input, grouped);
				break;
			}

			case 's':
				cout << "Sending SHED..." << endl;
				temperatures.command(grid.command(*device, {c, 0, 0, 0, false, 0}), c, 0, "");
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 15)) break;

				cout << "Querying operational state after SHED..." << endl;
				device->basicQueryOperationalState().get();
				break;

			case 'u':
				{
					cout << "Customer override? (0 = No, 1 = Yes): ";
					string overrideInput;
					if (!readCommand(ucm.restart, overrideInput))
					{
						shutdown = true;
						break;
					}
					if (overrideInput != "0" && overrideInput != "1")
					{
						cout << "Invalid selection. Enter 0 for No or 1 for Yes." << endl;
						break;
					}
					const bool overrideEnabled = overrideInput == "1";
					cout << "Sending CUSTOMER OVERRIDE: "
						 << (overrideEnabled ? "Yes" : "No") << "..." << endl;
					device->basicCustomerOverride(overrideEnabled).get();
				}
				break;
			
			case 'v':
			case 'x':
			{
				if (commandInput.size() != 1)
				{
					cout << "Enter v or x alone to select a capability bit." << endl;
					break;
				}
				const bool enabled = c == 'v';
				cout << "Select one capability bit to " << (enabled ? "SET" : "CLEAR") << endl;
				for (size_t i = 0; i < capabilityNames.size(); ++i)
					cout << "  " << i << " - " << capabilityNames[i] << '\n';
				cout << "Enter bit number 0-8 (blank cancels): ";
				string selection;
				if (!readCommand(ucm.restart, selection, true)) { shutdown = true; break; }
				if (selection.size() != 1 || selection[0] < '0' || selection[0] > '8')
				{
					cout << "Capability change cancelled. No request sent." << endl;
					break;
				}
				setCapabilityBit(*device, ucm, static_cast<unsigned char>(selection[0] - '0'), enabled);
				break;
			}
			
			case 'b':
				TemperatureReadbacks().pair(*device, TemperatureCheck(TemperatureCheck::Clock::now(), "manual", ""));
				break;
			case 'z':
			{
				stopService = true;
				grid.stop();
				wakeWorker.join();
				commodity.join();
				TemperatureCheck recovery(TemperatureCheck::Clock::now(), "post_run_normal", "");
				bool verifyNormal = false;
				cout << "Returning state to normal..." << endl;
				logCtaEvent(
					"command_sent", "outbound", "run_normal", "pending", "0",
					"", "", "shutdown", "2", "0");
				{
					ResponseCodes result = device->basicEndShed(0).get();
					verifyNormal = result.responesCode == ResponseCode::OK && temperatures.enabled();
					recovery.due = TemperatureCheck::Clock::now() + chrono::seconds(30);
					logCtaEvent(
						"command_completed", "outbound", "run_normal",
						responseCodeName(result.responesCode), "0",
						"", "", "shutdown", "2", "0");
				}
				cout << "Reporting outside communication disconnected..." << endl;
				reportOutsideCommunication(*device, OutsideCommuncatonStatusCode::No, "shutdown");
				reportedDisconnected = true;
				cout << "Loading..."<< endl;
				if (!waitForDelay(ucm.restart, 2)) break;

				cout << "Querying operational state after normal command..." << endl;
				device->basicQueryOperationalState().get();
				if (verifyNormal)
				{
					this_thread::sleep_until(recovery.due);
					temperatures.pair(*device, recovery);
				}
				shutdown = true;
				break;
			}
			case 'H':
				discoverCommodities(*device, availableCommodities);
				break;
			case 'J':
			{
				cout << "Commodity code (0-11): 0 consumed, 1 produced, 2/4 gas, 3/5 water, "
					"6/7 total/present storage, 8/9 rated consumption/production, "
					"10/11 advanced total/present storage\n> ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				istringstream fields(input);
				int code;
				string extra;
				if (!(fields >> code) || code < 0 || code > 11 || (fields >> extra))
				{
					cout << "Invalid commodity code. No command sent." << endl;
					break;
				}
				if (!availableCommodities.empty() && std::none_of(availableCommodities.begin(),
					availableCommodities.end(), [code](const CommodityUpdate& item) { return item.code() == code; }))
					cout << "Code absent from last discovery. Sending diagnostic request." << endl;
				logCtaEvent("query_sent", "outbound", "get_individual_commodity", "pending",
					to_string(code), "", "", "interactive", "6", "0");
				auto reply = device->intermediateGetCommodity(code).get();
				string result = responseCodeName(reply.responesCode);
				if (reply.hasIntermediateResponseCode && reply.intermediateResponseCode)
					result = intermediateResponseCodeName(reply.intermediateResponseCode);
				logCtaEvent("query_completed", "outbound", "get_individual_commodity", result,
					to_string(code), "", "", "interactive", "6", "0");
				if (reply.responesCode != ResponseCode::OK)
					cout << "Commodity query failed: " << result << endl;
				break;
			}
			case 'C':
				device->intermediateGetCommodity().get();
				break;

            case 'f':
            {
                cout << "Basic DR opcode in decimal (blank=current offset; 1=Shed, 10=Critical Peak): ";
                string input;
                if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
                istringstream fields(input);
                fields >> ws;
                const bool hasCode = !fields.eof();
                long code = 0;
                string extra;
                if (hasCode && (!(fields >> code) || (fields >> extra) || code < 0 || code > 255))
                {
                    cout << "Invalid Basic DR code. Enter one decimal byte or leave blank." << endl;
                    break;
                }
                const string argument = hasCode ? to_string(code) : "";
                logCtaEvent("query_sent", "outbound", "get_temperature_offset", "pending",
                    argument, "", "", "interactive", "3", "2");
                try
                {
                    const ResponseCodes result = hasCode
                        ? device->intermediateGetTemperatureOffset(static_cast<unsigned char>(code)).get()
                        : device->intermediateGetTemperatureOffset().get();
                    const bool hasStatus = result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode;
                    logCtaEvent("query_completed", "outbound", "get_temperature_offset", queryCompletion(result),
                        argument, "", "", "interactive", "3", "2", "", "", "", "",
                        hasStatus ? to_string(static_cast<int>(result.intermediateResponseCode)) : "",
                        hasStatus ? intermediateResponseCodeName(result.intermediateResponseCode) : "");
                    cout << "Temperature offset GET: " << queryCompletion(result) << endl;
                }
                catch (const exception& error)
                {
                    logCtaEvent("query_exception", "outbound", "get_temperature_offset", "error",
                        argument, error.what(), "", "interactive", "3", "2");
                    cout << "Temperature offset GET failed: " << error.what() << endl;
                }
                break;
            }
			
			case 'F':
			{
				cout << "Enter offset in whole degrees (0-255), units (0=F, 1=C), "
					 << "and optionally a decimal Basic DR opcode.\n"
					 << "Example: 4 0 1 sets a 4 F offset for Shed. "
					 << "Omit the opcode to request an immediate offset.\n> ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				sendTemperatureOffset(temperatures, *device, input);
				break;
			}

			case 'y':
			case 'Y':
			{
				const bool start = c == 'y';
				CyclingFormat format = CyclingFormat::Automatic;
				string input;
				if (start)
				{
					cout << "Start Autonomous Cycling\n"
					        "1 - Automatic length (13, 14, 15 or 17 bytes)\n"
					        "2 - Legacy fixed length (16 bytes)\n"
					        "3 - Full CTA-2045-B (17 bytes, default period 60 minutes)\n"
					        "Select format, or enter event ID, minutes and reduction % directly for automatic (e.g. 42 60 75).\n"
					        "Blank cancels.\n> ";
					if (!readCommand(ucm.restart, input, true)) { shutdown = true; break; }
					if (input.empty()) break;
					if (input == "1" || input == "2" || input == "3")
					{
						if (input == "2") format = CyclingFormat::Legacy16;
						if (input == "3") format = CyclingFormat::Full17;
						cout << "Enter event ID, duration in minutes and percent reduction (0-100).\n"
						        "Optional trailing minutes: start randomization, end randomization"
						     << (format == CyclingFormat::Legacy16 ? ".\n" : ", cycle period.\n")
						     << "Example: 42 60 75\n> ";
						if (!readCommand(ucm.restart, input, true)) { shutdown = true; break; }
					}
				}
				else
				{
					cout << "Enter the event ID and optional end randomization in minutes (e.g. 42): ";
					if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				}
				sendCyclingCommand(temperatures, *device, input, start, format);
				break;
			}

			case 'm':
			case 'M':
			{
				const bool setting = c == 'M';
				cout << "Type 0=demand reduction, 1=energy reduction, 128-255=manufacturer-specific.\n";
				cout << (setting ? "Enter type and level (0-10 low to high, or 0-255 for manufacturer types): "
					: "Enter type: ");
				string line;
				if (!readCommand(ucm.restart, line)) { shutdown = true; break; }
				UserPreference input;
				if (!parsePreferenceInput(line, setting, input))
				{
					cout << "Invalid preference input. No command sent." << endl;
					break;
				}
				preferenceCommand(*device, input);
				break;
			}
			case 'd':
			case 'D':
			{
				const bool setting = c == 'D';
				cout << "Activation index 0=enrollment, 128-255=manufacturer-specific.\n";
				if (setting)
					cout << "Authorized use only. Enter index and status (0=deactivate, 1=activate, "
						"128-255=manufacturer-specific). Append the word key to use CTA_ACTIVATION_KEY_FILE. "
						"Do not type the key.\n";
				else
					cout << "Enter index.\n";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				ActivationInput request;
				if (!parseActivationInput(input, setting, request))
				{
					cout << "Invalid activation input. No command sent." << endl;
					break;
				}
				activationCommand(*device, setting, request);
				break;
			}
			case 'k':
				tierCommand(*device, nullptr);
				break;
			case 'K':
			{
				cout << "Enter tier (0-6 or 255 for none), optionally expiration (UTC seconds since "
					 << "2000-01-01) and next tier. Example: 2 900000000 3\n> ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				TierValues tier;
				if (!parseTierInput(input, tier))
				{
					cout << "Invalid tier or expiration. No command sent." << endl;
					break;
				}
				tierCommand(*device, &tier);
				break;
			}
			case 'i':
				efficiencyCommand(*device, false, 0);
				break;
			case 'I':
			{
				cout << "Set device efficiency (0=off, 1-9=least to most efficient, 10=vacation): ";
				string input;
				if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
				unsigned char level = 0;
				if (!parseDecimalByte(input, level) || level > 10)
				{
					cout << "Enter an integer from 0 through 10. No command sent." << endl;
					break;
				}
				efficiencyCommand(*device, true, level);
				break;
			}
			case 'j':
				cout << "Temperature setpoint GET: "
					 << responseCodeName(device->intermediateGetSetPoint().get().responesCode)
					 << endl;
				break;

			case 'w':
				{
					cout << "Enter decimal device type (2=electric WH, 3=heat pump WH), "
						 << "units (0=F, 1=C), and two signed protocol values "
						 << "(-32767 to 32767 or unchanged). Use both <value> for equal setpoints.\n"
						 << "Examples: 3 0 120 unchanged, or 3 0 both 120\n> ";
					string input;
					if (!readCommand(ucm.restart, input)) { shutdown = true; break; }
					SetpointInput setpoints{};
					if (!parseSetpointInput(input, setpoints))
					{
						cout << "Invalid input. No command sent." << endl;
						break;
					}
					ostringstream words;
					words << uppercase << hex << setfill('0')
						  << "0x" << setw(4) << setpoints.first
						  << " 0x" << setw(4) << setpoints.second;
					cout << "Sending setpoint words " << words.str() << endl;
					const auto result = device->intermediateSetSetpoints(
						setpoints.deviceType, setpoints.units, setpoints.first, setpoints.second).get();
					TemperatureCheck check(TemperatureCheck::Clock::now(), "post_command", "");
					check.units = static_cast<int>(setpoints.units);
					check.deviceType = setpoints.deviceType;
					check.first = setpoints.first;
					check.second = setpoints.second;
					temperatures.configuration(result, check);
					cout << "Temperature setpoint SET: " << queryCompletion(result) << endl;
				}
				break;

			case 't':
				device->intermediateGetPresentTemperature().get();
				break;
			
			default:
				LOG(WARNING) << "invalid command";
				break;
		}
	}

	stopService = true;
	grid.stop();
	if (wakeWorker.joinable()) wakeWorker.join();
	if (commodity.joinable())
		commodity.join();
	if (!ucm.restart && automaticOutsideComm && !reportedDisconnected)
		reportOutsideCommunication(*device, OutsideCommuncatonStatusCode::No, "shutdown");
	device->shutDown();
	ucm.finishCommunication();
	return ucm.restart ? SessionResult::Restart : SessionResult::Quit;
}

bool perform_command(GridRefresh& grid, TemperatureReadbacks& temperatures, char cmd, unsigned int argument, unsigned int value, unsigned int units, bool hasEfficiency, unsigned int efficiency, const string& eventId, std::shared_ptr<ICEA2045DeviceUCM> dev){
	if (tolower(cmd) == 'v')
	{
		performAdvancedLoadUpReadback(eventId, argument, dev);
		return false;
	}
	const string commandName = scheduledCommandName(cmd);
	string argumentText = to_string(argument);
	if (tolower(cmd) == 'a')
		argumentText = "duration_minutes=" + to_string(argument)
			+ ";value=" + to_string(value)
			+ ";units=" + to_string(units)
			+ ";efficiency=" + (hasEfficiency ? to_string(efficiency) : "not_included");
	const string opcode1 = scheduledCommandOpcode1(cmd);
	const string opcode2 = tolower(cmd) == 'a' ? "" : to_string(argument);
	logCtaEvent(
		"command_sent", "outbound", commandName, "pending", argumentText,
		"", eventId, "schedule", opcode1, opcode2);
	ResponseCodes result;
	bool commandCompleted = true;
    switch (tolower(cmd)){
        case 'a': case 's': case 'e': case 'l': case 'g': case 'c':
            cout << commandName << endl;
            result = grid.command(*dev, {static_cast<char>(tolower(cmd)), argument,
                value, units, hasEfficiency, efficiency}, eventId);
            break;
        case 'o':
            cout << "outside communication found" << endl;
            result = grid.found(*dev);
            break;
        default:
			commandCompleted = false;
			logCtaEvent(
				"command_rejected", "internal", commandName, "invalid_command",
				argumentText, "execution=not_sent", eventId, "schedule", opcode1, opcode2);
            break;
    }
	if (commandCompleted)
	{
		string completionResult = responseCodeName(result.responesCode);
		string intermediateCode;
		string intermediateName;
		if (result.responesCode == ResponseCode::OK
				&& result.hasIntermediateResponseCode)
		{
			intermediateCode =
				to_string(static_cast<int>(result.intermediateResponseCode));
			intermediateName =
				intermediateResponseCodeName(result.intermediateResponseCode);
			if (result.intermediateResponseCode != 0x00)
				completionResult = intermediateName;
		}
		const CommandOutcome outcome(result);
		logCtaEvent(
			"command_completed", "outbound", commandName,
			completionResult, argumentText,
			outcome.details, eventId, "schedule", opcode1, opcode2,
			outcome.code, outcome.reason, "", "", intermediateCode, intermediateName);

		temperatures.command(result, tolower(cmd), argument, eventId);
		const bool shouldScheduleReadback = tolower(cmd) == 'a'
				&& result.responesCode == ResponseCode::OK
				&& result.hasIntermediateResponseCode
				&& result.intermediateResponseCode == 0x00;
		return shouldScheduleReadback;
	}
	return false;
}


void commodity_service_loop(UCMImpl& ucm, Rediscovery& rediscovery, TemperatureReadbacks& temperatures, SimpleTimeSyncSchedule& simpleSync,
	std::shared_ptr<ICEA2045DeviceUCM> dev,
	bool scheduleEnabled, bool automaticOutsideComm, const std::atomic<bool>& stop,
	chrono::steady_clock::time_point nextUtcSync){
    auto& grid = ucm.grid;
    time_t lastScheduleScan = 0;
    string lastScheduleError;
    const string pendingPrefix = "# cta-dispatch-pending ";
    const chrono::seconds schedulerInterval(1);
    bool presentTemperatureNotImplemented = false;
    const auto firstPoll = chrono::steady_clock::now();
    PeriodicRead commodity("get_commodity", "6", "0", 60, firstPoll);
    PeriodicRead temperature("get_present_temperature", "3", "4", 60, firstPoll);
    PeriodicRead state("query_operational_state", "18", "0", 30, firstPoll);
    const chrono::minutes outsideCommInterval(4);
    auto nextOutsideComm = chrono::steady_clock::now();
    auto refreshOutsideCommunication = [&] {
        const auto now = chrono::steady_clock::now();
        if (!stop && !grid.paused() && automaticOutsideComm && now >= nextOutsideComm)
        {
            nextOutsideComm = now + outsideCommInterval;
            reportOutsideCommunication(*dev, OutsideCommuncatonStatusCode::Found,
                "outside_communication_heartbeat");
        }
    };
    auto serviceSchedule = [&] {
	if (!scheduleEnabled || stop) return;
	lastScheduleScan = time(nullptr);
	string dispatchId;
	const char* scheduleStage = "read";
	try
	{
	ScheduleFile schedule;
	for (size_t index = 1; index < schedule.size() && !stop; ++index)
	{
	    string line = schedule.line(index);
	    const bool interrupted = line.compare(0, pendingPrefix.size(), pendingPrefix) == 0;
	    if (interrupted) line.erase(0, pendingPrefix.size());
	    if (line.empty() || line[0] == '#')
	        continue;

	    string timestampText, commandText, argumentText, eventId, valueText, unitsText, efficiencyText;
	    stringstream row(line);
	    getline(row, timestampText, ',');
	    getline(row, commandText, ',');
	    getline(row, argumentText, ',');
	    getline(row, eventId, ',');
	    getline(row, valueText, ',');
	    getline(row, unitsText, ',');
	    getline(row, efficiencyText, ',');
	    const auto trim = [](string& value)
	    {
	        while (!value.empty() && isspace(static_cast<unsigned char>(value.front())))
	            value.erase(value.begin());
	        while (!value.empty() && isspace(static_cast<unsigned char>(value.back())))
	            value.pop_back();
	    };
	    trim(timestampText);
	    trim(commandText);
	    trim(argumentText);
	    trim(eventId);
	    trim(valueText);
	    trim(unitsText);
	    trim(efficiencyText);

	    const bool pendingNotice = commandText == "n" || commandText == "N";
	    PendingEventInput notice;
	    time_t t;
	    unsigned long argumentValue = 0;
	    unsigned long advancedValue = 0;
	    unsigned long advancedUnits = 0;
	    unsigned long advancedEfficiency = 0;
	    try
	    {
	        size_t timestampEnd = 0;
	        const long long timestampValue = stoll(timestampText, &timestampEnd);
	        if (timestampEnd != timestampText.size())
	            throw invalid_argument("timestamp contains unexpected characters");
	        t = static_cast<time_t>(timestampValue);
	        if (pendingNotice)
	        {
	            if (!parsePendingEvent(commandText[0], argumentText, notice) ||
	                !valueText.empty() || !unitsText.empty() || !efficiencyText.empty())
	                throw invalid_argument("invalid pending notice");
	        }
	        else if (!argumentText.empty())
	        {
	            size_t argumentEnd = 0;
	            argumentValue = stoul(argumentText, &argumentEnd);
	            if (argumentEnd != argumentText.size())
	                throw invalid_argument("argument contains unexpected characters");
	        }
	        if (!valueText.empty())
	        {
	            size_t valueEnd = 0;
	            advancedValue = stoul(valueText, &valueEnd);
	            if (valueEnd != valueText.size())
	                throw invalid_argument("advanced value contains unexpected characters");
	        }
	        if (!unitsText.empty())
	        {
	            size_t unitsEnd = 0;
	            advancedUnits = stoul(unitsText, &unitsEnd);
	            if (unitsEnd != unitsText.size())
	                throw invalid_argument("advanced units contain unexpected characters");
	        }
	        if (!efficiencyText.empty())
	        {
	            size_t efficiencyEnd = 0;
	            advancedEfficiency = stoul(efficiencyText, &efficiencyEnd);
	            if (efficiencyEnd != efficiencyText.size())
	                throw invalid_argument("advanced efficiency contains unexpected characters");
	        }
	    }
	    catch (const exception& error)
	    {
	        LOG(ERROR) << "invalid schedule row retained: " << line
	                   << " (" << error.what() << ")";
	        continue;
	    }

	    if (commandText.size() != 1 || string("aselgcovnN").find(commandText[0]) == string::npos)
	    {
	        LOG(ERROR) << "invalid schedule command retained: " << line;
	        continue;
	    }
	    char cmd = commandText[0];
	    if (tolower(cmd) == 'a')
	    {
	        if (argumentText.empty() || valueText.empty() || unitsText.empty()
	            || argumentValue > 0xFFFF
	            || advancedValue == 0 || advancedValue > 0xFFFE
	            || advancedUnits > 0x03
	            || (!efficiencyText.empty() && advancedEfficiency > 10))
	        {
	            LOG(ERROR) << "invalid advanced load-up arguments retained: " << line;
	            continue;
	        }
	    }
	    else if (tolower(cmd) != 'v'
	             && (argumentValue > 0xFF || !valueText.empty() || !unitsText.empty()
	             || !efficiencyText.empty())
	    )
	    {
	        LOG(ERROR) << "invalid Basic DR arguments retained: " << line;
	        continue;
	    }

		dispatchId = eventId;
		if (interrupted)
		{
		    scheduleStage = "recover";
		    schedule.replace(index, "");
		    logCtaEvent("schedule_interrupted", "internal", scheduledCommandName(cmd),
		        "dispatch_unconfirmed", argumentText, "automatic_replay=disabled",
		        eventId, "schedule", scheduledCommandOpcode1(cmd));
		    LOG(WARNING) << "Skipping previously claimed schedule row: " << line;
		    continue;
		}
		refreshOutsideCommunication();
		if (!stop && time(nullptr) >= t)
		{
		    // Persist the claim before dispatch. A restart must never guess
		    // whether an interrupted transaction reached the heater.
		    scheduleStage = "claim";
		    schedule.replace(index, pendingPrefix + line + "\n");
		    string followUp;
		    cout<<t<<','<<cmd<<','<<argumentText<<" (DISPATCHING)\n";
		    try
		    {
		    // Notices never execute the event or schedule temperature readbacks.
		    if (pendingNotice)
		    {
		        sendPendingEvent(*dev, cmd, argumentText, notice, eventId, "schedule");
		    }
		    else if (perform_command(grid, temperatures,
		        cmd,
		        static_cast<unsigned int>(argumentValue),
		        static_cast<unsigned int>(advancedValue),
		        static_cast<unsigned int>(advancedUnits),
		        !efficiencyText.empty(),
		        static_cast<unsigned int>(advancedEfficiency),
		        eventId,
		        dev))
		    {
		        const unsigned int readbackDelaySeconds = 10;
		        time_t readbackTime;
		        time(&readbackTime);
		        followUp = to_string(readbackTime + readbackDelaySeconds)
		            + ",v," + to_string(readbackDelaySeconds) + ","
		            + eventId + ",,,\n";
		    }
		    }
		    catch (const exception& error)
		    {
		        logCtaEvent(
		            "command_exception",
		            "outbound",
		            scheduledCommandName(cmd),
		            "error",
		            argumentText,
		            string("execution=unknown ") + error.what(),
		            eventId,
		            "schedule",
		            scheduledCommandOpcode1(cmd),
		            tolower(cmd) == 'a' ? "" : argumentText);
		    }
		    scheduleStage = followUp.empty() ? "complete" : "save_readback";
		    schedule.replace(index, followUp);
		}
	}
	lastScheduleError.clear();
	}
	catch (const exception& error)
	{
	    const string details = string("stage=") + scheduleStage + " " + error.what();
	    if (lastScheduleError != details)
	    {
	        lastScheduleError = details;
	        LOG(ERROR) << "Schedule processing paused: " << lastScheduleError;
	        logCtaEvent("schedule_error", "internal", "schedule", "error", "",
	            lastScheduleError, dispatchId, "schedule");
		}
	}
    };
    while (!stop)
    {
	if (!grid.paused()) serviceSimpleTimeSync(*dev, simpleSync);
	refreshOutsideCommunication();
	serviceSchedule();
	if (!stop && !grid.paused()) temperatures.runDue(*dev);
	if (!stop && !grid.paused() && chrono::steady_clock::now() >= nextUtcSync)
		nextUtcSync = syncUtcTime(*dev, "periodic");

        // Schedule rows use whole wall-clock seconds. Never interrupt an
        // exchange, but check for due commands before starting another poll.
        if (scheduleEnabled && time(nullptr) != lastScheduleScan) serviceSchedule();
        if (servicePoll(commodity, ucm, [&] { return dev->intermediateGetCommodity().get(); }))
            serviceSchedule();
        if (!presentTemperatureNotImplemented &&
            servicePoll(temperature, ucm, [&] {
                auto result = dev->intermediateGetPresentTemperature().get();
                presentTemperatureNotImplemented = result.responesCode == ResponseCode::OK &&
                    result.hasIntermediateResponseCode && result.intermediateResponseCode == 0x01;
                return result;
            }))
            serviceSchedule();
        // A state reply closes the commodity CSV row. Keep that order on retry.
        if ((!commodity.pending() || state.pending()) &&
            servicePoll(state, ucm, [&] { return dev->basicQueryOperationalState().get(); }))
            serviceSchedule();
        if (!stop && !grid.paused() && rediscovery.poll(*dev, ucm.recoveryGeneration()))
        {
            presentTemperatureNotImplemented = false;
            temperatures.rediscovered(ucm);
            nextUtcSync = chrono::steady_clock::now();
            if (automaticOutsideComm) nextOutsideComm = chrono::steady_clock::now();
        }
        if (scheduleEnabled && time(nullptr) != lastScheduleScan) serviceSchedule();
        auto wake = chrono::steady_clock::now() + schedulerInterval;
        for (auto* poll : {&commodity, &temperature, &state})
            if (poll->pending()) wake = min(wake, poll->retryAt);
        this_thread::sleep_until(wake);
    }
    for (auto* poll : {&commodity, &temperature, &state})
        if (poll->pending()) finishPoll(*poll, poll->failure);
}
