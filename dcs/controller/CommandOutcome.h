#pragma once

#include <cta2045/device/message/Message.h>
#include <string>

inline const char* linkNakReasonName(cea2045::LinkLayerNakCode reason)
{
	switch (reason)
	{
	case cea2045::LinkLayerNakCode::NO_REASON:
		return "No reason";
	case cea2045::LinkLayerNakCode::INVALID_BYTE:
		return "Invalid byte";
	case cea2045::LinkLayerNakCode::INVALID_LENGTH:
		return "Invalid length";
	case cea2045::LinkLayerNakCode::CHECKSUM_ERROR:
		return "Checksum error";
	case cea2045::LinkLayerNakCode::RESERVED:
		return "Reserved";
	case cea2045::LinkLayerNakCode::MESSAGE_TIMEOUT:
		return "Message timeout";
	case cea2045::LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE:
		return "Unsupported message type";
	case cea2045::LinkLayerNakCode::REQUEST_NOT_SUPPORTED:
		return "Request not supported";
	case cea2045::LinkLayerNakCode::NONE:
		return "Unknown link NAK reason";
	}

	return "Unknown link NAK reason";
}

inline const char* appNakReasonName(unsigned char reason)
{
	switch (reason)
	{
	case 0x00:
		return "No reason given";
	case 0x01:
		return "Opcode1 not supported";
	case 0x02:
		return "Opcode2 invalid";
	case 0x03:
		return "Busy";
	case 0x04:
		return "Invalid message length";
	case 0x05:
		return "Customer override is in effect";
	default:
		return "Reserved or unknown application NAK reason";
	}
}

// Acknowledgment does not establish the heater's physical state (Table 10-2).
inline const char* commandAssessment(const cea2045::ResponseCodes& result)
{
    using cea2045::ResponseCode;
    switch (result.responesCode)
    {
    case ResponseCode::OK:
        return result.hasIntermediateResponseCode && result.intermediateResponseCode != 0
            ? "execution=application_error" : "execution=application_acknowledged";
    case ResponseCode::NAK: return "execution=link_rejected";
    case ResponseCode::APPLICATION_NAK: return "execution=application_rejected";
    case ResponseCode::PAYLOAD_TOO_LARGE:
    case ResponseCode::PAYLOAD_NOT_NEGOTIATED:
    case ResponseCode::MESSAGE_TYPE_UNSUPPORTED:
    case ResponseCode::CAPABILITY_UNKNOWN:
    case ResponseCode::CAPABILITY_UNSUPPORTED:
        return "execution=not_sent";
    case ResponseCode::SEND_ERROR: return "execution=unknown transmission=failed_or_incomplete";
    case ResponseCode::TIMEOUT: return "execution=unknown link_ack=received";
    default: return "execution=unknown";
    }
}

struct CommandOutcome
{
    std::string details, code, reason;

    explicit CommandOutcome(const cea2045::ResponseCodes& result, std::string context = {})
        : details(context.empty() ? commandAssessment(result) : context + " " + commandAssessment(result))
    {
        if (result.responesCode == cea2045::ResponseCode::NAK)
        {
            code = std::to_string(result.linkNakByte);
            reason = linkNakReasonName(result.nak);
        }
        else if (result.responesCode == cea2045::ResponseCode::APPLICATION_NAK)
        {
            code = std::to_string(result.applicationNakReason);
            reason = appNakReasonName(result.applicationNakReason);
        }
    }
};
