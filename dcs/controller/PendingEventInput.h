#pragma once

#include <cta2045/message/ConvertEnums.h>
#include <cstdint>
#include <sstream>
#include <string>

struct PendingEventInput
{
    unsigned char code = 0;
    std::string details;
};

inline bool parsePendingEvent(char command, const std::string& input, PendingEventInput& result)
{
    std::istringstream stream(input);
    std::string token, extra;
    if (!(stream >> token) || (stream >> extra)) return false;
    if (command == 'n' && token == "unknown") token = "0";
    if (command == 'N' && token == "cancel") token = "2";
    if (token.find_first_not_of("0123456789") != std::string::npos) return false;
    std::uint64_t value = 0;
    for (char digit : token)
    {
        value = value * 10 + (digit - '0');
        if (value > UINT32_MAX) return false;
    }
    if (command == 'N')
    {
        if (!cea2045::isPendingEventType(value)) return false;
        result.code = static_cast<unsigned char>(value);
        result.details = value == END_SHED ? "cancel_pending_notice" :
            "pending_basic_opcode=" + std::to_string(value);
        return true;
    }
    if (command != 'n') return false;

    // Section 10.1.2. Round up like the conformance schedule compiler.
    unsigned code = 0;
    while (code < 255 && 2u * code * code < value) ++code;
    result.code = static_cast<unsigned char>(code);
    result.details = "time_until_event_seconds=" + (code == 0 ? std::string("unknown") :
        code == 255 ? std::string("over_129032") : std::to_string(2u * code * code));
    return true;
}
