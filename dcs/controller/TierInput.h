#pragma once
#include <cta2045/message/TierValues.h>
#include <sstream>
#include <string>

inline bool parseTierInput(const std::string& input, cea2045::TierValues& tier)
{
    std::istringstream fields(input);
    std::string token;
    unsigned count = 0;
    cea2045::TierValues parsed;
    while (fields >> token)
    {
        if (count == 3 || token.find_first_not_of("0123456789") != std::string::npos)
            return false;
        std::int64_t value = 0;
        for (char digit : token)
        {
            value = value * 10 + (digit - '0');
            if (value > UINT32_MAX) return false;
        }
        if (count == 1) parsed.expiration = value;
        else
        {
            if (value > 255) return false;
            if (count == 0) parsed.current = static_cast<int>(value);
            else parsed.next = static_cast<int>(value);
        }
        ++count;
    }
    if (!parsed.valid()) return false;
    tier = parsed;
    return true;
}

inline std::string tierDetails(const cea2045::TierValues& tier)
{
    std::string text = "current_tier=" + std::to_string(tier.current);
    if (tier.expiration >= 0) text += ";expiration_utc_since_2000=" + std::to_string(tier.expiration);
    if (tier.next >= 0) text += ";next_tier=" + std::to_string(tier.next);
    return text;
}
