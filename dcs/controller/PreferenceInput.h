#pragma once

#include <cta2045/message/UserPreference.h>
#include <sstream>
#include <string>

inline bool parsePreferenceInput(const std::string& input, bool setting, cea2045::UserPreference& result)
{
    if (input.find_first_not_of("0123456789 \t\r\n") != std::string::npos) return false;
    std::istringstream fields(input);
    cea2045::UserPreference parsed;
    std::string extra;
    if (!(fields >> parsed.type) || !cea2045::UserPreference::validType(parsed.type)) return false;
    if (setting && (!(fields >> parsed.level) ||
        !cea2045::UserPreference::valid(parsed.type, parsed.level))) return false;
    if (fields >> extra) return false;
    result = parsed;
    return true;
}
