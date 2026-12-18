#pragma once
#include <cta2045/message/ActivationReply.h>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

struct ActivationInput
{
    unsigned index = 0;
    unsigned status = 0;
    bool keyed = false;
};

inline bool parseActivationInput(const std::string& line, bool setting, ActivationInput& input)
{
    std::istringstream fields(line);
    ActivationInput parsed;
    std::string option, extra;
    auto readByte = [&](unsigned& value) {
        std::string token;
        if (!(fields >> token) || token.size() > 3 ||
            token.find_first_not_of("0123456789") != std::string::npos) return false;
        value = static_cast<unsigned>(std::stoul(token));
        return value <= 255;
    };
    if (!readByte(parsed.index) || !cea2045::validActivationIndex(parsed.index)) return false;
    if (setting)
    {
        if (!readByte(parsed.status) || !cea2045::validActivationStatus(parsed.status)) return false;
        if (fields >> option)
        {
            if (option != "key" || (fields >> extra)) return false;
            parsed.keyed = true;
        }
    }
    else if (fields >> extra) return false;
    input = parsed;
    return true;
}

inline bool readActivationKey(const char* path, std::vector<unsigned char>& key)
{
    key.clear();
    if (!path || !*path) return false;
    std::ifstream input(path, std::ios::binary);
    char bytes[33];
    input.read(bytes, sizeof(bytes));
    const auto count = input.gcount();
    if (input.bad() || !input.eof() || count < 1 || count > 32) return false;
    key.assign(bytes, bytes + count);
    return true;
}
