#pragma once

namespace cea2045 {

// Section 11.5.1. The fourth byte is a level in both GET and SET replies.
struct UserPreference
{
    int type = -1;
    int level = -1;

    static bool validType(unsigned value)
    {
        return value <= 1 || (value >= 128 && value <= 255);
    }

    static bool valid(unsigned type, unsigned level)
    {
        return validType(type) && level <= (type < 128 ? 10u : 255u);
    }

    static UserPreference decode(const unsigned char* payload, unsigned length)
    {
        UserPreference result;
        if (length == 4)
        {
            result.type = payload[2];
            result.level = payload[3];
        }
        return result;
    }
};

} // namespace cea2045
