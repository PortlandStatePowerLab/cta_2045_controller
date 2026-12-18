#pragma once

#include <cstdint>

namespace cea2045 {

// CTA-2045-B 11.1.4. Negative values denote absent fields, preserving 0 and 255.
struct TierValues
{
    int current = -1;
    std::int64_t expiration = -1; // UTC seconds since 2000-01-01
    int next = -1;

    static bool validTier(int value)
    {
        return (value >= 0 && value <= 6) || value == 255;
    }

    bool valid() const
    {
        return validTier(current) && expiration >= -1 && expiration <= UINT32_MAX &&
            (next == -1 || (expiration >= 0 && validTier(next)));
    }

    static bool getLength(unsigned length)
    {
        return length == 4 || length == 8 || length == 9;
    }

    static TierValues decode(const unsigned char* payload, unsigned length)
    {
        TierValues values;
        if (!getLength(length) || payload[2] != 0) return values;
        values.current = payload[3];
        if (length >= 8)
        {
            values.expiration = 0;
            for (unsigned i = 4; i < 8; ++i)
                values.expiration = (values.expiration << 8) | payload[i];
        }
        if (length == 9) values.next = payload[8];
        return values;
    }
};

} // namespace cea2045
