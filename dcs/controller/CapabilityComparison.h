#pragma once

#include <array>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <cta2045/device/message/Message.h>

// CTA-2045-B 11.1.1.2. Bits 9-31 are reserved.
static constexpr std::array<const char*, 9> capabilityNames{{
    "Cycling", "Tier Mode", "Price Mode", "Temperature Offset",
    "Continuously Variable Power", "Discretely Variable Power",
    "Advanced Load Up", "Price Stream", "SGD Efficiency Level"
}};

inline std::string bitmapHex(std::uint32_t value)
{
    std::ostringstream out;
    out << "0x" << std::uppercase << std::hex << std::setw(8) << std::setfill('0') << value;
    return out.str();
}

struct CapabilityComparison
{
    std::string details;
    std::string warning;

    CapabilityComparison(const cea2045::ResponseCodes& before, const cea2045::ResponseCodes& after,
                         unsigned bit, bool sameSession)
    {
        details = "before=" + (before.hasCapabilityBitmap ? bitmapHex(before.capabilityBitmap) : "unavailable")
                + " after=" + (after.hasCapabilityBitmap ? bitmapHex(after.capabilityBitmap) : "unavailable");
        if (!sameSession || !before.hasCapabilityBitmap || !after.hasCapabilityBitmap)
        {
            details += " other_bits=unavailable";
            if (!sameSession) details += " reason=communication_reset_or_recovery";
            return;
        }

        const auto changed = (before.capabilityBitmap ^ after.capabilityBitmap)
                           & ~(std::uint32_t{1} << bit);
        details += changed ? " other_bits=changed" : " other_bits=unchanged";
        details += " other_mask=" + bitmapHex(changed);
        for (unsigned i = 0; i < 32; ++i)
        {
            const auto mask = std::uint32_t{1} << i;
            if (!(changed & mask)) continue;
            const std::string transition = after.capabilityBitmap & mask ? "0->1" : "1->0";
            const std::string name = i < capabilityNames.size() ? capabilityNames[i] : "Reserved";
            details += " bit" + std::to_string(i) + "=" + transition;
            warning += "  Bit " + std::to_string(i) + " (" + name + ") " + transition + "\n";
        }
    }
};
