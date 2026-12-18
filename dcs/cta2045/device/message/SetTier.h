#pragma once

#include "Message.h"
#include <cstring>
#include <stdexcept>

namespace cea2045 {

class SetTier : public Message
{
    unsigned char frame[16] = {0x08, 0x02, 0, 0, GET_SET, TIER};
public:
    explicit SetTier(const TierValues& tier) : Message(MessageCode::SET_TIER_REQUEST)
    {
        if (!tier.valid()) throw std::invalid_argument("Invalid tier or expiration");
        // Unlike GET replies, SET encodes both tier fields as big-endian words.
        frame[3] = tier.next >= 0 ? 10 : tier.expiration >= 0 ? 8 : 4;
        frame[7] = static_cast<unsigned char>(tier.current);
        if (tier.expiration >= 0)
            for (unsigned i = 0; i < 4; ++i)
                frame[8 + i] = static_cast<unsigned char>(tier.expiration >> (24 - 8 * i));
        if (tier.next >= 0) frame[13] = static_cast<unsigned char>(tier.next);
        const unsigned size = 4 + frame[3];
        const auto checksum = Checksum::calculate(frame, size);
        std::memcpy(frame + size, &checksum, sizeof(checksum));
    }
    int getNumBytes() override { return frame[3] + 6; }
    unsigned char* getBuffer() override { return frame; }
};

} // namespace cea2045
