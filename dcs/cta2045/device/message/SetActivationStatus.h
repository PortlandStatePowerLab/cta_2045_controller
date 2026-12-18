#pragma once

#include "Message.h"
#include <cstring>
#include <stdexcept>

namespace cea2045 {

class SetActivationStatus : public Message
{
    unsigned char frame[42] = {0x08, 0x02, 0, 0, 0x0A, 0x01};
public:
    SetActivationStatus(unsigned index, unsigned status, const std::vector<unsigned char>& key)
        : Message(MessageCode::SET_ACTIVATION_STATUS_REQUEST)
    {
        if (!validActivationIndex(index) || !validActivationStatus(status) || key.size() > 32)
            throw std::invalid_argument("Invalid activation index, status or key length");
        frame[3] = static_cast<unsigned char>(4 + key.size());
        frame[6] = static_cast<unsigned char>(index);
        frame[7] = static_cast<unsigned char>(status);
        if (!key.empty()) std::memcpy(frame + 8, key.data(), key.size());
        const auto checksum = Checksum::calculate(frame, 8 + key.size());
        std::memcpy(frame + 8 + key.size(), &checksum, sizeof(checksum));
    }
    int getNumBytes() override { return frame[3] + 6; }
    unsigned char* getBuffer() override { return frame; }
};

} // namespace cea2045
