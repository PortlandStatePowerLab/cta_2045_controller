#pragma once

namespace cea2045 {

inline bool validActivationIndex(unsigned value)
{
    return value == 0 || (value >= 128 && value <= 255);
}

inline bool validActivationStatus(unsigned value)
{
    return value <= 1 || (value >= 128 && value <= 255);
}

// Section 11.4.1 uses the third byte for the index, not an Intermediate status.
struct ActivationReply
{
    int index = -1;
    int status = -1;       // GET only
    int response = -1;     // SET only

    static ActivationReply decode(const unsigned char* payload, unsigned length)
    {
        ActivationReply result;
        if (length != 4) return result;
        result.index = payload[2];
        if (payload[1] == 0x80) result.status = payload[3];
        else if (payload[1] == 0x81) result.response = payload[3];
        return result;
    }

    bool valid() const
    {
        if (!validActivationIndex(index)) return false;
        if (status >= 0) return validActivationStatus(status);
        return (response >= 0 && response <= 7) || (response >= 128 && response <= 255);
    }

    const char* name() const
    {
        if (!valid()) return "invalid_response";
        if (status >= 0)
            return status == 0 ? "deactivated" : status == 1 ? "activated" : "manufacturer_specific";
        switch (response)
        {
        case 0: return "activation_accepted";
        case 1: return "already_activated";
        case 2: return "activation_key_incorrect";
        case 3: return "temporary_lockout";
        case 4: return "deactivation_accepted";
        case 5: return "cannot_deactivate";
        case 6: return "already_deactivated";
        case 7: return "deactivation_key_incorrect";
        default: return "manufacturer_specific";
        }
    }
};

} // namespace cea2045
