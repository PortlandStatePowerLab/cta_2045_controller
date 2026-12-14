#include "SetpointInput.h"

#include <sstream>

static bool parseDecimal(const std::string& token, long minimum, long maximum, long& value)
{
	std::istringstream number(token);
	char extra;
	return (number >> value) && !(number >> extra) && value >= minimum && value <= maximum;
}

static bool parseSetpoint(const std::string& token, unsigned short& word)
{
	if (token == "unchanged")
	{
		word = 0x8000;
		return true;
	}

	long value;
	if (!parseDecimal(token, -32767, 32767, value))
		return false;
	word = static_cast<unsigned short>(value);
	return true;
}

bool parseSetpointInput(const std::string& line, SetpointInput& input)
{
	std::istringstream fields(line);
	std::string device, units, first, second, extra;
	long deviceValue, unitsValue;
	SetpointInput parsed{};
	if (!(fields >> device >> units >> first >> second) || (fields >> extra)
		|| !parseDecimal(device, 0, 65535, deviceValue)
		|| !parseDecimal(units, 0, 1, unitsValue)
		|| !parseSetpoint(second, parsed.second))
		return false;

	if (first == "both")
		parsed.first = parsed.second;
	else if (!parseSetpoint(first, parsed.first))
		return false;

	parsed.deviceType = static_cast<unsigned short>(deviceValue);
	parsed.units = static_cast<cea2045::TemperatureUnits>(unitsValue);
	input = parsed;
	return true;
}
