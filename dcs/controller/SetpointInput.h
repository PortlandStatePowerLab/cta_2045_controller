#ifndef CTA_CONTROLLER_SETPOINT_INPUT_H_
#define CTA_CONTROLLER_SETPOINT_INPUT_H_

#include <string>
#include <cta2045/message/ConvertEnums.h>

struct SetpointInput
{
	unsigned short deviceType;
	cea2045::TemperatureUnits units;
	unsigned short first;
	unsigned short second;
};

bool parseSetpointInput(const std::string& line, SetpointInput& input);

#endif
