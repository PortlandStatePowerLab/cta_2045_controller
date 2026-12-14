#ifndef CTA_CONTROLLER_POWER_LEVEL_INPUT_H_
#define CTA_CONTROLLER_POWER_LEVEL_INPUT_H_

#include <sstream>
#include <string>

struct PowerLevelInput
{
	std::string direction;
	int percent;
	unsigned char opcode2;
};

inline bool parsePowerLevelInput(const std::string& line, PowerLevelInput& input)
{
	std::istringstream fields(line);
	std::string direction, percentage, extra;
	if (!(fields >> direction >> percentage) || (fields >> extra)
		|| (direction != "absorb" && direction != "produce"))
		return false;

	std::istringstream number(percentage);
	int percent;
	char trailing;
	if (!(number >> percent) || (number >> trailing) || percent < 0 || percent > 100)
		return false;

	const int scaled = (percent * 127 + 50) / 100;
	const int directionBit = direction == "produce" ? 0x80 : 0;
	input = {direction, percent, static_cast<unsigned char>(scaled | directionBit)};
	return true;
}

#endif
