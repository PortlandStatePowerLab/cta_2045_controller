#ifndef CTA_CONTROLLER_RELATIVE_PRICE_INPUT_H_
#define CTA_CONTROLLER_RELATIVE_PRICE_INPUT_H_

#include <cmath>
#include <sstream>
#include <string>

inline double relativePriceRatio(unsigned char code)
{
	return (code - 1.0) * (code + 63.0) / 8192.0;
}

inline bool parseRelativePrice(const std::string& token, unsigned char& code)
{
	if (token == "unknown")
	{
		code = 0x00;
		return true;
	}

	std::istringstream number(token);
	double ratio;
	char trailing;
	if (!(number >> ratio) || (number >> trailing) || !std::isfinite(ratio) || ratio < 0)
		return false;
	code = ratio > relativePriceRatio(0xfe) ? 0xff
		: static_cast<unsigned char>(std::lround(std::sqrt(8192 * ratio + 1024) - 31));
	return true;
}

inline unsigned int pricePeriodSeconds(unsigned char code)
{
	return 2u * code * code;
}

inline bool parsePricePeriod(const std::string& token, unsigned char& code)
{
	if (token == "unknown")
	{
		code = 0x00;
		return true;
	}

	std::istringstream number(token);
	double seconds;
	char trailing;
	if (!(number >> seconds) || (number >> trailing) || !std::isfinite(seconds) || seconds <= 0)
		return false;
	if (seconds > pricePeriodSeconds(0xfe))
		code = 0xff;
	else
	{
		const long quantized = std::lround(std::sqrt(seconds / 2));
		code = static_cast<unsigned char>(quantized < 1 ? 1 : quantized);
	}
	return true;
}

#endif
