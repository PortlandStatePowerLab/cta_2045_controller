#ifndef CTA_CONTROLLER_UTC_CLOCK_H_
#define CTA_CONTROLLER_UTC_CLOCK_H_

#include <cstdint>
#include <ctime>
#include <iosfwd>
#include <string>

struct CtaUtcTime
{
	std::uint32_t seconds;
	std::int8_t zoneQuarterHours;
	std::uint8_t dstQuarterHours;
};

bool encodeCtaUtcTime(std::time_t now, std::istream& leapTable, CtaUtcTime& result, std::string& error);
bool readSystemCtaUtcTime(CtaUtcTime& result, std::string& error);

#endif
