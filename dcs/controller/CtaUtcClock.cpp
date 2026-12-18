#include "CtaUtcClock.h"

#include <fstream>
#include <limits>
#include <sstream>
#include <sys/timex.h>

namespace {

constexpr std::int64_t unixSecondsAtCtaEpoch = 946684800;
constexpr std::int64_t ntpSecondsAtUnixEpoch = 2208988800;
constexpr int secondsPerQuarterHour = 15 * 60;

bool readLeapCorrection(std::istream& table, std::int64_t nowNtp, std::int64_t& correction)
{
	const auto ctaEpochNtp = ntpSecondsAtUnixEpoch + unixSecondsAtCtaEpoch;
	std::int64_t expiration = 0;
	std::int64_t previous = 0;
	int epochOffset = 0;
	int currentOffset = 0;
	bool haveEpochOffset = false;
	std::string line;
	while (std::getline(table, line))
	{
		const auto first = line.find_first_not_of(" \t\r");
		if (first == std::string::npos)
			continue;
		if (line.compare(first, 2, "#@") == 0)
		{
			std::istringstream expirationField(line.substr(first + 2));
			if (!(expirationField >> expiration))
				return false;
			continue;
		}
		if (line[first] == '#')
			continue;

		std::istringstream row(line);
		std::int64_t effective;
		int offset;
		if (!(row >> effective >> offset) || effective <= previous)
			return false;
		previous = effective;
		if (effective <= ctaEpochNtp)
		{
			haveEpochOffset = true;
			epochOffset = offset;
		}
		if (effective <= nowNtp)
			currentOffset = offset;
	}

	if (!table.eof() || !haveEpochOffset || nowNtp >= expiration)
		return false;
	correction = static_cast<std::int64_t>(currentOffset) - epochOffset;
	return true;
}

bool readZoneOffsets(std::time_t now, CtaUtcTime& result)
{
	std::tm local{};
	if (!localtime_r(&now, &local) || local.tm_isdst < 0)
		return false;

	int dstSeconds = 0;
	const long effectiveOffset = local.tm_gmtoff;
	if (local.tm_isdst > 0)
	{
		// Interpret the same local wall time in standard time to find the DST delta.
		local.tm_isdst = 0;
		const std::time_t standard = std::mktime(&local);
		if (standard == static_cast<std::time_t>(-1))
			return false;
		const double delta = std::difftime(standard, now);
		if (delta < 0 || delta > 255 * secondsPerQuarterHour)
			return false;
		dstSeconds = static_cast<int>(delta);
	}

	const long standardSeconds = effectiveOffset - dstSeconds;
	const long zone = standardSeconds / secondsPerQuarterHour;
	const int dst = dstSeconds / secondsPerQuarterHour;
	if (standardSeconds % secondsPerQuarterHour != 0 || dstSeconds % secondsPerQuarterHour != 0
		|| zone < std::numeric_limits<std::int8_t>::min()
		|| zone > std::numeric_limits<std::int8_t>::max())
		return false;

	result.zoneQuarterHours = static_cast<std::int8_t>(zone);
	result.dstQuarterHours = static_cast<std::uint8_t>(dst);
	return true;
}

}

bool encodeCtaUtcTime(std::time_t now, std::istream& leapTable, CtaUtcTime& result, std::string& error)
{
	const auto unixSeconds = static_cast<std::int64_t>(now);
	if (unixSeconds < unixSecondsAtCtaEpoch
		|| unixSeconds > std::numeric_limits<std::int64_t>::max() - ntpSecondsAtUnixEpoch)
	{
		error = "clock_outside_cta_epoch";
		return false;
	}

	std::int64_t leapCorrection;
	if (!readLeapCorrection(leapTable, unixSeconds + ntpSecondsAtUnixEpoch, leapCorrection))
	{
		error = "invalid_or_expired_leap_second_table";
		return false;
	}

	const auto elapsed = unixSeconds - unixSecondsAtCtaEpoch;
	if (elapsed < -leapCorrection
		|| elapsed > std::numeric_limits<std::uint32_t>::max() - leapCorrection)
	{
		error = "clock_outside_cta_epoch";
		return false;
	}

	CtaUtcTime encoded{};
	if (!readZoneOffsets(now, encoded))
	{
		error = "unrepresentable_time_zone_offset";
		return false;
	}
	encoded.seconds = static_cast<std::uint32_t>(elapsed + leapCorrection);
	result = encoded;
	error.clear();
	return true;
}

bool SimpleTimeSyncSchedule::take(std::time_t now, std::tm& local, bool& manual)
{
	// The first scheduler pass during minute zero represents the local hour.
	// Epoch seconds distinguish the two occurrences of a repeated DST hour.
	if ((!automatic && !requested) || now < 0 || !localtime_r(&now, &local) || local.tm_min != 0)
		return false;
	const auto boundary = now - local.tm_sec;
	if (boundary == lastBoundary)
		return false;
	lastBoundary = boundary;
	manual = requested.exchange(false);
	return true;
}

bool synchronizedSystemTime(std::time_t& now, std::string& error)
{
	struct timex clockStatus{};
	const int state = adjtimex(&clockStatus);
	if (state < 0 || state == TIME_ERROR)
	{
		error = "clock_not_synchronized";
		return false;
	}
	if (state == TIME_OOP)
	{
		error = "leap_second_in_progress";
		return false;
	}

	now = clockStatus.time.tv_sec;
	error.clear();
	return true;
}

bool readSystemCtaUtcTime(CtaUtcTime& result, std::string& error)
{
	std::time_t now;
	if (!synchronizedSystemTime(now, error))
		return false;
	std::ifstream leapTable("/usr/share/zoneinfo/leap-seconds.list");
	if (!leapTable)
	{
		error = "leap_second_table_unavailable";
		return false;
	}
	return encodeCtaUtcTime(now, leapTable, result, error);
}
