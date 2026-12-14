#ifndef CTA2045_RELATIVE_PRICE_GROUP_H_
#define CTA2045_RELATIVE_PRICE_GROUP_H_

#include <array>
#include "Basic.h"

namespace cea2045 {

class RelativePriceGroup : public Message
{
public:
	RelativePriceGroup(unsigned char present, unsigned char next, unsigned char remaining)
		: Message(MessageCode::NONE),
		  frames{{
			{MessageCode::BASIC_PRESENT_RELATIVE_PRICE_REQUEST, PRESENT_RELATIVE_PRICE, present},
			{MessageCode::BASIC_NEXT_RELATIVE_PRICE_REQUEST, NEXT_RELATIVE_PRICE, next},
			{MessageCode::BASIC_TIME_REMAINING_PRICE_REQUEST, TIME_REMAINING_PRICE, remaining}
		  }}
	{
	}

	int getNumBytes() override { return frames.front().getNumBytes(); }
	unsigned char* getBuffer() override { return frames.front().getBuffer(); }

	std::array<Basic, 3> frames;
};

}

#endif
