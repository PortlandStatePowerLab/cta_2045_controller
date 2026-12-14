#ifndef CTA2045_SET_UTC_TIME_H_
#define CTA2045_SET_UTC_TIME_H_

#include <cstdint>
#include "Message.h"
#include "../../message/CEA2045Message.h"
#include "../../util/Checksum.h"

namespace cea2045 {

class SetUtcTime : public Message
{
public:
	SetUtcTime(std::uint32_t seconds, std::int8_t zone, std::uint8_t dst)
		: Message(MessageCode::SET_UTC_TIME_REQUEST)
	{
		m_frame.header.msgType1 = INTERMEDIATE_MSG_TYP1;
		m_frame.header.msgType2 = INTERMEDIATE_MSG_TYP2;
		m_frame.header.length = htobe16(8);
		m_frame.opCode1 = SET_UTC_TIME;
		m_frame.opCode2 = CLEAR_OP_CODE2;
		m_frame.utcSeconds = htobe32(seconds);
		m_frame.zoneQuarterHours = zone;
		m_frame.dstQuarterHours = dst;
		m_frame.checksum = Checksum::calculate(getBuffer(), sizeof(m_frame) - sizeof(m_frame.checksum));
	}

	int getNumBytes() override { return sizeof(m_frame); }
	unsigned char* getBuffer() override { return reinterpret_cast<unsigned char*>(&m_frame); }

private:
	struct Frame
	{
		cea2045MessageHeader header;
		unsigned char opCode1;
		unsigned char opCode2;
		std::uint32_t utcSeconds;
		std::int8_t zoneQuarterHours;
		std::uint8_t dstQuarterHours;
		unsigned short checksum;
	} __attribute__((packed));

	Frame m_frame{};
};

}

#endif
