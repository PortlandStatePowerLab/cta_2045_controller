#include <cassert>
#include <cstring>
#include <initializer_list>
#include <utility>
#include <vector>

#include <cta2045/device/CEA2045DeviceUCM.h>
#include <cta2045/linklayer/LinkLayerCommImpl.h>
#include <cta2045/processmessage/ProcessMessageUCM.h>
#include <cta2045/util/Checksum.h>

#include "unit/linklayer/LinkLayerMock.h"
#include "unit/linklayer/ProcessMessageMock.h"
#include "unit/processmessage/UCM.h"

using Bytes = std::vector<unsigned char>;

static Bytes makeFrame(unsigned char type1, unsigned char type2, const Bytes& payload)
{
    Bytes frame{type1, type2, 0, static_cast<unsigned char>(payload.size())};
    frame.insert(frame.end(), payload.begin(), payload.end());
    const auto checksum = Checksum::calculate(frame.data(), frame.size());
    const auto* checksumBytes = reinterpret_cast<const unsigned char*>(&checksum);
    frame.insert(frame.end(), checksumBytes, checksumBytes + sizeof(checksum));
    return frame;
}

static ResponseCodes exchange(
    bool queryState, std::initializer_list<std::pair<unsigned char, unsigned char>> replies)
{
    LinkLayerMock link;
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&link, &processor);
    std::vector<unsigned char> frames;
    for (const auto& reply : replies)
    {
        const auto frame = makeFrame(0x08, 0x01, {reply.first, reply.second});
        frames.insert(frames.end(), frame.begin(), frame.end());
    }
    link.bufferResponse(frames.data(), frames.size(), false);
    auto result = queryState ? device.basicQueryOperationalState() : device.basicShed(0);
    device.processNextRequest();
    assert(processor.ackNakCount == 1);
    assert(processor.basicCount == static_cast<int>(replies.size()));
    return result.get();
}

class RecordingPort : public ICommunicationPort
{
public:
    explicit RecordingPort(const Bytes& frame) : incoming(frame) {}
    bool open() override { return true; }
    void close() override {}
    int send(const unsigned char* buffer, int length) override
    {
        sent.emplace_back(buffer, buffer + length);
        return length;
    }
    int recv(unsigned char* buffer, int length, int) override
    {
        assert(incoming.size() <= static_cast<unsigned int>(length));
        if (incoming.empty())
            return 0;
        const int count = incoming.size();
        std::memcpy(buffer, incoming.data(), count);
        incoming.clear();
        return count;
    }

    Bytes incoming;
    std::vector<Bytes> sent;
};

static std::vector<Bytes> receive(const Bytes& incoming)
{
    RecordingPort port(incoming);
    LinkLayerCommImpl link(&port);
    cea2045test::processmessage::UCM ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    ReceiveBuffer buffer(4096);
    device.recvOne(buffer);
    return port.sent;
}

static void checkOutboundReplies()
{
    const Bytes linkAck{0x06, 0x00};
    const std::vector<Bytes> ackOnly{linkAck};
    const auto checkBasicReply = [&](const Bytes& payload, unsigned char opcode, unsigned char code) {
        const std::vector<Bytes> expected{linkAck, makeFrame(0x08, 0x01, {opcode, code})};
        assert(receive(makeFrame(0x08, 0x01, payload)) == expected);
    };
    checkBasicReply({0xFF, 0}, APP_NAK, 0x01);
    checkBasicReply({CUST_OVERRIDE, 2}, APP_NAK, 0x02);
    checkBasicReply({CUST_OVERRIDE}, APP_NAK, 0x04);
    checkBasicReply({CUST_OVERRIDE, 0, 0}, APP_NAK, 0x04);
    checkBasicReply({CUST_OVERRIDE, 1}, APP_ACK, CUST_OVERRIDE);
    assert(receive(makeFrame(0x08, 0x01, {APP_NAK, 2})) == ackOnly);
    assert(receive(makeFrame(0x08, 0x01, {APP_ACK, SHED})) == ackOnly);
    assert(receive(linkAck).empty());

    const std::vector<Bytes> unsupportedType{{0x15, 0x06}};
    const std::vector<Bytes> unsupportedLinkRequest{{0x15, 0x07}};
    const std::vector<Bytes> checksumError{{0x15, 0x03}};
    assert(receive(makeFrame(0x09, 0x05, {0, 0})) == unsupportedType);
    assert(receive(makeFrame(0x08, 0x03, {0x17, 0})) == unsupportedLinkRequest);
    auto corrupt = makeFrame(0x08, 0x01, {CUST_OVERRIDE, 1});
    corrupt.back() ^= 1;
    assert(receive(corrupt) == checksumError);
}

int main()
{
    assert(exchange(false, {{APP_ACK, SHED}}).responesCode == ResponseCode::OK);
    assert(exchange(false, {{APP_ACK, LOADUP}}).responesCode == ResponseCode::TIMEOUT);
    assert(exchange(false, {{CUST_OVERRIDE, 1}, {APP_ACK, SHED}}).responesCode == ResponseCode::OK);

    const auto rejected = exchange(false, {{APP_ACK, LOADUP}, {APP_NAK, 5}});
    assert(rejected.responesCode == ResponseCode::APPLICATION_NAK);
    assert(rejected.applicationNakReason == 5);
    assert(rejected.nak == LinkLayerNakCode::NONE);

    assert(exchange(true, {{APP_ACK, OPER_STATE_REQ}}).responesCode == ResponseCode::TIMEOUT);
    assert(exchange(true, {{APP_ACK, OPER_STATE_REQ}, {OPER_STATE_RESP, 4}}).responesCode == ResponseCode::OK);
    checkOutboundReplies();
}
