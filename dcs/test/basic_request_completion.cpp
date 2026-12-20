#include <cassert>
#include <cta2045/communicationport/CEA2045SerialPort.h>
#include <algorithm>
#include <cta2045/linklayer/SerialFrameLog.h>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <future>
#include <initializer_list>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

#include <cta2045/device/CEA2045DeviceUCM.h>
#include <cta2045/device/message/StartCycling.h>
#include <cta2045/linklayer/LinkLayerCommImpl.h>
#include <cta2045/processmessage/ProcessMessageUCM.h>
#include <cta2045/util/Checksum.h>
#include <easylogging++.h>

#include "controller/UCMImpl.h"
#include "controller/CapabilityComparison.h"
#include "controller/Rediscovery.h"
#include "controller/ReadRetry.h"
#include "controller/TemperatureReadbacks.h"
#include "controller/TierInput.h"
#include "controller/ActivationInput.h"
#include "controller/PreferenceInput.h"
#include "controller/CtaUtcClock.h"
#include "controller/PowerLevelInput.h"
#include "controller/PendingEventInput.h"
#include "controller/RelativePriceInput.h"
#include "unit/linklayer/LinkLayerMock.h"
#include "unit/linklayer/ProcessMessageMock.h"

INITIALIZE_EASYLOGGINGPP

using Bytes = std::vector<unsigned char>;

static Bytes makeFrame(unsigned char type1, unsigned char type2, const Bytes& payload)
{
    Bytes frame{type1, type2, static_cast<unsigned char>(payload.size() >> 8),
        static_cast<unsigned char>(payload.size())};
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
    RecordingPort(const Bytes& frame, bool shortResponseWrite)
        : incoming(frame), shortResponseWrite(shortResponseWrite) {}
    bool open() override { return true; }
    void close() override {}
    int send(const unsigned char* buffer, int length) override
    {
        if (shortResponseWrite && length == 8)
            --length;
        sent.emplace_back(buffer, buffer + length);
        if (!replyOnSend.empty())
            incoming.swap(replyOnSend);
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
    Bytes replyOnSend;
    std::vector<Bytes> sent;
    bool shortResponseWrite;
};

static std::vector<Bytes> receive(const Bytes& incoming, bool shortResponseWrite = false)
{
    RecordingPort port(incoming, shortResponseWrite);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    ReceiveBuffer buffer(MAX_PAYLOAD_BYTES + sizeof(cea2045MessageHeader) + sizeof(unsigned short));
    device.recvOne(buffer);
    return port.sent;
}

static void checkReboot()
{
    for (bool afterLinkAck : {false, true}) {
        RecordingPort port({}, false);
        LinkLayerCommImpl link(&port);
        UCMImpl ucm;
        ProcessMessageUCM processor(&ucm);
        CEA2045DeviceUCM device(&link, &processor);
        if (afterLinkAck) port.replyOnSend = {6, 0};
        const auto reboot = makeFrame(8, 1, {0x1A, 0});
        port.replyOnSend.insert(port.replyOnSend.end(), reboot.begin(), reboot.end());
        auto active = device.basicShed(0);
        device.processNextRequest();
        assert(active.get().responesCode == ResponseCode::REBOOT_PENDING && ucm.restart);
    }
    for (unsigned char type : {0, 1}) {
        for (bool failed : {false, true}) {
            RecordingPort port(makeFrame(8, 1, {0x1A, type}), failed);
            LinkLayerCommImpl link(&port);
            UCMImpl ucm;
            ProcessMessageUCM processor(&ucm);
            CEA2045DeviceUCM device(&link, &processor);
            ReceiveBuffer buffer(4102);
            device.recvOne(buffer);
            assert(ucm.restart == !failed && ucm.stopService == !failed);
            assert(processor.rebootPending() == !failed);
        }
        RecordingPort port({}, false);
        LinkLayerCommImpl link(&port);
        UCMImpl ucm;
        ProcessMessageUCM processor(&ucm);
        CEA2045DeviceUCM device(&link, &processor);
        for (unsigned bad : {2u, 255u, 256u}) {
            bool rejected = false;
            try { device.basicReboot(bad); }
            catch (const std::invalid_argument&) { rejected = true; }
            assert(rejected);
        }
        auto send = [&](Bytes reply) {
            port.sent.clear();
            port.replyOnSend = {6, 0};
            const auto frame = makeFrame(8, 1, reply);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
            auto result = device.basicReboot(type);
            device.processNextRequest();
            assert(port.sent.front() == makeFrame(8, 1, {0x1A, type}));
            return result.get().responesCode;
        };
        assert(send({APP_NAK, 1}) == ResponseCode::APPLICATION_NAK && !ucm.restart);
        assert(send({APP_ACK, SHED}) == ResponseCode::TIMEOUT && !ucm.restart);
        assert(send({APP_ACK, 0x1A}) == ResponseCode::OK && ucm.restart);
        port.sent.clear();
        auto stale = device.basicShed(0);
        device.processNextRequest();
        assert(stale.get().responesCode == ResponseCode::REBOOT_PENDING && port.sent.empty());
    }
}

static void checkOutboundReplies()
{
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
    const Bytes linkAck{0x06, 0x00};
    const std::vector<Bytes> ackOnly{linkAck};
    const auto checkBasicReply = [&](const Bytes& payload, unsigned char opcode, unsigned char code) {
        const std::vector<Bytes> expected{linkAck, makeFrame(0x08, 0x01, {opcode, code})};
        assert(receive(makeFrame(0x08, 0x01, payload)) == expected);
    };
    for (unsigned char opcode : {SLEEP_STATE, WAKE_STATE}) {
        checkBasicReply({opcode, 0}, APP_ACK, opcode);
        checkBasicReply({opcode, 1}, APP_NAK, 2);
        checkBasicReply({opcode}, APP_NAK, 4);
        checkBasicReply({opcode, 0, 0}, APP_NAK, 4);
    }
    checkBasicReply({0x1A, 0}, APP_ACK, 0x1A);
    checkBasicReply({0x1A, 1}, APP_ACK, 0x1A);
    checkBasicReply({0x1A, 2}, APP_NAK, 2);
    checkBasicReply({0x1A, 255}, APP_NAK, 2);
    checkBasicReply({0x1A}, APP_NAK, 4);
    checkBasicReply({0x1A, 0, 0}, APP_NAK, 4);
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

    receive(makeFrame(0x08, 0x01, {CUST_OVERRIDE, 2}), true);
    std::ifstream file("basic_events.csv");
    std::ostringstream csv;
    csv << file.rdbuf();
    const auto events = csv.str();
    assert(events.find(",application_nak_sent,outbound,basic_dr,nak,,application_layer,4,1,1,"
        "Opcode1 not supported,,,,,rejected_opcode1=255,") != std::string::npos);
    assert(events.find(",application_nak_send_failed,outbound,customer_override,send_error,,"
        "application_layer,4,2,2,Opcode2 invalid,,,,,rejected_opcode1=17,") != std::string::npos);
    assert(events.find(",application_nak,inbound,basic_dr,nak,,application_layer,4,2,2,"
        "Opcode2 invalid,") != std::string::npos);
}

static void negotiatePayload(CEA2045DeviceUCM& device, RecordingPort& port)
{
    const auto frame = makeFrame(0x08, 0x03, {MAXPAYLOAD_RESP, 0x05});
    port.replyOnSend = {0x06, 0x00};
    port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
    auto result = device.queryMaxPayload();
    device.processNextRequest();
    assert(result.get().responesCode == ResponseCode::OK);
    port.sent.clear();
}

static void checkPayloadLimits()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl transport(&port);
    ProcessMessageMock mock;
    CEA2045DeviceUCM peer(&transport, &mock);
    const auto checkRestricted = [&]() {
        port.sent.clear();
        auto info = peer.intermediateGetDeviceInformation();
        peer.processNextRequest();
        assert(info.get().responesCode == ResponseCode::PAYLOAD_NOT_NEGOTIATED);
        auto offset = peer.intermediateGetTemperatureOffset(SHED);
        peer.processNextRequest();
        assert(offset.get().responesCode == ResponseCode::PAYLOAD_TOO_LARGE);
        assert(port.sent.empty());
    };
    checkRestricted();
    for (const auto& reply : std::vector<Bytes>{{0x15, 0x06}, {}, {0x06, 0x00}})
    {
        negotiatePayload(peer, port);
        port.replyOnSend = reply;
        auto result = peer.queryMaxPayload();
        peer.processNextRequest();
        assert(result.get().responesCode == (reply.empty() ? ResponseCode::NO_ACK_RECEIVED :
            reply.front() == 0x15 ? ResponseCode::NAK : ResponseCode::TIMEOUT));
        checkRestricted();
    }

    const std::vector<Bytes> unsupportedType{{0x15, 0x06}};
    const std::vector<Bytes> invalidLength{{0x15, 0x02}};
    assert(receive(makeFrame(0x09, 0x05, Bytes(MAX_PAYLOAD_BYTES))) == unsupportedType);
    assert(receive({0x09, 0x05, 0x10, 0x01}) == invalidLength);

    LinkLayerMock link;
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&link, &processor);
    auto query = [&](unsigned char code) {
        auto reply = makeFrame(0x08, 0x03, {MAXPAYLOAD_RESP, code});
        link.bufferResponse(reply.data(), reply.size(), false);
        auto result = device.queryMaxPayload();
        device.processNextRequest();
        return result.get().responesCode;
    };
    assert(query(static_cast<unsigned char>(MaxPayloadLengthCode::LENGTH2)) == ResponseCode::OK);
    assert(query(0x05) == ResponseCode::OK);
    assert(query(0xff) == ResponseCode::INVALID_RESPONSE);
    auto oversized = device.intermediateGetTemperatureOffset(SHED);
    device.processNextRequest();
    assert(oversized.get().responesCode == ResponseCode::PAYLOAD_TOO_LARGE);

    auto ack = makeFrame(0x08, 0x01, {APP_ACK, SHED});
    link.bufferResponse(ack.data(), ack.size(), false);
    auto fits = device.basicShed(0);
    device.processNextRequest();
    assert(fits.get().responesCode == ResponseCode::OK);
}

class PayloadReceiver : public UCMImpl
{
public:
    void processCommodityResponse(cea2045CommodityResponse* message) override
    {
        ++commodityReplies;
        records = message->getCommodityDataCount();
        assert(message->getCommodityData(-1) == nullptr);
        assert(message->getCommodityData(records) == nullptr);
    }

    void processDeviceInfoResponse(cea2045DeviceInfoResponse*) override { ++infoReplies; }

    void processGetPresentTemperatureResponse(cea2045GetPresentTemperatureResponse*) override
    {
        ++temperatures;
    }

    int temperatures = 0;
    int commodityReplies = 0;
    int infoReplies = 0;
    int records = 0;
};

static void checkCommunicationHealth()
{
    using Signal = CommunicationHealth::Signal;
    using namespace std::chrono;
    setenv("CTA_EVENT_LOG_PATH", "health_clock.csv", 1);
    const auto readLog = [](const char* path) {
        std::ifstream file(path);
        return std::string(std::istreambuf_iterator<char>(file), {});
    };
    const CommunicationHealth::Time start{};
    CommunicationHealth monitor(start);
    monitor.observe(Signal::ApplicationSuccess, start);
    monitor.observe(Signal::NoAck, start + seconds(1));
    monitor.observe(Signal::NoAck, start + seconds(2));
    monitor.observe(Signal::Tick, start + minutes(15));
    assert(readLog("health_clock.csv").find("communication_lost") == std::string::npos);
    monitor.observe(Signal::Tick, start + minutes(15) + milliseconds(1));
    monitor.observe(Signal::Tick, start + minutes(16));
    monitor.observe(Signal::LinkNak, start + minutes(17));
    monitor.observe(Signal::LinkAck, start + minutes(18));
    assert(monitor.recoveryGeneration() == 1);
    auto events = readLog("health_clock.csv");
    for (const char* event : {"communication_established", "communication_degraded",
                              "communication_lost", "communication_restored"})
        assert(events.find(event) != std::string::npos && events.find(event) == events.rfind(event));
    assert(events.find("silence_ms=900001") != std::string::npos);
    assert(events.find("link_failures=2") != std::string::npos);
    assert(events.find("trouble_ms=1019000") != std::string::npos);
    assert(events.find("last_application_ms_ago=1020000") != std::string::npos);

    monitor.observe(Signal::ResponseTimeout, start + minutes(19));
    monitor.observe(Signal::ResponseTimeout, start + minutes(20));
    monitor.finish(start + minutes(21));
    events = readLog("health_clock.csv");
    assert(events.find("communication_summary,internal,communication_health,response_unresolved") != std::string::npos);
    assert(events.find("response_gap_ms=120000") != std::string::npos);
    assert(events.find("response_restored") == std::string::npos);

    setenv("CTA_EVENT_LOG_PATH", "health_wire.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl transport(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&transport, &processor);
    const auto query = [&](const Bytes& bytes) {
        port.replyOnSend = bytes;
        auto result = device.basicQueryOperationalState();
        device.processNextRequest();
        return result.get().responesCode;
    };
    assert(query({}) == ResponseCode::NO_ACK_RECEIVED);
    auto frame = makeFrame(8, 1, {OPER_STATE_RESP, 1});
    auto corrupt = frame;
    corrupt.back() ^= 1;
    port.incoming = corrupt;
    ReceiveBuffer buffer(512);
    device.recvOne(buffer);
    assert(readLog("health_wire.csv").find("communication_restored") == std::string::npos);
    assert(query({0x15, 7}) == ResponseCode::NAK);
    assert(query({6, 0}) == ResponseCode::TIMEOUT);
    assert(query({6, 0}) == ResponseCode::TIMEOUT);
    assert(readLog("health_wire.csv").find("response_restored") == std::string::npos);
    frame.insert(frame.begin(), {6, 0});
    assert(query(frame) == ResponseCode::OK);
    events = readLog("health_wire.csv");
    assert(events.find("communication_restored,internal,communication_health,link_nak") != std::string::npos);
    assert(events.find("response_missing") != std::string::npos);
    assert(events.find("response_restored,internal,communication_health,application_success") != std::string::npos);
    assert(events.find("reply_timeouts=2") != std::string::npos);
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkSilenceReset()
{
    using namespace std::chrono;
    setenv("CTA_EVENT_LOG_PATH", "silence_events.csv", 1);
    setenv("CTA_COMMODITY_LOG_PATH", "silence_samples.csv", 1);
    setenv("CTA_DEVICE_INFO_LOG_PATH", "silence_info.csv", 1);
    struct TimedUcm : UCMImpl {
        TimedUcm() : UCMImpl([this] { return ++checks == 1; }) {}
        CommunicationHealth::Time now = CommunicationHealth::Clock::now();
        CommunicationHealth::Time communicationTime() const override { return now; }
        unsigned checks = 0;
    } ucm;
    RecordingPort port({}, false);
    LinkLayerCommImpl transport(&port);
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&transport, &processor);
    negotiatePayload(device, port);
    const auto exchange = [&](std::future<ResponseCodes> request, const Bytes& payload) {
        auto reply = makeFrame(8, 2, payload);
        port.replyOnSend = {6, 0};
        port.replyOnSend.insert(port.replyOnSend.end(), reply.begin(), reply.end());
        device.processNextRequest();
        assert(request.get().responesCode == ResponseCode::OK);
    };
    Bytes info{1, 129, 0};
    info.resize(16, 0);
    info[14] = 0x48;
    exchange(device.intermediateGetDeviceInformation(), info);
    assert(ucm.offsetSupport() == 1);
    Bytes reading{6, 128, 0, 7};
    reading.resize(16, 0);
    exchange(device.intermediateGetCommodity(), reading);
    port.sent.clear();
    ucm.grid.signal(true);
    ReceiveBuffer buffer(512);
    ucm.now += minutes(15);
    device.recvOne(buffer);
    assert(ucm.checks == 0 && ucm.offsetSupport() == 1);
    ucm.now += milliseconds(1);
    device.recvOne(buffer);
    assert(ucm.checks == 1 && ucm.resetGeneration() == 1 && ucm.offsetSupport() == -1);
    auto advanced = device.intermediateGetAdvancedLoadUp();
    device.processNextRequest();
    assert(advanced.get().responesCode == ResponseCode::CAPABILITY_UNKNOWN && port.sent.empty());
    assert(ucm.grid.paused() && !ucm.restart && !ucm.stopService);
    ucm.now += minutes(30);
    auto blocked = device.intermediateGetCommodity();
    device.processNextRequest();
    assert(blocked.get().responesCode == ResponseCode::PAYLOAD_NOT_NEGOTIATED);
    assert(port.sent.empty() && ucm.checks == 1);
    std::ifstream samples("silence_samples.csv");
    const std::string csv(std::istreambuf_iterator<char>(samples), {});
    assert(csv.size() >= 2 && csv.substr(csv.size() - 2) == ",\n");
    negotiatePayload(device, port);
    assert(ucm.recoveryGeneration() == 1);
    exchange(device.intermediateGetCommodity(), reading);
    ucm.now += minutes(16);
    device.recvOne(buffer);
    assert(ucm.checks == 2 && ucm.resetGeneration() == 2);
    std::ifstream events("silence_events.csv");
    const std::string log(std::istreambuf_iterator<char>(events), {});
    assert(log.find("defaults_restored") != std::string::npos);
    assert(log.find("baud_restore_failed") != std::string::npos);
    unsetenv("CTA_COMMODITY_LOG_PATH");
    unsetenv("CTA_DEVICE_INFO_LOG_PATH");
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkReceiverShutdown()
{
    using namespace std::chrono;
    struct WaitingPort : RecordingPort {
        WaitingPort() : RecordingPort({}, false) {}
        CEA2045DeviceUCM* device = nullptr;
        std::promise<void> reading;
        int recv(unsigned char*, int, int) override {
            // Keep the worker inside its first read until shutdown is visible.
            const auto deadline = steady_clock::now() + seconds(5);
            reading.set_value();
            while (!device->shuttingDown()) {
                assert(steady_clock::now() < deadline);
                std::this_thread::yield();
            }
            return 0;
        }
    } port;
    LinkLayerCommImpl transport(&port);
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&transport, &processor);
    port.device = &device;
    for (int cycle = 0; cycle < 10; ++cycle) {
        port.reading = std::promise<void>();
        auto reading = port.reading.get_future();
        assert(device.start());
        assert(reading.wait_for(seconds(5)) == std::future_status::ready);
        assert(!device.shuttingDown());
        device.shutDown();
        assert(device.shuttingDown());
        device.shutDown();
    }
}

static void checkSerialRecovery()
{
    using namespace std::chrono;
    setenv("CTA_EVENT_LOG_PATH", "port_events.csv", 1);
    struct TestPort : CEA2045SerialPort {
        TestPort() : CEA2045SerialPort("test_adapter") {}
        int master = -1, dropOnRead = 0;
        int recv(unsigned char *data, int length, int waitMS) override {
            if (dropOnRead && --dropOnRead == 0) ::close(master);
            return CEA2045SerialPort::recv(data, length, waitMS);
        }
        steady_clock::time_point time{};
        std::string identity = "original";
        std::string adapterIdentity(dev_t) const override { return identity; }
        steady_clock::time_point now() const override { return time; }
    } port;
    const auto attach = [] {
        const int master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        assert(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0);
        assert(symlink(ptsname(master), "test_adapter") == 0);
        return master;
    };
    const int first = attach();
    assert(port.open() && port.recoveryAvailable());
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    LinkLayerCommImpl transport(&port);
    CEA2045DeviceUCM device(&transport, &processor);
    ReceiveBuffer buffer(512);
    unsigned char bytes[64] = {8, 2, 0};
    assert(write(first, bytes, 3) == 3);
    device.recvOne(buffer);
    assert(buffer.getNumBytes() == 3);
    close(first);
    device.recvOne(buffer);
    auto queued = device.basicShed(5);
    device.recvOne(buffer);
    assert(buffer.getNumBytes() == 0 && ucm.resetGeneration() == 1);
    assert(queued.get().responesCode == ResponseCode::SEND_ERROR);
    assert(device.basicShed(10).get().responesCode == ResponseCode::SEND_ERROR);
    assert(unlink("test_adapter") == 0);
    port.time += seconds(4);
    assert(port.servicePort() == PortState::Waiting);
    port.time += seconds(1);
    device.recvOne(buffer);
    const int second = attach();
    port.identity = "other";
    port.time += seconds(5);
    device.recvOne(buffer);
    assert(ucm.recoveryGeneration() == 0 && port.send(bytes, 1) == -1);
    port.identity = "original";
    assert(port.servicePort() == PortState::Waiting);
    port.time += seconds(5);
    device.recvOne(buffer);
    assert(ucm.recoveryGeneration() == 1);
    assert(read(second, bytes, sizeof(bytes)) < 0 && errno == EAGAIN);
    assert(ucm.offsetSupport() == -1);
    auto advanced = device.intermediateGetAdvancedLoadUp();
    device.processNextRequest();
    assert(advanced.get().responesCode == ResponseCode::CAPABILITY_UNKNOWN);
    auto blocked = device.intermediateGetCommodity();
    device.processNextRequest();
    assert(blocked.get().responesCode == ResponseCode::PAYLOAD_NOT_NEGOTIATED);
    auto probe = device.querySuportDataLinkMessages();
    assert(write(second, "\x06\x00", 2) == 2);
    device.processNextRequest();
    assert(probe.get().responesCode == ResponseCode::OK);
    assert(ucm.recoveryGeneration() == 1);
    const auto expected = makeFrame(8, 3, {});
    assert(read(second, bytes, sizeof(bytes)) == static_cast<int>(expected.size()));
    assert(std::equal(expected.begin(), expected.end(), bytes));
    port.close();
    port.identity.clear();
    assert(port.open() && !port.recoveryAvailable());
    close(second);
    assert(port.recv(bytes, sizeof(bytes), 10) == 0);
    assert(port.servicePort() == PortState::Unverified);
    port.time += minutes(20);
    assert(port.servicePort() == PortState::Waiting);
    assert(unlink("test_adapter") == 0);
    for (int drop : {1, 2}) {
        TestPort active;
        active.master = attach();
        active.dropOnRead = drop;
        assert(active.open());
        LinkLayerCommImpl link(&active);
        CEA2045DeviceUCM client(&link, &processor);
        if (drop == 2) assert(write(active.master, "\x06\x00", 2) == 2);
        auto shed = client.basicShed(5);
        client.processNextRequest();
        auto result = shed.get();
        assert(result.responesCode == ResponseCode::SERIAL_DISCONNECTED);
        assert(!retryReadLink(result, 1));
        assert(active.servicePort() == PortState::Disconnected);
        assert(active.servicePort() == PortState::Waiting);
        assert(unlink("test_adapter") == 0);
    }
    std::ifstream events("port_events.csv");
    const std::string log(std::istreambuf_iterator<char>(events), {});
    for (auto result : {"disconnected", "retry_failed", "identity_mismatch", "reopened"})
        assert(log.find(std::string("serial_recovery,internal,serial_port,") + result) != std::string::npos);
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkDefaultBaud()
{
    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    assert(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0);
    const char* slave = ptsname(master);
    assert(slave);
    CEA2045SerialPort port(slave);
    assert(port.open());
    const int peer = open(slave, O_RDWR | O_NOCTTY);
    termios settings{};
    assert(peer >= 0 && tcgetattr(peer, &settings) == 0);
    assert(cfsetospeed(&settings, B9600) == 0 && cfsetispeed(&settings, B9600) == 0);
    assert(tcsetattr(peer, TCSANOW, &settings) == 0);
    assert(tcgetattr(peer, &settings) == 0 && cfgetospeed(&settings) == B9600);
    assert(port.restoreDefaultBaud() && port.restoreDefaultBaud());
    assert(tcgetattr(peer, &settings) == 0 && cfgetospeed(&settings) == B19200 &&
        cfgetispeed(&settings) == B19200);
    port.close();
    close(peer);
    close(master);
}

static void checkRediscovery()
{
    using namespace std::chrono;
    setenv("CTA_EVENT_LOG_PATH", "rediscovery_events.csv", 1);
    setenv("CTA_DEVICE_INFO_LOG_PATH", "rediscovery_info.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl transport(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&transport, &processor);
    const steady_clock::time_point start{};
    Rediscovery recovery(0, true, start);
    const auto pump = [&](const Bytes& request, const Bytes& incoming) {
        port.sent.clear();
        port.replyOnSend = incoming;
        device.processNextRequest();
        assert(!port.sent.empty() && port.sent.front() == request);
    };
    const auto probe = makeFrame(8, 3, {});
    assert(!recovery.poll(device, 0, start + seconds(59)));
    device.processNextRequest();
    assert(port.sent.empty());
    assert(!recovery.poll(device, 0, start + seconds(60)));
    assert(!recovery.poll(device, 0, start + seconds(61))); // Still pending.
    pump(probe, {});
    assert(!recovery.poll(device, 0, start + seconds(62)));
    assert(!recovery.poll(device, 0, start + seconds(121)));
    port.sent.clear();
    device.processNextRequest();
    assert(port.sent.empty());
    const Bytes ack{6, 0};
    assert(!recovery.poll(device, 0, start + seconds(122)));
    pump(probe, ack);
    assert(!recovery.poll(device, 0, start + seconds(123)));
    Bytes payload = ack;
    auto limit = makeFrame(8, 3, {MAXPAYLOAD_RESP, 5});
    payload.insert(payload.end(), limit.begin(), limit.end());
    pump(makeFrame(8, 3, {24, 0}), payload);
    assert(!recovery.poll(device, 0, start + seconds(124)));
    pump(makeFrame(8, 2, {}), ack);
    assert(!recovery.poll(device, 0, start + seconds(125)));
    Bytes information = ack;
    auto late = makeFrame(8, 2, {6, 128, 1});
    information.insert(information.end(), late.begin(), late.end());
    Bytes values{1, 129, 0};
    values.resize(16, 0);
    values[13] = 1;
    values[14] = 0x4A;
    auto info = makeFrame(8, 2, values);
    information.insert(information.end(), info.begin(), info.end());
    pump(makeFrame(8, 2, {1, 1}), information);
    assert(recovery.poll(device, 0, start + seconds(126)));
    assert(ucm.offsetSupport() == 1);
    assert(!recovery.poll(device, 0, start + minutes(10)));
    port.sent.clear();
    device.processNextRequest();
    assert(port.sent.empty());
    assert(!recovery.poll(device, 1, start + minutes(11)));
    pump(probe, {0x15, 6});
    assert(ucm.offsetSupport() == -1);
    auto blocked = device.intermediateGetAdvancedLoadUp();
    port.sent.clear();
    device.processNextRequest();
    assert(blocked.get().responesCode == ResponseCode::CAPABILITY_UNKNOWN && port.sent.empty());
    assert(!recovery.poll(device, 1, start + minutes(11) + seconds(1)));
    assert(!recovery.poll(device, 1, start + minutes(20)));
    port.sent.clear();
    device.processNextRequest();
    assert(port.sent.empty());
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
    unsetenv("CTA_DEVICE_INFO_LOG_PATH");
}

static void checkCapabilityRefresh()
{
    using Signal = CommunicationSignal;
    setenv("CTA_DEVICE_INFO_LOG_PATH", "refresh_info.csv", 1);
    struct RecoveringPort : RecordingPort {
        RecoveringPort() : RecordingPort({}, false) {}
        PortState state = PortState::Ready;
        PortState servicePort() override { return state; }
    } port;
    LinkLayerCommImpl transport(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&transport, &processor);
    negotiatePayload(device, port);
    const auto refresh = [&](unsigned char bits) {
        Bytes info(16, 0);
        info[0] = 1;
        info[1] = 0x81;
        info[13] = 1;
        info[14] = bits;
        const auto frame = makeFrame(8, 2, info);
        port.replyOnSend = {6, 0};
        port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        auto request = device.intermediateGetDeviceInformation();
        device.processNextRequest();
        const auto result = request.get();
        assert(result.responesCode == ResponseCode::OK && result.hasCapabilityBitmap);
        assert(result.capabilityBitmap == (0x100u | bits));
        assert(ucm.offsetSupport() == ((bits & 8) != 0));
    };
    const auto unknown = [&]() {
        assert(ucm.offsetSupport() == -1);
        port.sent.clear();
        auto advanced = device.intermediateSetAdvancedLoadUp(10, 1, 0);
        auto tier = device.intermediateGetTier();
        auto efficiency = device.intermediateGetSgdEfficiencyLevel();
        for (auto* result : {&advanced, &tier, &efficiency}) {
            device.processNextRequest();
            assert(result->get().responesCode == ResponseCode::CAPABILITY_UNKNOWN);
        }
        assert(port.sent.empty());
    };
    refresh(0x4A);
    ucm.observeCommunication(Signal::NoAck);
    ucm.observeCommunication(Signal::LinkAck);
    assert(ucm.offsetSupport() == 1);
    ucm.observeCommunication(Signal::NoAck);
    ucm.observeCommunication(Signal::NoAck);
    ucm.observeCommunication(Signal::LinkAck);
    unknown(); // Before the scheduler can start its first recovery probe.
    refresh(0);
    auto clear = device.intermediateGetAdvancedLoadUp();
    device.processNextRequest();
    assert(clear.get().responesCode == ResponseCode::CAPABILITY_UNSUPPORTED);
    port.replyOnSend = {6, 0};
    auto missing = device.intermediateGetDeviceInformation();
    device.processNextRequest();
    const auto timeout = missing.get();
    assert(timeout.responesCode == ResponseCode::TIMEOUT && !timeout.hasCapabilityBitmap);
    unknown();
    refresh(0x4A);
    auto probe = device.querySuportDataLinkMessages();
    device.processNextRequest();
    assert(probe.get().responesCode == ResponseCode::NO_ACK_RECEIVED);
    unknown();
    refresh(0x4A);
    negotiatePayload(device, port);
    unknown();
    refresh(0x4A);
    ReceiveBuffer buffer(512);
    port.state = PortState::Disconnected;
    device.recvOne(buffer);
    assert(ucm.offsetSupport() == -1);
    port.state = PortState::Reopened;
    device.recvOne(buffer);
    unknown();
    port.state = PortState::Ready;
    negotiatePayload(device, port);
    refresh(0);
    assert(ucm.offsetSupport() == 0);
    unsetenv("CTA_DEVICE_INFO_LOG_PATH");
}

static void checkCommodityDiscovery()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl transport(&port);
    UCMImpl receiver;
    ProcessMessageUCM processor(&receiver);
    CEA2045DeviceUCM device(&transport, &processor);
    const auto discover = [&](std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(8, 2, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        auto result = device.intermediateGetCommoditySubscription();
        device.processNextRequest();
        assert(port.sent.at(0) == makeFrame(8, 2, {6, 1}));
        return result.get();
    };
    auto blocked = device.intermediateGetCommoditySubscription();
    device.processNextRequest();
    assert(blocked.get().responesCode == ResponseCode::PAYLOAD_NOT_NEGOTIATED);
    assert(port.sent.empty());
    negotiatePayload(device, port);
    auto reply = discover({{6, 129, 0, 7, 0, 60}});
    assert(reply.responesCode == ResponseCode::OK && reply.commodityUpdates.size() == 1);
    assert(reply.commodityUpdates[0].seconds == 60);
    Bytes late{6, 128, 0, 7};
    late.resize(16, 0);
    reply = discover({late, {6, 129, 0}, {6, 129, 0, 128, 0, 0, 7, 1, 44, 11, 255, 255}});
    assert(reply.hasIntermediateResponseCode && !reply.intermediateResponseCode);
    const auto& updates = reply.commodityUpdates;
    assert(updates.size() == 3 && updates[0].measured() && updates[0].code() == 0);
    assert(!updates[1].measured() && updates[1].seconds == 300);
    assert(UCMImpl::describeCommodityUpdate(updates[0]).find("<1 s") != std::string::npos);
    assert(UCMImpl::describeCommodityUpdate(updates[1]).find("300 s") != std::string::npos);
    assert(UCMImpl::describeCommodityUpdate(updates[2]).find("unknown") != std::string::npos);
    for (const Bytes& payload : std::vector<Bytes>{{6,129}, {6,129,0}, {6,129,0,7,1}, {6,129,0,7,0,60,8}})
    {
        auto invalid = discover({payload});
        assert(invalid.responesCode == ResponseCode::INVALID_RESPONSE && invalid.commodityUpdates.empty());
    }
    auto error = discover({{6,129,2}});
    assert(error.responesCode == ResponseCode::OK && error.intermediateResponseCode == 2);
    assert(error.commodityUpdates.empty());
}

static void checkCommodityReads()
{
    setenv("CTA_COMMODITY_LOG_PATH", "commodity_reads.csv", 1);
    setenv("CTA_EVENT_LOG_PATH", "commodity_events.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl transport(&port);
    UCMImpl receiver;
    ProcessMessageUCM processor(&receiver);
    CEA2045DeviceUCM device(&transport, &processor);
    negotiatePayload(device, port);
    const auto exchange = [&](int code, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            auto frame = makeFrame(8, 2, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        auto future = code < 0 ? device.intermediateGetCommodity() : device.intermediateGetCommodity(code);
        device.processNextRequest();
        Bytes request{6, 0};
        if (code >= 0) request.push_back(static_cast<unsigned char>(code));
        assert(port.sent.at(0) == makeFrame(8, 2, request));
        return future.get();
    };
    const auto csv = [] {
        std::ifstream input("commodity_reads.csv");
        return std::string(std::istreambuf_iterator<char>(input), {});
    };
    try { device.intermediateGetCommodity(12); assert(false); }
    catch (const std::invalid_argument&) {}
    Bytes measured{6, 128, 0, 135};
    measured.resize(16, 0);
    measured.back() = 42;
    Bytes other = measured;
    other[3] = 6;
    assert(exchange(7, {{6, 129, 0, 7, 0, 60}, {6, 128, 0}, other, measured}).responesCode == ResponseCode::OK);
    Bytes bad{6, 128, 2, 8};
    bad.resize(16, 255);
    assert(exchange(8, {bad}).intermediateResponseCode == 2);
    Bytes multiple = measured;
    multiple.insert(multiple.end(), other.begin() + 3, other.end());
    assert(exchange(7, {multiple}).responesCode == ResponseCode::INVALID_RESPONSE);
    assert(csv().empty());
    Bytes all{6, 128, 0, 128, 0, 0, 0, 0, 0, 0, 255, 255, 255, 255, 255, 255};
    for (int code : {1, 2, 3, 4, 5, 8, 6, 7, 10, 11})
    {
        all.push_back(code);
        all.insert(all.end(), 12, 255);
        if (code == 6) all.back() = 254;
    }
    assert(exchange(-1, {{1, 129, 1}, all}).responesCode == ResponseCode::OK);
    const auto first = csv();
    assert(first.find(",0,,0,6,281474976710654,7,,10,,11,") != std::string::npos);
    assert(first.find("281474976710655") == std::string::npos);
    assert(exchange(7, {measured}).responesCode == ResponseCode::OK);
    assert(csv() == first);
    std::ifstream log("commodity_events.csv");
    const std::string events(std::istreambuf_iterator<char>(log), {});
    assert(events.find("measured amount=42") != std::string::npos);
    assert(events.find("get_individual_commodity,error,8,") != std::string::npos);
    Bytes electricity{6, 128, 0, 0, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0, 0, 0};
    assert(exchange(-1, {electricity}).responesCode == ResponseCode::OK);
    assert(csv().find(",0,0,,", first.size()) != std::string::npos);
    const auto pending = csv();
    const auto stateReply = [&](unsigned char state) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        const auto frame = makeFrame(8, 1, {OPER_STATE_RESP, state});
        port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
    };
    // A previous query's late reply arrives during the temperature poll.
    stateReply(1);
    auto temperature = device.intermediateGetPresentTemperature();
    device.processNextRequest();
    assert(temperature.get().responesCode == ResponseCode::TIMEOUT);
    assert(port.sent.size() == 2 && port.sent.back() == Bytes({6, 0}));
    std::ifstream stateLog("commodity_events.csv");
    const std::string stateEvents(std::istreambuf_iterator<char>(stateLog), {});
    assert(stateEvents.find("operational_state,inbound,query_operational_state,received") != std::string::npos);
    assert(csv() == pending);
    stateReply(4);
    auto query = device.basicQueryOperationalState();
    device.processNextRequest();
    assert(query.get().responesCode == ResponseCode::OK);
    assert(csv() == pending + ",4\n");
    unsetenv("CTA_COMMODITY_LOG_PATH");
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkIntermediateCorrelation()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    PayloadReceiver receiver;
    ProcessMessageUCM processor(&receiver);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto run = [&](std::future<ResponseCodes> result, std::initializer_list<Bytes> frames) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& frame : frames)
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        device.processNextRequest();
        assert(port.sent.size() == 1 + frames.size());
        return result.get();
    };
    const auto temperature = makeFrame(8, 2, {3, 0x84, 0, 0, 1, 0, 0, 20});
    const auto price = makeFrame(8, 2, {3, 0x80, 5});
    Bytes info(15, 0);
    info[0] = 1;
    info[1] = 0x81;
    info[13] = 1;
    auto result = run(device.intermediateGetPresentTemperature(),
        {price, makeFrame(9, 5, {0, 0}), makeFrame(8, 2, info), temperature, temperature});
    assert(result.responesCode == ResponseCode::OK && result.hasIntermediateResponseCode);
    assert(result.intermediateResponseCode == 0 && receiver.temperatures == 1 && receiver.infoReplies == 0);
    auto blocked = device.intermediateGetSgdEfficiencyLevel();
    device.processNextRequest();
    assert(blocked.get().responesCode == ResponseCode::CAPABILITY_UNKNOWN);
    result = run(device.intermediateSetEnergyPrice(1, 840, 2, 0, 1), {temperature,
        makeFrame(8, 2, {3, 0x80, 0, 0, 0, 0, 0, 0, 0, 0}), price});
    assert(result.hasIntermediateResponseCode && result.intermediateResponseCode == 5);
    result = run(device.intermediateGetPresentTemperature(), {price});
    assert(result.responesCode == ResponseCode::TIMEOUT && !result.hasIntermediateResponseCode);
    result = run(device.intermediateGetPresentTemperature(), {makeFrame(8, 2, {3, 0x84, 0})});
    assert(result.responesCode == ResponseCode::INVALID_RESPONSE && receiver.temperatures == 1);
}

static void checkIntermediatePayloads()
{
    LinkLayerMock link;
    PayloadReceiver receiver;
    ProcessMessageUCM processor(&receiver);
    CEA2045DeviceUCM device(&link, &processor);
    auto limit = makeFrame(0x08, 0x03, {MAXPAYLOAD_RESP, 0x05});
    link.bufferResponse(limit.data(), limit.size(), false);
    auto negotiation = device.queryMaxPayload();
    device.processNextRequest();
    assert(negotiation.get().responesCode == ResponseCode::OK);
    const auto exchangeReply = [&](const Bytes& payload, bool commodity = true) {
        auto frame = makeFrame(0x08, 0x02, payload);
        link.bufferResponse(frame.data(), frame.size(), false);
        auto result = commodity ? device.intermediateGetCommodity() : device.intermediateGetDeviceInformation();
        device.processNextRequest();
        return result.get();
    };

    assert(exchangeReply({0x06, 0x80}).responesCode == ResponseCode::INVALID_RESPONSE);
    Bytes partialRecord(13, 0);
    partialRecord[0] = 0x06;
    partialRecord[1] = 0x80;
    assert(exchangeReply(partialRecord).responesCode == ResponseCode::INVALID_RESPONSE);
    assert(receiver.commodityReplies == 0);
    assert(link.sendLinkLayerAckCount == 3); // Negotiation and both malformed replies.
    assert(link.sendLinkLayerNakCount == 0);

    auto error = exchangeReply({0x06, 0x80, 1});
    assert(error.responesCode == ResponseCode::OK && error.hasIntermediateResponseCode);
    assert(error.intermediateResponseCode == 1);
    assert(receiver.commodityReplies == 1 && receiver.records == 0);

    Bytes oneRecord{0x06, 0x80, 0};
    oneRecord.resize(3 + sizeof(cea2045CommodityData), 0);
    assert(exchangeReply(oneRecord).responesCode == ResponseCode::OK);
    assert(receiver.commodityReplies == 2 && receiver.records == 1);
    oneRecord.push_back(0);
    assert(exchangeReply(oneRecord).responesCode == ResponseCode::INVALID_RESPONSE);
    assert(receiver.commodityReplies == 2);

    assert(exchangeReply({0x01, 0x81}, false).responesCode == ResponseCode::INVALID_RESPONSE);
    assert(receiver.infoReplies == 0);
    assert(exchangeReply({0x01, 0x81, 1}, false).responesCode == ResponseCode::OK);
    assert(receiver.infoReplies == 1);
}

static void checkChecksumAlignment()
{
    alignas(unsigned short) unsigned char oddFrame[] = {
        0x08, 0x02, 0x00, 0x03, 0x03, 0x02, 0x01, 0x39, 0x09
    };
    const auto checksum = Checksum::calculate(oddFrame, sizeof(oddFrame) - 2);
    assert(std::memcmp(&checksum, oddFrame + sizeof(oddFrame) - 2, 2) == 0);
    assert(Checksum::validate(oddFrame, sizeof(oddFrame)));
    oddFrame[sizeof(oddFrame) - 1] ^= 1;
    assert(!Checksum::validate(oddFrame, sizeof(oddFrame)));

    alignas(unsigned short) const unsigned char shiftedFrame[] = {
        0x00, 0x08, 0x01, 0x00, 0x02, 0x03, 0x0e, 0xe9, 0x4f
    };
    assert(Checksum::validate(shiftedFrame + 1, sizeof(shiftedFrame) - 1));
    assert(!Checksum::validate(shiftedFrame, 0));
    assert(!Checksum::validate(shiftedFrame, 1));
    assert(!Checksum::validate(nullptr, 2));
}

static void checkFrameDuration()
{
    using namespace std::chrono;
    struct TimedBuffer : ReceiveBuffer {
        TimedBuffer() : ReceiveBuffer(512) {}
        steady_clock::time_point observed = steady_clock::now();
        steady_clock::time_point readTime() const override { return observed; }
    };
    const Bytes valid = makeFrame(8, 1, {APP_ACK, SHED});
    const Bytes ack{6, 0}, timeout{21, 5};
    for (int duration : {499, 500, 501, 550}) {
        TimedBuffer buffer;
        RecordingPort port(Bytes(valid.begin(), valid.begin() + 3), false);
        LinkLayerCommImpl link(&port);
        UCMImpl ucm;
        ProcessMessageUCM processor(&ucm);
        CEA2045DeviceUCM device(&link, &processor);
        device.recvOne(buffer);
        buffer.observed += milliseconds(300);
        port.incoming = {valid[3]};
        device.recvOne(buffer);
        assert(port.sent.empty());
        buffer.observed += milliseconds(duration - 300);
        port.incoming.assign(valid.begin() + 4, valid.end());
        port.incoming.insert(port.incoming.end(), valid.begin(), valid.end());
        device.recvOne(buffer);
        assert(buffer.getNumBytes() == 0);
        assert((port.sent == std::vector<Bytes>{duration <= 500 ? ack : timeout, ack}));
    }

    TimedBuffer buffer;
    RecordingPort port({6}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    device.recvOne(buffer);
    buffer.observed += milliseconds(550);
    port.incoming = {0};
    device.recvOne(buffer);
    assert(port.sent.empty() && !buffer.getNumBytes());

    // Checksum error has priority over a simultaneous message timeout.
    port.incoming.assign(valid.begin(), valid.begin() + 4);
    device.recvOne(buffer);
    buffer.observed += milliseconds(501);
    port.incoming.assign(valid.begin() + 4, valid.end());
    port.incoming.back() ^= 1;
    device.recvOne(buffer);
    assert((port.sent == std::vector<Bytes>{{21, 3}}));
}

static void checkSerialFrameRecovery()
{
    const Bytes linkAck{0x06, 0x00};
    const Bytes valid = makeFrame(0x08, 0x01, {APP_ACK, SHED});
    const Bytes overrideNotice = makeFrame(0x08, 0x01, {CUST_OVERRIDE, 1});
    auto corrupt = valid;
    corrupt.back() ^= 1;

    Bytes batch = linkAck;
    batch.insert(batch.end(), corrupt.begin(), corrupt.end());
    batch.insert(batch.end(), valid.begin(), valid.end());
    const std::vector<Bytes> expectedBatch{{0x15, 0x03}, linkAck};
    assert(receive(batch) == expectedBatch);

    RecordingPort port(Bytes{}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    ReceiveBuffer buffer(MAX_PAYLOAD_BYTES + sizeof(cea2045MessageHeader) + sizeof(unsigned short));

    // The Link ACK, matching application reply and part of an unsolicited
    // frame all arrive in the same serial read.
    port.replyOnSend = linkAck;
    port.replyOnSend.insert(port.replyOnSend.end(), valid.begin(), valid.end());
    port.replyOnSend.insert(port.replyOnSend.end(), overrideNotice.begin(), overrideNotice.begin() + 3);
    auto result = device.basicShed(0);
    device.recvOne(buffer);
    assert(result.get().responesCode == ResponseCode::OK);
    assert(buffer.getNumBytes() == 3);
    assert(port.sent.size() == 2 && port.sent.back() == linkAck);

    port.incoming.assign(overrideNotice.begin() + 3, overrideNotice.end());
    device.recvOne(buffer);
    assert(buffer.getNumBytes() == 0);
    assert(port.sent.size() == 4 && port.sent[2] == linkAck);
    assert(port.sent[3] == makeFrame(0x08, 0x01, {APP_ACK, CUST_OVERRIDE}));

    port.sent.clear();
    port.incoming = {0x08, 0x01, 0x10, 0x01};
    device.recvOne(buffer);
    port.incoming = valid; // Still in the rejected burst, before a quiet read.
    device.recvOne(buffer);
    const std::vector<Bytes> invalidLengthOnly{{0x15, 0x02}};
    assert(port.sent == invalidLengthOnly);
    device.recvOne(buffer); // No bytes available. Resume frame parsing.
    port.incoming = valid;
    device.recvOne(buffer);
    assert(port.sent.size() == 2 && port.sent.back() == linkAck);

    port.sent.clear();
    CEA2045Device immediateTimeoutDevice(&link, &processor, 0);
    port.incoming.assign(valid.begin(), valid.begin() + 3);
    immediateTimeoutDevice.recvOne(buffer);
    const std::vector<Bytes> timeoutOnly{{0x15, 0x05}};
    assert(port.sent == timeoutOnly);
    port.incoming = valid;
    immediateTimeoutDevice.recvOne(buffer);
    assert(port.sent.size() == 2 && port.sent.back() == linkAck);
}

static void checkPendingEvents()
{
    PendingEventInput notice;
    assert(parsePendingEvent('n', "unknown", notice) && notice.code == 0);
    assert(parsePendingEvent('n', "0", notice) && notice.code == 0);
    assert(parsePendingEvent('n', "1", notice) && notice.code == 1);
    assert(parsePendingEvent('n', "200", notice) && notice.code == 10);
    assert(parsePendingEvent('n', "201", notice) && notice.code == 11);
    assert(parsePendingEvent('n', "129032", notice) && notice.code == 254);
    assert(parsePendingEvent('n', "129033", notice) && notice.code == 255);
    for (const char* bad : {"", "-1", "1.5", "4294967296", "1 2", "cancel"})
        assert(!parsePendingEvent('n', bad, notice));
    for (const char* bad : {"0", "3", "12", "24", "25", "26", "257", "unknown"})
        assert(!parsePendingEvent('N', bad, notice));

    setenv("CTA_EVENT_LOG_PATH", "pending_events.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    auto send = [&](char cmd, const char* input, const Bytes& expected, const Bytes& reply) {
        assert(parsePendingEvent(cmd, input, notice));
        port.sent.clear();
        port.replyOnSend = {6, 0};
        const auto frame = makeFrame(8, 1, reply);
        port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        auto result = cmd == 'n' ? device.basicPendingEventTime(notice.code)
                                 : device.basicPendingEventType(notice.code);
        device.processNextRequest();
        assert(port.sent.size() == 2 && port.sent.front() == makeFrame(8, 1, expected));
        return result.get();
    };
    assert(send('n', "600", {0x18, 18}, {APP_ACK, 0x18}).responesCode == ResponseCode::OK);
    assert(send('n', "unknown", {0x18, 0}, {APP_ACK, 0x19}).responesCode == ResponseCode::TIMEOUT);
    for (unsigned char code : {SHED, END_SHED, POWER_LEVEL, CPP, GRID_EMERGENCY, LOADUP})
        assert(send('N', std::to_string(code).c_str(), {0x19, code}, {APP_ACK, 0x19}).responesCode == ResponseCode::OK);
    assert(send('N', "cancel", {0x19, 2}, {APP_ACK, END_SHED}).responesCode == ResponseCode::TIMEOUT);
    auto nak = send('N', "1", {0x19, 1}, {APP_NAK, 2});
    assert(nak.responesCode == ResponseCode::APPLICATION_NAK && nak.applicationNakReason == 2);
    bool invalid = false;
    try { device.basicPendingEventType(0x1A); }
    catch (const std::invalid_argument&) { invalid = true; }
    assert(invalid);
    std::ifstream file("pending_events.csv");
    std::ostringstream events;
    events << file.rdbuf();
    assert(events.str().find(",application_ack,inbound,pending_event_time,ack,") != std::string::npos);
    assert(events.str().find(",application_ack,inbound,pending_event_type,ack,") != std::string::npos);
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkGridGuidance()
{
    setenv("CTA_EVENT_LOG_PATH", "guidance_events.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    const auto exchangeGuidance = [&](unsigned char indicator, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(8, 1, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        auto result = device.basicGridGuidance(indicator);
        device.processNextRequest();
        assert(port.sent.front() == makeFrame(8, 1, {0x0C, indicator}));
        return result.get();
    };
    for (unsigned char indicator = 0; indicator <= 2; ++indicator)
        assert(exchangeGuidance(indicator, {{APP_ACK, 0x0C}}).responesCode == ResponseCode::OK);
    assert(exchangeGuidance(1, {{APP_ACK, GRID_EMERGENCY}}).responesCode == ResponseCode::TIMEOUT);
    const auto rejected = exchangeGuidance(2, {{APP_ACK, GRID_EMERGENCY}, {APP_NAK, 1}});
    assert(rejected.responesCode == ResponseCode::APPLICATION_NAK && rejected.applicationNakReason == 1);
    port.replyOnSend = {0x15, 7};
    auto linkReject = device.basicGridGuidance(0);
    device.processNextRequest();
    assert(linkReject.get().responesCode == ResponseCode::NAK);
    for (unsigned indicator = 3; indicator <= 255; ++indicator)
    {
        bool invalid = false;
        try { device.basicGridGuidance(static_cast<unsigned char>(indicator)); }
        catch (const std::invalid_argument&) { invalid = true; }
        assert(invalid);
    }
    std::ifstream file("guidance_events.csv");
    std::ostringstream events;
    events << file.rdbuf();
    assert(events.str().find(",link_ack,inbound,grid_guidance,ack,") != std::string::npos);
    assert(events.str().find(",application_ack,inbound,grid_guidance,ack,") != std::string::npos);
    assert(events.str().find(",link_nak,inbound,grid_guidance,nak,") != std::string::npos);
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkPowerLevelRequest()
{
    PowerLevelInput input{};
    for (const auto& example : std::initializer_list<std::pair<const char*, unsigned char>>{
        {"absorb 0", 0x00}, {"absorb 20", 0x19}, {"absorb 50", 0x40},
        {"absorb 100", 0x7f}, {"produce 0", 0x80}, {"produce 50", 0xc0},
        {"produce 100", 0xff}})
    {
        assert(parsePowerLevelInput(example.first, input));
        assert(input.opcode2 == example.second);
    }
    for (const char* invalid : {"", "50", "export 20", "absorb -1", "produce 101",
                               "absorb 50.5", "absorb 50 extra"})
        assert(!parsePowerLevelInput(invalid, input));

    RecordingPort port(Bytes{}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    const auto exchangePowerReply = [&](const char* line, const Bytes& reply) {
        assert(parsePowerLevelInput(line, input));
        port.replyOnSend = {0x06, 0x00};
        const auto frame = makeFrame(0x08, 0x01, reply);
        port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        auto result = device.basicPowerLevel(input.opcode2);
        device.processNextRequest();
        return result.get();
    };

    assert(exchangePowerReply("absorb 50", {APP_ACK, POWER_LEVEL}).responesCode == ResponseCode::OK);
    assert(port.sent.front() == makeFrame(0x08, 0x01, {POWER_LEVEL, 0x40}));
    port.sent.clear();
    const auto rejected = exchangePowerReply("produce 20", {APP_NAK, 1});
    assert(port.sent.front() == makeFrame(0x08, 0x01, {POWER_LEVEL, 0x99}));
    assert(rejected.responesCode == ResponseCode::APPLICATION_NAK);
    assert(rejected.applicationNakReason == 1);
}

class PriceGroupPort : public RecordingPort
{
public:
    explicit PriceGroupPort(bool rejectNext) : RecordingPort({}, false), rejectNext(rejectNext) {}
    int send(const unsigned char* buffer, int length) override
    {
        if (length == 8)
            incoming = rejectNext && buffer[4] == NEXT_RELATIVE_PRICE
                ? Bytes{0x15, 0x07} : Bytes{0x06, 0x00};
        return RecordingPort::send(buffer, length);
    }

    bool rejectNext;
};

class SlowPriceAck : public ProcessMessageMock
{
public:
    void processLinkLayerAckNak(ILinkLayerCommSend*, cea2045MessageHeader*, MessageCode) override
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1050));
    }
};

static void checkRelativePrices()
{
    unsigned char code;
    assert(parseRelativePrice("unknown", code) && code == 0x00);
    assert(parseRelativePrice("0", code) && code == 0x01);
    assert(parseRelativePrice("0.5", code) && code == 0x29);
    assert(parseRelativePrice("1", code) && code == 0x41);
    assert(parseRelativePrice("1.5", code) && code == 0x54);
    assert(parseRelativePrice("2", code) && code == 0x65);
    assert(parseRelativePrice("3", code) && code == 0x81);
    assert(parseRelativePrice("9.79", code) && code == 0xfe);
    assert(parseRelativePrice("10", code) && code == 0xff);
    assert(!parseRelativePrice("-1", code));
    assert(!parseRelativePrice("nan", code));
    assert(!parseRelativePrice("1x", code));
    assert(parsePricePeriod("unknown", code) && code == 0x00);
    assert(parsePricePeriod("1", code) && code == 0x01);
    assert(parsePricePeriod("300", code) && code == 0x0c);
    assert(pricePeriodSeconds(code) == 288);
    assert(parsePricePeriod("129032", code) && code == 0xfe);
    assert(parsePricePeriod("129033", code) && code == 0xff);
    assert(!parsePricePeriod("0", code));

    const std::vector<Bytes> expected{
        makeFrame(0x08, 0x01, {PRESENT_RELATIVE_PRICE, 0x41}),
        makeFrame(0x08, 0x01, {NEXT_RELATIVE_PRICE, 0x65}),
        makeFrame(0x08, 0x01, {TIME_REMAINING_PRICE, 0x0c})
    };
    for (bool rejectNext : {false, true})
    {
        PriceGroupPort port(rejectNext);
        LinkLayerCommImpl link(&port);
        ProcessMessageMock processor;
        CEA2045DeviceUCM device(&link, &processor);
        auto result = device.basicRelativePriceGroup(0x41, 0x65, 0x0c);
        auto queuedCommand = device.basicShed(0);
        device.processNextRequest();
        const auto status = result.get();
        assert(queuedCommand.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout);
        if (rejectNext)
        {
            assert(status.responesCode == ResponseCode::NAK);
            assert(port.sent == std::vector<Bytes>(expected.begin(), expected.begin() + 2));
        }
        else
        {
            assert(status.responesCode == ResponseCode::OK);
            assert(port.sent == expected);
        }
    }

    PriceGroupPort port(false);
    LinkLayerCommImpl link(&port);
    SlowPriceAck processor;
    CEA2045DeviceUCM device(&link, &processor);
    auto result = device.basicRelativePriceGroup(0x41, 0x65, 0x0c);
    device.processNextRequest();
    assert(result.get().responesCode == ResponseCode::INTER_MESSAGE_TIMEOUT);
    assert(port.sent.size() == 1);
}

static void checkCapabilityBitmap()
{
    ResponseCodes before{}, after{};
    before.hasCapabilityBitmap = after.hasCapabilityBitmap = true;
    for (unsigned bit = 0; bit <= 8; ++bit) {
        after.capabilityBitmap = 1u << bit;
        CapabilityComparison selected(before, after, bit, true);
        assert(selected.warning.empty() && selected.details.find("other_bits=unchanged") != std::string::npos);
    }
    before.capabilityBitmap = 0x80000102u;
    after.capabilityBitmap = 0x44;
    CapabilityComparison changes(before, after, 6, true);
    assert(changes.details == "before=0x80000102 after=0x00000044 other_bits=changed "
                              "other_mask=0x80000106 bit1=1->0 bit2=0->1 bit8=1->0 bit31=1->0");
    assert(changes.warning.find("Bit 31 (Reserved) 1->0") != std::string::npos);
    assert(changes.warning.find("Bit 6 ") == std::string::npos);
    CapabilityComparison recovered(before, after, 6, false);
    assert(recovered.warning.empty() && recovered.details.find("other_bits=unavailable") != std::string::npos);
    assert(recovered.details.find("reason=communication_reset_or_recovery") != std::string::npos);

    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto queueReplies = [&](std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {0x06, 0x00};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(0x08, 0x02, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
    };

    queueReplies({{0x03, 0x84, 0x01}, {0x01, 0x83, 0x00}});
    auto enabled = device.intermediateSetCapabilityBit(6, true);
    device.processNextRequest();
    const auto success = enabled.get();
    assert(success.responesCode == ResponseCode::OK && success.hasIntermediateResponseCode);
    assert(success.intermediateResponseCode == 0);
    assert(port.sent.front() == makeFrame(0x08, 0x02, {0x01, 0x03, 0x06, 0x01}));
    assert(port.sent.size() == 3); // Request and Link ACKs for both valid replies.

    queueReplies({{0x01, 0x83, 0x02}});
    auto disabled = device.intermediateSetCapabilityBit(6, false);
    device.processNextRequest();
    const auto rejection = disabled.get();
    assert(rejection.responesCode == ResponseCode::OK && rejection.hasIntermediateResponseCode);
    assert(rejection.intermediateResponseCode == 2);
    assert(port.sent.front() == makeFrame(0x08, 0x02, {0x01, 0x03, 0x06, 0x00}));

    for (const Bytes& malformed : {Bytes{0x01, 0x83}, Bytes{0x01, 0x83, 0x00, 0x00}})
    {
        queueReplies({malformed});
        auto result = device.intermediateSetCapabilityBit(6, true);
        device.processNextRequest();
        assert(result.get().responesCode == ResponseCode::INVALID_RESPONSE);
    }

    queueReplies({{0x01, 0x83, 0x00}, {0x03, 0x84, 0x01}});
    auto temperature = device.intermediateGetPresentTemperature();
    device.processNextRequest();
    const auto temperatureStatus = temperature.get();
    assert(temperatureStatus.responesCode == ResponseCode::OK && temperatureStatus.hasIntermediateResponseCode);
    assert(temperatureStatus.intermediateResponseCode == 1);
}

class TestUtcReply : public UCMImpl
{
public:
    void processGetUTCTimeResponse(cea2045GetUTCTimeResponse* reply) override
    {
        if (!available)
            return;
        reply->responseCode = 0;
        reply->utcSeconds = time.seconds;
        reply->timezoneOffsetQuarterHours = time.zoneQuarterHours;
        reply->dstOffsetQuarterHours = time.dstQuarterHours;
    }

    bool available = true;
    CtaUtcTime time{};
};

static void checkSimpleTimeSync()
{
    setenv("TZ", "America/Los_Angeles", 1);
    tzset();
    SimpleTimeSyncSchedule schedule(true);
    std::tm local{};
    bool manual = false;
    // Pacific time springs from 01:59 to 03:00 and repeats 01:00 in November.
    assert(!schedule.take(1772960399, local, manual));
    assert(schedule.take(1772960400, local, manual) && !manual);
    assert(local.tm_wday == 0 && local.tm_hour == 1 && local.tm_isdst == 0);
    assert(!schedule.take(1772960459, local, manual));
    assert(schedule.take(1772964001, local, manual) && local.tm_hour == 3 && local.tm_isdst > 0);
    assert(schedule.take(1793520000, local, manual) && local.tm_hour == 1 && local.tm_isdst > 0);
    assert(schedule.take(1793523600, local, manual) && local.tm_hour == 1 && local.tm_isdst == 0);
    schedule.unsupported();
    assert(!schedule.take(1793527200, local, manual));
    schedule.request();
    assert(schedule.take(1793527201, local, manual) && manual);
    assert(!schedule.take(1793530800, local, manual));
    SimpleTimeSyncSchedule oneShot(false);
    oneShot.request();
    oneShot.request();
    assert(!oneShot.take(1793516399, local, manual));
    assert(oneShot.take(1793516400, local, manual) && manual && local.tm_hour == 0);
    assert(!oneShot.take(1793520000, local, manual));

    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM dev(&link, &processor);
    const auto send = [&](unsigned day, unsigned hour, const Bytes& reply) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        const auto frame = makeFrame(8, 1, reply);
        port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        auto result = dev.basicSimpleTimeSync(day, hour);
        dev.processNextRequest();
        return result.get();
    };
    assert(send(0, 0, {APP_ACK, 0x16}).responesCode == ResponseCode::OK);
    assert(port.sent.front() == makeFrame(8, 1, {0x16, 0}));
    assert(send(6, 23, {APP_ACK, 0x16}).responesCode == ResponseCode::OK);
    assert(port.sent.front() == makeFrame(8, 1, {0x16, 0xd7}));
    assert(send(3, 12, {APP_ACK, GRID_GUIDANCE}).responesCode == ResponseCode::TIMEOUT);
    assert(port.sent.front() == makeFrame(8, 1, {0x16, 0x6c}));
    const auto unsupported = send(2, 12, {APP_NAK, 1});
    assert(unsupported.responesCode == ResponseCode::APPLICATION_NAK && unsupported.applicationNakReason == 1);
    for (const auto& invalid : {Bytes{7, 0}, Bytes{0, 24}})
    {
        bool rejected = false;
        try { dev.basicSimpleTimeSync(invalid[0], invalid[1]); }
        catch (const std::invalid_argument&) { rejected = true; }
        assert(rejected);
    }
}

static void checkUtcTime()
{
    setenv("TZ", "America/Los_Angeles", 1);
    tzset();
    const std::string leaps =
        "#@ 4007750400\n"
        "3124137600 32 # epoch offset\n"
        "3345062400 33\n3439756800 34\n3550089600 35\n3644697600 36\n3692217600 37\n";
    const auto encode = [&](std::time_t now, CtaUtcTime& time) {
        std::istringstream table(leaps);
        std::string error;
        return encodeCtaUtcTime(now, table, time, error);
    };

    CtaUtcTime time{};
    assert(encode(946684800, time) && time.seconds == 0);
    assert(encode(1483228799, time) && time.seconds == 1483228799 - 946684800 + 4);
    assert(encode(1483228800, time) && time.seconds == 1483228800 - 946684800 + 5);
    assert(encode(1784064381, time) && time.seconds == 0x31e96602);
    assert(time.zoneQuarterHours == -32 && time.dstQuarterHours == 4);
    assert(encode(1797283581, time) && time.seconds == 0x32b31b82);
    assert(time.zoneQuarterHours == -32 && time.dstQuarterHours == 0);
    assert(!encode(946684799, time));
    assert(!encode(1798761600, time)); // Exactly at table expiration.
    std::istringstream missingExpiration("3124137600 32\n");
    std::string error;
    assert(!encodeCtaUtcTime(1797283581, missingExpiration, time, error));
    assert(error == "invalid_or_expired_leap_second_table");

    const auto request = makeFrame(0x08, 0x02, {0x02, 0x00});
    RecordingPort port(request, false);
    LinkLayerCommImpl link(&port);
    TestUtcReply provider;
    provider.time = time;
    ProcessMessageUCM processor(&provider);
    CEA2045DeviceUCM device(&link, &processor);
    ReceiveBuffer buffer(64);
    device.recvOne(buffer);
    const std::vector<Bytes> restricted{{0x15, 0x07}};
    assert(port.sent == restricted);
    negotiatePayload(device, port);
    port.incoming = request;
    device.recvOne(buffer);
    const Bytes linkAck{0x06, 0x00};
    const std::vector<Bytes> success{
        linkAck, makeFrame(0x08, 0x02, {0x02, 0x80, 0x00, 0x32, 0xb3, 0x1b, 0x82, 0xe0, 0x00})
    };
    assert(port.sent == success);

    provider.available = false;
    port.sent.clear();
    port.incoming = request;
    device.recvOne(buffer);
    const std::vector<Bytes> unavailable{
        linkAck, makeFrame(0x08, 0x02, {0x02, 0x80, 0x06, 0, 0, 0, 0, 0, 0})
    };
    assert(port.sent == unavailable);
}

static void checkSetUtcTime()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto setTime = [&](std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {0x06, 0x00};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(0x08, 0x02, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        auto result = device.intermediateSetUtcTime(0x31e96602, -32, 4);
        device.processNextRequest();
        return result.get();
    };

    // A full GET reply arriving before the SET reply cannot complete the request.
    const auto accepted = setTime({
        {0x02, 0x80, 0, 0x32, 0xb3, 0x1b, 0x82, 0xe0, 0},
        {0x02, 0x80, 0}
    });
    const auto expected = makeFrame(0x08, 0x02, {0x02, 0, 0x31, 0xe9, 0x66, 0x02, 0xe0, 4});
    assert(port.sent.front() == expected);
    assert(port.sent.size() == 3);
    assert(accepted.responesCode == ResponseCode::OK && accepted.hasIntermediateResponseCode);
    assert(accepted.intermediateResponseCode == 0);

    const auto rejected = setTime({{0x02, 0x80, 0x02}});
    assert(rejected.responesCode == ResponseCode::OK && rejected.hasIntermediateResponseCode);
    assert(rejected.intermediateResponseCode == 2);

    const auto malformed = setTime({{0x02, 0x80, 0, 0}});
    assert(malformed.responesCode == ResponseCode::INVALID_RESPONSE);
    const auto noReply = setTime({});
    assert(noReply.responesCode == ResponseCode::TIMEOUT);
}

static void checkSetTemperatureOffset()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto queueReplies = [&](std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {0x06, 0x00};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(0x08, 0x02, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
    };

    queueReplies({{0x03, 0x82, 0}});
    auto immediate = device.intermediateSetTemperatureOffset(4, TemperatureUnits::C);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, {0x03, 0x02, 4, 1}));
    const auto accepted = immediate.get();
    assert(accepted.responesCode == ResponseCode::OK && accepted.hasIntermediateResponseCode);
    assert(accepted.intermediateResponseCode == 0);

    // A valid GET readback must not complete a targeted SET.
    queueReplies({{0x03, 0x82, 0, 6, 0, CPP}, {0x03, 0x82, 2}});
    auto targeted = device.intermediateSetTemperatureOffset(4, TemperatureUnits::F, SHED);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, {0x03, 0x02, 4, 0, SHED}));
    assert(port.sent.size() == 3);
    const auto rejected = targeted.get();
    assert(rejected.responesCode == ResponseCode::OK && rejected.hasIntermediateResponseCode);
    assert(rejected.intermediateResponseCode == 2);

    queueReplies({{0x03, 0x82, 0, 6}});
    auto malformed = device.intermediateSetTemperatureOffset(4, TemperatureUnits::F);
    device.processNextRequest();
    assert(malformed.get().responesCode == ResponseCode::INVALID_RESPONSE);

    queueReplies({{0x03, 0x82, 0, 6, 0, CPP}});
    auto get = device.intermediateGetTemperatureOffset(CPP);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, {0x03, 0x02, CPP}));
    const auto readback = get.get();
    assert(readback.responesCode == ResponseCode::OK && readback.hasIntermediateResponseCode);
    assert(readback.intermediateResponseCode == 0);

    queueReplies({{3, 0x82, 0}, {3, 0x82, 0, 5, 1, SHED}, {3, 0x82, 0, 7, 0, CPP}});
    auto matched = device.intermediateGetTemperatureOffset(CPP);
    device.processNextRequest();
    assert(matched.get().temperaturePayload == Bytes({3, 0x82, 0, 7, 0, CPP}));
    queueReplies({{3, 0x82, 0}});
    auto noOffset = device.intermediateGetTemperatureOffset();
    device.processNextRequest();
    assert(noOffset.get().responesCode == ResponseCode::INVALID_RESPONSE);

    const Bytes point{3, 0x83, 0, 0, 3, 0, 0, 120};
    queueReplies({{3, 0x83, 0}, {3, 0x82, 0, 4, 0}, point});
    auto getPoint = device.intermediateGetSetPoint();
    device.processNextRequest();
    assert(getPoint.get().temperaturePayload == point);
    queueReplies({point, {3, 0x83, 2}});
    auto setPoint = device.intermediateSetSetpoints(3, TemperatureUnits::F, 120, 0x8000);
    device.processNextRequest();
    assert(setPoint.get().intermediateResponseCode == 2);
    queueReplies({{3, 0x83, 0}});
    auto noPoint = device.intermediateGetSetPoint();
    device.processNextRequest();
    assert(noPoint.get().responesCode == ResponseCode::INVALID_RESPONSE);
    queueReplies({{3, 0x83, 1}});
    auto unsupported = device.intermediateGetSetPoint();
    device.processNextRequest();
    assert(unsupported.get().intermediateResponseCode == 1);
}

static void checkAutonomousCycling()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto queueReplies = [&](std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {0x06, 0x00};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(0x08, 0x02, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
    };
    const Bytes startNow{0x04, 0x00, 0, 0, 0, 42, 0, 0, 0, 0, 0, 60, 75};
    const Bytes terminate{0x04, 0x01, 0, 0, 0, 42};

    CyclingOptions options;
    queueReplies({{0x04, 0x80, 0}});
    auto started = device.intermediateStartCycling(42, 0, 60, 75, options);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, startNow));
    assert(started.get().intermediateResponseCode == 0);

    const Bytes legacy{0x04, 0x00, 0, 0, 0, 42, 0, 0, 0, 0, 0, 60, 75, 0, 0, 0xff};
    queueReplies({{0x04, 0x80, 6}});
    auto fixed = device.intermediateStartCycling(42, 0, 60, 75, 0, 0, 0xff);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, legacy));
    assert(port.sent.size() == 2 && fixed.get().intermediateResponseCode == 6);

    options.cyclePeriodMinutes = 30;
    Bytes custom = startNow;
    custom.insert(custom.end(), {0, 0, 0xff, 30});
    queueReplies({{0x04, 0x81, 0}, {0x04, 0x80, 2}});
    auto customStart = device.intermediateStartCycling(42, 0, 60, 75, options);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, custom));
    const auto rejection = customStart.get();
    assert(rejection.responesCode == ResponseCode::OK && rejection.hasIntermediateResponseCode);
    assert(rejection.intermediateResponseCode == 2);

    queueReplies({{0x04, 0x80, 2}, {0x04, 0x81, 0}});
    auto stopped = device.intermediateTerminateCycling(42);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, terminate));
    const auto success = stopped.get();
    assert(success.responesCode == ResponseCode::OK && success.hasIntermediateResponseCode);
    assert(success.intermediateResponseCode == 0);

    Bytes delayedStop = terminate;
    delayedStop.push_back(5);
    queueReplies({{0x04, 0x81, 0}});
    auto delayed = device.intermediateTerminateCycling(42, 5);
    device.processNextRequest();
    assert(port.sent.front() == makeFrame(0x08, 0x02, delayedStop));
    assert(delayed.get().responesCode == ResponseCode::OK);
}

static void checkAdvancedLoadUp()
{
    setenv("CTA_EVENT_LOG_PATH", "load_up_events.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const Bytes ack{0x06, 0};
    const Bytes success{0x0C, 0x80, 0};
    const Bytes error{0x0C, 0x80, 2};
    const Bytes active{0x0C, 0x80, 0, 0, 60, 0, 5, 2};
    const Bytes inactive{0x0C, 0x80, 0, 0, 0, 0, 0, 0xFF};
    const Bytes temperature{0x03, 0x84, 1};
    const auto exchangeFrames = [&](std::future<ResponseCodes> result, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = ack;
        for (const auto& payload : replies)
        {
            auto frame = makeFrame(0x08, 0x02, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        device.processNextRequest();
        assert(port.sent.size() == 1 + replies.size());
        for (size_t i = 1; i < port.sent.size(); ++i)
            assert(port.sent[i] == ack);
        return result.get();
    };
    const auto blocked = [&](ResponseCode expected) {
        port.sent.clear();
        auto read = device.intermediateGetAdvancedLoadUp();
        device.processNextRequest();
        assert(read.get().responesCode == expected);
        auto write = device.intermediateSetAdvancedLoadUp(60, 5, 2, 1);
        device.processNextRequest();
        assert(write.get().responesCode == expected && port.sent.empty());
    };
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    Bytes info(15, 0);
    info[0] = 1;
    info[1] = 0x81;
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    blocked(ResponseCode::CAPABILITY_UNSUPPORTED);
    info[11] = info[12] = info[13] = 0xFF;
    info[14] = 0xBF; // Every bit except bit 6, including reserved bits.
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    info[7] = 0x80; // Manufacturer-defined device type.
    info[14] = 0x40;
    exchangeFrames(device.intermediateGetPresentTemperature(), {info, temperature});
    blocked(ResponseCode::CAPABILITY_UNSUPPORTED);
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    exchangeFrames(device.intermediateSetCapabilityBit(6, false), {{1, 0x83, 0}});
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    assert(!exchangeFrames(device.intermediateGetDeviceInformation(), {{1, 0x81, 1}}).hasCapabilityBitmap);
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    auto shortInfo = info;
    shortInfo.pop_back();
    assert(exchangeFrames(device.intermediateGetDeviceInformation(), {shortInfo}).responesCode
           == ResponseCode::INVALID_RESPONSE);
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    const auto get = [&](std::initializer_list<Bytes> replies) {
        auto result = exchangeFrames(device.intermediateGetAdvancedLoadUp(), replies);
        assert(port.sent.front() == makeFrame(0x08, 0x02, {0x0C, 0}));
        return result;
    };
    for (const auto& status : {success, error})
    {
        auto missing = get({status});
        assert(missing.responesCode == ResponseCode::INVALID_RESPONSE);
        assert(missing.hasIntermediateResponseCode && missing.intermediateResponseCode == status[2]);
        auto recovered = get({temperature, status, inactive});
        assert(recovered.responesCode == ResponseCode::OK && recovered.intermediateResponseCode == 0);
        auto set = exchangeFrames(device.intermediateSetAdvancedLoadUp(60, 5, 2),
                                  {active, temperature, status});
        assert(set.responesCode == ResponseCode::OK && set.hasIntermediateResponseCode);
        assert(set.intermediateResponseCode == status[2]);
    }
    assert(get({temperature}).responesCode == ResponseCode::TIMEOUT);
    assert(exchangeFrames(device.intermediateSetAdvancedLoadUp(60, 5, 2), {active}).responesCode
           == ResponseCode::TIMEOUT);
    auto other = exchangeFrames(device.intermediateGetPresentTemperature(), {active, success, temperature});
    assert(other.responesCode == ResponseCode::OK && other.intermediateResponseCode == 1);
    for (size_t length = 2; length <= 20; ++length)
    {
        if (length == 3)
            continue;
        Bytes payload = active;
        payload.resize(length);
        bool valid = length == 8 || length == 9 || length == 13 || (length >= 17 && length <= 19);
        assert(get({payload}).responesCode == (valid ? ResponseCode::OK : ResponseCode::INVALID_RESPONSE));
    }
    negotiatePayload(device, port);
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    std::ifstream file("load_up_events.csv");
    std::ostringstream contents;
    contents << file.rdbuf();
    const auto events = contents.str();
    assert(events.find("activity_state=inactive") != std::string::npos);
    assert(events.find("activity_state=active") != std::string::npos);
    assert(events.find("readback_status=missing_required_fields") != std::string::npos);
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkCorruptFrameRecovery()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    PayloadReceiver receiver;
    ProcessMessageUCM processor(&receiver);
    CEA2045DeviceUCM device(&link, &processor);
    const Bytes ack{6, 0}, checksumNak{21, 3};
    const auto damaged = [](Bytes frame) {
        frame.back() ^= 1;
        return frame;
    };
    const auto run = [&](std::future<ResponseCodes> request, std::initializer_list<Bytes> frames) {
        port.sent.clear();
        port.replyOnSend = ack;
        for (const auto& frame : frames)
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        device.processNextRequest();
        return request.get();
    };
    const auto corrupt = damaged(makeFrame(8, 1, {CUST_OVERRIDE, 1}));
    const auto accepted = makeFrame(8, 1, {APP_ACK, SHED});
    auto reply = run(device.basicShed(1), {corrupt, accepted});
    assert(reply.responesCode == ResponseCode::OK);
    assert((port.sent == std::vector<Bytes>{makeFrame(8, 1, {SHED, 1}), checksumNak, ack}));

    reply = run(device.basicShed(1), {corrupt, makeFrame(8, 1, {APP_NAK, 5})});
    assert(reply.responesCode == ResponseCode::APPLICATION_NAK && reply.applicationNakReason == 5);
    reply = run(device.basicShed(1), {corrupt, damaged(accepted), makeFrame(8, 1, {APP_ACK, LOADUP})});
    assert(reply.responesCode == ResponseCode::BAD_CRC);
    assert(port.sent.size() == 4 && port.sent[1] == checksumNak && port.sent[2] == checksumNak);
    // A later request with no corruption retains its own timeout.
    assert(run(device.basicShed(1), {}).responesCode == ResponseCode::TIMEOUT);

    const auto payload = makeFrame(8, 3, {MAXPAYLOAD_RESP, 5});
    assert(run(device.queryMaxPayload(), {damaged(payload), payload}).responesCode == ResponseCode::OK);
    Bytes values{6, 128, 0};
    values.resize(3 + sizeof(cea2045CommodityData), 0);
    const auto reading = makeFrame(8, 2, values);
    const auto temperature = makeFrame(8, 2, {3, 0x84, 0, 0, 1, 0, 0, 20});
    reply = run(device.intermediateGetCommodity(), {damaged(reading), temperature, reading});
    assert(reply.responesCode == ResponseCode::OK);
    assert(receiver.commodityReplies == 1 && receiver.records == 1 && receiver.temperatures == 0);
    assert(port.sent.size() == 4 && port.sent[1] == checksumNak && port.sent[3] == ack);
}

static void checkApplicationTiming()
{
    struct TimedPort : RecordingPort {
        TimedPort() : RecordingPort({}, false) {}
        std::vector<std::pair<int, Bytes>> reads;
        std::vector<int> waits;
        int recv(unsigned char* buffer, int length, int wait) override {
            waits.push_back(wait);
            if (reads.empty()) return 0;
            const auto next = reads.front();
            reads.erase(reads.begin());
            // A scheduled reader can return after its poll deadline.
            std::this_thread::sleep_for(std::chrono::milliseconds(next.first));
            incoming = next.second;
            return RecordingPort::recv(buffer, length, wait);
        }
    } port;
    LinkLayerCommImpl link(&port);
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&link, &processor);
    const Bytes ack{6, 0};
    const Bytes reply = makeFrame(8, 1, {APP_ACK, SHED});
    const Bytes head(reply.begin(), reply.begin() + 3), tail(reply.begin() + 3, reply.end());
    const auto shed = [&]() {
        port.waits.clear();
        auto pending = device.basicShed(0);
        device.processNextRequest();
        assert(port.reads.empty());
        return pending.get().responesCode;
    };
    port.reads = {{0, ack}, {3010, head}, {120, tail}};
    assert(shed() == ResponseCode::OK);
    assert(port.waits.at(1) > 3000 && port.waits[1] <= 3100);
    assert(port.waits.at(2) > 120 && port.waits[2] <= 500);

    port.reads = {{0, ack}, {3110, reply}};
    assert(shed() == ResponseCode::TIMEOUT && processor.incompleteCount == 0);
    const auto previous = processor.basicCount;
    Bytes batch = tail;
    batch.insert(batch.end(), reply.begin(), reply.end());
    port.reads = {{0, ack}, {0, head}, {510, batch}};
    assert(shed() == ResponseCode::TIMEOUT && processor.incompleteCount == 1);
    assert(processor.basicCount == previous + 1);

    port.reads = {{0, ack}, {20, makeFrame(8, 1, {APP_ACK, LOADUP})}};
    assert(shed() == ResponseCode::TIMEOUT);
    assert(port.waits.at(2) < port.waits.at(1));
    Bytes damaged = reply;
    damaged.back() ^= 1;
    port.reads = {{0, ack}, {20, damaged}, {20, damaged}, {0, head}, {0, tail}};
    assert(shed() == ResponseCode::OK);
    assert(port.waits.at(3) < port.waits.at(2) && port.waits[2] < port.waits[1]);
    assert(port.waits.at(4) <= 500);
    port.reads = {{0, ack}, {20, damaged}, {3100, reply}};
    assert(shed() == ResponseCode::BAD_CRC);
    port.reads = {{0, ack}};
    port.waits.clear();
    auto query = device.queryMaxPayload();
    device.processNextRequest();
    assert(query.get().responesCode == ResponseCode::TIMEOUT);
    assert(port.waits.at(1) > 2900 && port.waits[1] <= 3000);

    const auto payload = makeFrame(8, 3, {MAXPAYLOAD_RESP, 5});
    port.reads = {{0, ack}, {0, Bytes(payload.begin(), payload.begin() + 4)},
                  {550, Bytes(payload.begin() + 4, payload.end())}};
    port.waits.clear();
    auto slowQuery = device.queryMaxPayload();
    device.processNextRequest();
    assert(slowQuery.get().responesCode == ResponseCode::TIMEOUT);
    assert(port.waits.at(2) <= 500 && processor.dataLinkCount == 0);
    assert(processor.incompleteCount == 2);
}

static void checkPeriodicReadRetries()
{
    using namespace std::chrono;
    const PeriodicRead::Time start{};
    ResponseCodes result{};
    result.responesCode = ResponseCode::NO_ACK_RECEIVED;
    for (int secondsBetween : {30, 60}) {
        PeriodicRead poll("test", "", "", secondsBetween, start);
        for (int i = 1; i <= 4; ++i) {
            const auto now = start + seconds(i - 1);
            assert(poll.due(now));
            poll.begin(now, 4);
            assert(poll.attempt == i && poll.generation == 4);
            assert(poll.defer(result, now, seconds(1)) == (i < 4));
            if (i < 4) assert(!poll.due(now + milliseconds(999)));
            assert(poll.next == start + seconds(secondsBetween));
        }
        poll.attempt = 0;
        assert(!poll.due(poll.next - milliseconds(1)));
        poll.begin(poll.next, 5);
        assert(!poll.defer(result, poll.next - milliseconds(100), milliseconds(100)));
    }
    for (auto code : {ResponseCode::TIMEOUT, ResponseCode::APPLICATION_NAK,
                      ResponseCode::SEND_ERROR, ResponseCode::INVALID_RESPONSE,
                      ResponseCode::BAD_CRC, ResponseCode::OK}) {
        result.responesCode = code;
        assert(!retryReadLink(result, 1));
    }
    result.responesCode = ResponseCode::NAK;
    for (int i = 0; i <= 7; ++i) {
        result.nak = static_cast<LinkLayerNakCode>(i);
        assert(retryReadLink(result, 1) == (i == 1 || i == 3));
    }
}

static void checkFailedRequestWrites()
{
    struct FailedPort : RecordingPort {
        explicit FailedPort(int count) : RecordingPort({6, 0}, false), count(count) {}
        int send(const unsigned char*, int) override { return count; }
        int count;
    };
    for (int count : {-1, 0, 5}) {
        FailedPort port(count);
        LinkLayerCommImpl link(&port);
        ProcessMessageMock processor;
        CEA2045DeviceUCM device(&link, &processor);
        // A queued ACK cannot establish support after an incomplete six-byte probe.
        auto probe = device.querySuportDataLinkMessages();
        device.processNextRequest();
        assert(probe.get().responesCode == ResponseCode::SEND_ERROR);
        assert(processor.ackNakCount == 0);
        assert(port.incoming == Bytes({6, 0}));
        port.incoming.clear();
        auto shed = device.basicShed(0);
        device.processNextRequest();
        assert(shed.get().responesCode == ResponseCode::SEND_ERROR);
    }
}

static void checkDiscoveryPolicy()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&link, &processor);
    const auto probe = [&](bool dataLink, Bytes reply) {
        port.replyOnSend = reply;
        auto pending = dataLink ? device.querySuportDataLinkMessages()
                                : device.querySuportIntermediateMessages();
        device.processNextRequest();
        return pending.get().responesCode;
    };
    const auto checkInfo = [&](ResponseCode expected) {
        port.sent.clear();
        auto info = device.intermediateGetDeviceInformation();
        device.processNextRequest();
        assert(info.get().responesCode == expected);
        // An allowed request reaches the silent port and waits for its link ACK.
        assert(port.sent.size() == (expected == ResponseCode::NO_ACK_RECEIVED ? 1u : 0u));
    };

    assert(probe(true, {}) == ResponseCode::NO_ACK_RECEIVED);
    negotiatePayload(device, port);
    assert(probe(false, {}) == ResponseCode::NO_ACK_RECEIVED);
    checkInfo(ResponseCode::NO_ACK_RECEIVED);
    assert(probe(false, {0x15, 0x07}) == ResponseCode::NAK);
    checkInfo(ResponseCode::NO_ACK_RECEIVED);
    assert(probe(false, {0x15, 0x06}) == ResponseCode::NAK);
    checkInfo(ResponseCode::MESSAGE_TYPE_UNSUPPORTED);
    assert(probe(false, {0x06, 0xFF}) == ResponseCode::NO_ACK_RECEIVED);
    checkInfo(ResponseCode::MESSAGE_TYPE_UNSUPPORTED);
    assert(probe(false, {0x15, 0x03}) == ResponseCode::NAK);
    checkInfo(ResponseCode::MESSAGE_TYPE_UNSUPPORTED);
    assert(probe(false, {0x06, 0}) == ResponseCode::OK);
    checkInfo(ResponseCode::NO_ACK_RECEIVED);

    assert(probe(true, {0x15, 0x06}) == ResponseCode::NAK);
    checkInfo(ResponseCode::PAYLOAD_NOT_NEGOTIATED);
    auto query = device.queryMaxPayload();
    device.processNextRequest();
    assert(query.get().responesCode == ResponseCode::MESSAGE_TYPE_UNSUPPORTED);
    assert(port.sent.empty());
    auto basic = device.basicShed(0);
    device.processNextRequest();
    assert(basic.get().responesCode == ResponseCode::NO_ACK_RECEIVED);
    assert(port.sent.size() == 1);
    assert(probe(true, {0x06, 0}) == ResponseCode::OK);
    checkInfo(ResponseCode::PAYLOAD_NOT_NEGOTIATED);
    negotiatePayload(device, port);
    checkInfo(ResponseCode::NO_ACK_RECEIVED);
}

static void checkMessageTypeProbes()
{
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&link, &processor);
    const Bytes ack{0x06, 0x00};
    const Bytes dataLink{0x08, 0x03, 0, 0, 0x76, 0xd3};
    const Bytes intermediate{0x08, 0x02, 0, 0, 0x7a, 0xd0};
    port.replyOnSend = ack;
    auto dataLinkProbe = device.querySuportDataLinkMessages();
    device.processNextRequest();
    assert(dataLinkProbe.get().responesCode == ResponseCode::OK);
    assert(port.sent.front() == dataLink);

    port.replyOnSend = {0x15, 0x06};
    auto intermediateProbe = device.querySuportIntermediateMessages();
    device.processNextRequest();
    const auto rejected = intermediateProbe.get();
    assert(rejected.responesCode == ResponseCode::NAK);
    assert(rejected.nak == LinkLayerNakCode::UNSUPPORTED_MESSAGE_TYPE);
    assert(port.sent.back() == intermediate);

    port.replyOnSend = {0x15, 0x03};
    auto checksumNak = device.querySuportIntermediateMessages();
    device.processNextRequest();
    const auto checksumResult = checksumNak.get();
    assert(checksumResult.responesCode == ResponseCode::NAK);
    assert(checksumResult.nak == LinkLayerNakCode::CHECKSUM_ERROR);

    auto silence = device.querySuportDataLinkMessages();
    device.processNextRequest();
    assert(silence.get().responesCode == ResponseCode::NO_ACK_RECEIVED);

    port.replyOnSend = ack;
    auto basicProbe = device.queryMessageTypeSupported(MessageCode::NONE, 0x08, 0x01);
    device.processNextRequest();
    assert(basicProbe.get().responesCode == ResponseCode::OK);
    assert(port.sent.back() == makeFrame(0x08, 0x01, {}));

    const std::vector<Bytes> ackOnly{ack};
    const std::vector<Bytes> unsupported{{0x15, 0x06}};
    assert(receive(dataLink) == ackOnly);
    assert(receive(intermediate) == ackOnly);
    assert(receive(makeFrame(0x08, 0x04, {})) == unsupported);
}

class TemperatureDevice : public CEA2045DeviceUCM
{
public:
    TemperatureDevice() : CEA2045DeviceUCM(nullptr, nullptr) {}
    std::vector<int> requests;
    bool rejectOffset = false;
    std::future<ResponseCodes> reply(int target)
    {
        requests.push_back(target);
        ResponseCodes result{};
        result.responesCode = ResponseCode::OK;
        result.hasIntermediateResponseCode = true;
        if (target == -2)
            result.temperaturePayload = {3, 0x83, 0, 0, 3, 0, 0, 120};
        else if (rejectOffset)
            result.intermediateResponseCode = 1;
        else
        {
            result.temperaturePayload = {3, 0x82, 0, 4, 0};
            if (target >= 0) result.temperaturePayload.push_back(target);
        }
        std::promise<ResponseCodes> response;
        response.set_value(result);
        return response.get_future();
    }
    std::future<ResponseCodes> intermediateGetSetPoint() override { return reply(-2); }
    std::future<ResponseCodes> intermediateGetTemperatureOffset() override { return reply(-1); }
    std::future<ResponseCodes> intermediateGetTemperatureOffset(unsigned char code) override { return reply(code); }
};

static void checkUncertainWakeLoad()
{
    struct Device : TemperatureDevice {
        ResponseCodes result{};
        bool fail = false;
        std::future<ResponseCodes> send(int code) {
            requests.push_back(code);
            if (fail) throw std::runtime_error("interrupted load command");
            std::promise<ResponseCodes> response;
            response.set_value(result);
            return response.get_future();
        }
        std::future<ResponseCodes> basicShed(unsigned char) override { return send(1); }
        std::future<ResponseCodes> basicEndShed(unsigned char) override { return send(2); }
        std::future<ResponseCodes> basicLoadUp(unsigned char) override { return send(23); }
        std::future<ResponseCodes> intermediateSetAdvancedLoadUp(
            unsigned short, unsigned short, unsigned char) override { return send(12); }
        std::future<ResponseCodes> basicPresentRelativePrice(unsigned char code) override { return reply(code); }
    } device;
    GridRefresh grid;
    const GridRefresh::Load shed{'s', 0, 0, 0, false, 0}, normal{'e', 0, 0, 0, false, 0};
    const GridRefresh::Load replacement{'l', 0, 0, 0, false, 0}, advanced{'a', 30, 1, 0, false, 0};
    grid.setPrice(device, {true, false, 99, 0, 0});
    const auto wake = [&](std::vector<int> expected) {
        device.requests.clear();
        grid.signal(false);
        GridRefresh::Clock::time_point deadline;
        assert(grid.wait(deadline));
        grid.replay(device, deadline, [](const char*, unsigned, const ResponseCodes&) {});
        assert(device.requests == expected);
    };
    for (auto code : {ResponseCode::NO_ACK_RECEIVED, ResponseCode::TIMEOUT,
                      ResponseCode::INVALID_RESPONSE, ResponseCode::BAD_CRC,
                      ResponseCode::SEND_ERROR, ResponseCode::REBOOT_PENDING}) {
        device.result = ResponseCodes{};
        grid.command(device, shed);
        device.result.responesCode = code;
        grid.command(device, normal);
        wake({99});
        device.result.responesCode = ResponseCode::APPLICATION_NAK;
        grid.command(device, replacement);
        wake({99}); // Rejection cannot restore an uncertain load.
    }
    for (auto code : {ResponseCode::NAK, ResponseCode::APPLICATION_NAK,
                      ResponseCode::MESSAGE_TYPE_UNSUPPORTED, ResponseCode::PAYLOAD_NOT_NEGOTIATED,
                      ResponseCode::PAYLOAD_TOO_LARGE}) {
        device.result = ResponseCodes{};
        grid.command(device, shed);
        device.result.responesCode = code;
        grid.command(device, replacement);
        device.result = ResponseCodes{};
        wake({1, 99});
    }
    for (int status : {-1, 0, 1, 4, 5, 6, 255}) {
        device.result = ResponseCodes{};
        grid.command(device, shed);
        device.result.hasIntermediateResponseCode = status >= 0;
        device.result.intermediateResponseCode = static_cast<unsigned char>(status);
        grid.command(device, advanced);
        if (status == 0) wake({12, 99});
        else if (status == 1 || status == 5) wake({1, 99});
        else wake({99});
    }
    device.result = ResponseCodes{};
    grid.command(device, replacement);
    wake({23, 99});
    device.result.responesCode = ResponseCode::TIMEOUT;
    wake({23, 99});
    wake({99}); // An uncertain refresh cannot be repeated on another Wake.
    device.result = ResponseCodes{};
    grid.command(device, shed);
    device.fail = true;
    try {
        grid.command(device, replacement);
        assert(false);
    } catch (const std::runtime_error&) {}
    device.fail = false;
    wake({99});
    grid.command(device, normal);
    wake({99});
}

static void checkGridRefresh()
{
    struct Device : TemperatureDevice {
        std::future<ResponseCodes> basicShed(unsigned char code) override { return reply(code); }
        std::future<ResponseCodes> basicEndShed(unsigned char) override { return reply(-3); }
        std::future<ResponseCodes> basicPresentRelativePrice(unsigned char code) override { return reply(code); }
    } device;
    GridRefresh grid;
    GridRefresh::Clock::time_point deadline;
    assert(!grid.paused());
    grid.signal(true);
    assert(grid.paused());
    grid.signal(false);
    assert(grid.wait(deadline) && grid.current(deadline));
    assert(!grid.current(GridRefresh::Clock::now()));
    grid.command(device, {'s', 0, 0, 0, false, 0});
    grid.setPrice(device, {true, false, 12, 0, 0});
    auto report = [](const char*, unsigned, const ResponseCodes& r) { assert(r.responesCode == ResponseCode::OK); };
    grid.replay(device, deadline, report);
    assert((device.requests == std::vector<int>{0, 12, 0, 12}));
    grid.signal(true);
    grid.replay(device, deadline, report);
    assert(device.requests.size() == 4);
    grid.command(device, {'e', 0, 0, 0, false, 0});
    grid.signal(false);
    assert(grid.wait(deadline));
    grid.signal(false);
    assert(!grid.current(deadline) && grid.wait(deadline));
    grid.replay(device, deadline, report);
    assert((device.requests == std::vector<int>{0, 12, 0, 12, -3, 12}));
    grid.stop();
    assert(!grid.wait(deadline));
    GridRefresh::Load shed{'s', 10, 0, 0, false, 0};
    assert(shed.remaining(38).argument == 9 && !shed.remaining(200).command);
    GridRefresh::Load advanced{'a', 3, 10, 3, true, 80};
    assert(advanced.remaining(61).argument == 1 && !advanced.remaining(180).command);
    GridRefresh::Price rates{true, true, 10, 20, 10};
    assert(rates.remaining(38).duration == 9);
    assert(!rates.remaining(200).grouped && rates.remaining(200).present == 20);
}

static void checkTemperatureReadbacks()
{
    using Seconds = std::chrono::seconds;
    const auto start = TemperatureCheck::Clock::time_point{};
    TemperatureCheck job(start, "", "");
    TemperatureReadbacks plan;
    ResponseCodes accepted{};
    accepted.responesCode = ResponseCode::OK;
    auto failed = accepted;
    failed.responesCode = ResponseCode::APPLICATION_NAK;
    plan.command(failed, 's', 10, "failed", start);
    plan.command(accepted, 'o', 1, "heartbeat", start);
    assert(!plan.take(job, start + Seconds(600)));
    plan.command(accepted, 's', 10, "shed1", start);
    assert(!plan.take(job, start + Seconds(29)));
    assert(plan.take(job, start + Seconds(30)) && job.eventId == "shed1" && job.source == "post_command");
    assert(!plan.take(job, start + Seconds(229)));
    assert(plan.take(job, start + Seconds(230)) && job.source == "event_expiration");
    assert(!plan.take(job, start + Seconds(600)));
    plan.command(accepted, 'c', 10, "peak", start);
    plan.command(accepted, 'e', 0, "normal", start + Seconds(90));
    assert(!plan.take(job, start + Seconds(119)));
    assert(plan.take(job, start + Seconds(120)) && job.eventId == "normal" && job.source == "post_run_normal");
    assert(!plan.take(job, start + Seconds(600)));
    // Replacing one offset leaves other targets in insertion order at equal deadlines.
    auto configured = accepted;
    configured.hasIntermediateResponseCode = true;
    TemperatureCheck offset(start, "configuration", "old");
    offset.offset = 4;
    offset.target = SHED;
    plan.configuration(configured, offset);
    offset.target = CPP;
    offset.eventId = "independent";
    plan.configuration(configured, offset);
    offset.target = SHED;
    offset.eventId = "replacement";
    plan.configuration(configured, offset);
    plan.command(accepted, 's', 0, "load", start);
    for (const auto* id : {"independent", "replacement", "load"})
        assert(plan.take(job, start + Seconds(30)) && job.eventId == id);
    assert(!plan.take(job, start + Seconds(600)));
    assert(TemperatureReadbacks::durationSeconds('s', 0) == 0);
    assert(TemperatureReadbacks::durationSeconds('l', 255) == 0);
    assert(TemperatureReadbacks::durationSeconds('g', 254) == 129032);
    assert(TemperatureReadbacks::durationSeconds('a', 0xffff) == 0);
    assert(TemperatureReadbacks::durationSeconds('a', 60) == 3600);
    assert(TemperatureReadbacks::durationSeconds('y', 60) == 3600);

    setenv("CTA_EVENT_LOG_PATH", "temperature_checks.csv", 1);
    setenv("CTA_DEVICE_INFO_LOG_PATH", "temperature_info.csv", 1);
    for (int capability : {-1, 0, 1})
    {
        TemperatureDevice dev;
        UCMImpl ucm;
        if (capability >= 0)
        {
            cea2045DeviceInfoResponse info{};
            info.length = htobe16(53);
            info.capability[3] = capability ? 8 : 0;
            ucm.processDeviceInfoResponse(&info);
        }
        TemperatureReadbacks reads;
        reads.baseline(dev, ucm);
        std::vector<int> expected{-2};
        if (capability != 0) expected.push_back(-1);
        if (capability == 1) expected.insert(expected.end(), {SHED, CPP});
        assert(dev.requests == expected);
        dev.requests.clear();
        reads.pair(dev, job);
        assert(dev.requests == (capability == 0 ? std::vector<int>{-2} : std::vector<int>{-2, -1}));
        ucm.invalidateCapabilities();
        dev.requests.clear();
        reads.pair(dev, job);
        assert(dev.requests == std::vector<int>{-2});
        dev.requests.clear();
        TemperatureReadbacks().pair(dev, job);
        assert(dev.requests == (std::vector<int>{-2, -1}));
        dev.requests.clear();
        reads.rediscovered(ucm); // Legacy peer without Device Information.
        reads.runDue(dev);
        assert(dev.requests == (std::vector<int>{-2, -1}));
        for (int bit : {0, 8, 0}) {
            dev.requests.clear();
            ucm.invalidateCapabilities();
            cea2045DeviceInfoResponse refreshed{};
            refreshed.length = htobe16(15);
            refreshed.capability[3] = bit;
            ucm.processDeviceInfoResponse(&refreshed);
            reads.pair(dev, job);
            assert(dev.requests == (bit ? std::vector<int>{-2, -1} : std::vector<int>{-2}));
        }
    }
    TemperatureDevice dev;
    TemperatureCheck verify(start, "post_command", "offset1");
    verify.offset = 4;
    verify.units = 0;
    verify.target = SHED;
    accepted.hasIntermediateResponseCode = true;
    plan.configuration(accepted, verify);
    assert(plan.take(job, start + Seconds(30)));
    plan.pair(dev, job);
    assert(dev.requests == std::vector<int>({-2, SHED}));
    std::ifstream file("temperature_checks.csv");
    std::ostringstream text;
    text << file.rdbuf();
    assert(text.str().find("offset1,query_completed,outbound,get_temperature_offset,success,1,post_command") != std::string::npos);
    assert(text.str().find("verification=match") != std::string::npos);
    dev.rejectOffset = true;
    job.target = -1;
    plan.pair(dev, job);
    dev.requests.clear();
    plan.pair(dev, job);
    assert(dev.requests == std::vector<int>{-2});
}

static void checkEfficiencyLevel()
{
    setenv("CTA_EVENT_LOG_PATH", "efficiency_events.csv", 1);
    setenv("CTA_RAW_MESSAGE_LOG_PATH", "efficiency_raw.csv", 1);
    setenv("CTA_DEVICE_INFO_LOG_PATH", "efficiency_device.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto exchangeFrames = [&](std::future<ResponseCodes> result, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            auto frame = makeFrame(8, 2, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        device.processNextRequest();
        assert(port.sent.size() == 1 + replies.size());
        for (size_t i = 1; i < port.sent.size(); ++i)
            assert(port.sent[i] == Bytes({6, 0}));
        return result.get();
    };
    const auto blocked = [&](ResponseCode code) {
        port.sent.clear();
        auto get = device.intermediateGetSgdEfficiencyLevel();
        device.processNextRequest();
        assert(get.get().responesCode == code);
        auto set = device.intermediateSetSgdEfficiencyLevel(5);
        device.processNextRequest();
        assert(set.get().responesCode == code && port.sent.empty());
    };
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    Bytes info(15, 0);
    info[0] = 1;
    info[1] = 0x81;
    info[14] = 0xFF; // Lower capability bits alone must not enable this command.
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    blocked(ResponseCode::CAPABILITY_UNSUPPORTED);
    info[13] = 1;
    exchangeFrames(device.intermediateGetDeviceInformation(), {info});
    const Bytes success{1, 0x82, 0};
    const Bytes level{1, 0x82, 0, 9};
    const Bytes temperature{3, 0x84, 1};
    for (unsigned char value = 0; value <= 10; ++value)
    {
        const auto get = exchangeFrames(device.intermediateGetSgdEfficiencyLevel(), {{1, 0x82, 0, value}});
        assert(get.responesCode == ResponseCode::OK && get.efficiencyLevel == value);
        assert(port.sent.front() == makeFrame(8, 2, {1, 2}));
        const auto set = exchangeFrames(device.intermediateSetSgdEfficiencyLevel(value), {success});
        assert(set.responesCode == ResponseCode::OK && set.hasIntermediateResponseCode);
        assert(set.intermediateResponseCode == 0 && set.efficiencyLevel == -1);
        assert(port.sent.front() == makeFrame(8, 2, {1, 2, value}));
    }
    bool rejected = false;
    try { device.intermediateSetSgdEfficiencyLevel(11); }
    catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    const auto readOnly = exchangeFrames(device.intermediateSetSgdEfficiencyLevel(2), {level, {1, 0x82, 1}});
    assert(readOnly.intermediateResponseCode == 1 && readOnly.efficiencyLevel == -1);
    const auto read = exchangeFrames(device.intermediateGetSgdEfficiencyLevel(), {temperature, success, level});
    assert(read.efficiencyLevel == 9);
    const auto other = exchangeFrames(device.intermediateGetPresentTemperature(), {level, temperature});
    assert(other.intermediateResponseCode == 1);
    for (const Bytes& bad : {success, Bytes{1, 0x82}, Bytes{1, 0x82, 0, 11}, Bytes{1, 0x82, 0, 2, 0}})
    {
        const auto result = exchangeFrames(device.intermediateGetSgdEfficiencyLevel(), {bad});
        assert(result.responesCode == ResponseCode::INVALID_RESPONSE && result.efficiencyLevel == -1);
    }
    const auto error = exchangeFrames(device.intermediateGetSgdEfficiencyLevel(), {{1, 0x82, 5}});
    assert(error.intermediateResponseCode == 5 && error.efficiencyLevel == -1);
    info.resize(3);
    assert(exchangeFrames(device.intermediateGetDeviceInformation(), {info}).responesCode ==
           ResponseCode::INVALID_RESPONSE);
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    std::ifstream raw("efficiency_raw.csv");
    std::ostringstream contents;
    contents << raw.rdbuf();
    assert(contents.str().find("sgd_efficiency_level_reply,4,01 82 00 09") != std::string::npos);
    unsetenv("CTA_RAW_MESSAGE_LOG_PATH");
}

static void checkTier()
{
    TierValues tier;
    for (const auto input : {"", "7", "254", "-1", "1 -1", "0 4294967296", "2 0 7", "3 1 2 0", "1.5"})
        assert(!parseTierInput(input, tier));
    assert(parseTierInput("255", tier));
    setenv("CTA_EVENT_LOG_PATH", "tier_events.csv", 1);
    setenv("CTA_RAW_MESSAGE_LOG_PATH", "tier_raw.csv", 1);
    setenv("CTA_DEVICE_INFO_LOG_PATH", "tier_device.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    auto blocked = [&](ResponseCode expected) {
        port.sent.clear();
        auto get = device.intermediateGetTier();
        device.processNextRequest();
        assert(get.get().responesCode == expected);
        auto set = device.intermediateSetTier(tier);
        device.processNextRequest();
        assert(set.get().responesCode == expected && port.sent.empty());
    };
    auto run = [&](std::future<ResponseCodes> result, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(8, 2, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        device.processNextRequest();
        assert(port.sent.size() == 1 + replies.size());
        for (size_t i = 1; i < port.sent.size(); ++i) assert(port.sent[i] == Bytes({6, 0}));
        return result.get();
    };
    blocked(ResponseCode::CAPABILITY_UNKNOWN);
    Bytes info(15, 0);
    info[0] = 1;
    info[1] = 0x81;
    info[13] = 1;
    run(device.intermediateGetDeviceInformation(), {info});
    blocked(ResponseCode::CAPABILITY_UNSUPPORTED);
    info[14] = 2;
    run(device.intermediateGetDeviceInformation(), {info});
    const Bytes success{3, 0x81, 0};
    const Bytes full{3, 0x81, 0, 6, 0xFF, 0xFF, 0xFF, 0xFF, 255};
    const Bytes temp{3, 0x84, 1};
    auto set = run(device.intermediateSetTier(tier), {success});
    assert(set.responesCode == ResponseCode::OK && set.intermediateResponseCode == 0);
    assert(port.sent.front() == makeFrame(8, 2, {3, 1, 0, 255}));
    assert(parseTierInput("0 16909060", tier));
    run(device.intermediateSetTier(tier), {success});
    assert(port.sent.front() == makeFrame(8, 2, {3, 1, 0, 0, 1, 2, 3, 4}));
    assert(parseTierInput("6 4294967295 255", tier));
    auto rejected = run(device.intermediateSetTier(tier), {full, temp, {3, 0x81, 2}});
    assert(port.sent.front() == makeFrame(8, 2, {3, 1, 0, 6, 255, 255, 255, 255, 0, 255}));
    assert(rejected.hasIntermediateResponseCode && rejected.intermediateResponseCode == 2);
    const auto read = run(device.intermediateGetTier(), {success, temp, full});
    assert(port.sent.front() == makeFrame(8, 2, {3, 1}));
    assert(read.tier.current == 6 && read.tier.expiration == 4294967295LL && read.tier.next == 255);
    const auto noTier = run(device.intermediateGetTier(), {{3, 0x81, 0, 255}});
    assert(noTier.tier.current == 255 && noTier.tier.expiration == -1 && noTier.tier.next == -1);
    const auto zero = run(device.intermediateGetTier(), {{3, 0x81, 0, 0, 0, 0, 0, 0}});
    assert(zero.tier.current == 0 && zero.tier.expiration == 0 && zero.tier.next == -1);
    assert(run(device.intermediateGetPresentTemperature(), {full, temp}).intermediateResponseCode == 1);
    assert(run(device.intermediateGetTier(), {{3, 0x81, 1}}).intermediateResponseCode == 1);
    for (const Bytes& bad : {success, Bytes{3, 0x81}, Bytes{3, 0x81, 0, 7}, Bytes{3, 0x81, 0, 1, 2},
            Bytes{3, 0x81, 0, 1, 0, 0, 0, 1, 8}, Bytes{3, 0x81, 0, 0, 0, 0, 0, 0, 0, 0}})
        assert(run(device.intermediateGetTier(), {bad}).responesCode == ResponseCode::INVALID_RESPONSE);
    std::ifstream raw("tier_raw.csv");
    std::ostringstream contents;
    contents << raw.rdbuf();
    assert(contents.str().find("get_set_tier_reply,4,03 81 00 FF") != std::string::npos);
    unsetenv("CTA_RAW_MESSAGE_LOG_PATH");
}

static void checkUserPreferences()
{
    UserPreference input;
    assert(parsePreferenceInput("0", false, input) && input.type == 0 && input.level == -1);
    assert(!parsePreferenceInput("1 0", false, input));
    assert(parsePreferenceInput("1 10", true, input) && input.level == 10);
    assert(parsePreferenceInput("255 255", true, input) && input.level == 255);
    for (const char* bad : {"", "0", "0+1", "0 11", "1 255", "2 0", "127 2", "256 1",
                             "128 256", "0 -1", "0 1 2", "0 1.5"})
        assert(!parsePreferenceInput(bad, true, input));
    for (unsigned type = 0; type <= 255; ++type)
        for (unsigned level = 0; level <= 255; ++level)
            assert(UserPreference::valid(type, level) == ((type < 2 && level <= 10) || type >= 128));

    setenv("CTA_EVENT_LOG_PATH", "preference_events.csv", 1);
    setenv("CTA_RAW_MESSAGE_LOG_PATH", "preference_raw.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    const auto run = [&](std::future<ResponseCodes> result, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(8, 2, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        device.processNextRequest();
        assert(port.sent.size() == 1 + replies.size());
        for (size_t i = 1; i < port.sent.size(); ++i) assert(port.sent[i] == Bytes({6, 0}));
        return result.get();
    };
    const Bytes demand{11, 128, 0, 0};
    const Bytes energy{11, 128, 1, 10};
    const Bytes changed{11, 129, 1, 8};
    const Bytes activation{10, 128, 1, 1};
    const Bytes temp{3, 0x84, 1};
    auto get = run(device.intermediateGetUserPreferenceLevel(1), {changed, demand, activation, temp, energy});
    assert(port.sent.front() == makeFrame(8, 2, {11, 0, 1}));
    assert(get.responesCode == ResponseCode::OK && !get.hasIntermediateResponseCode);
    assert(get.preference.type == 1 && get.preference.level == 10);
    auto set = run(device.intermediateSetUserPreferenceLevel(1, 9), {energy, {11, 129, 0, 9}, changed});
    assert(port.sent.front() == makeFrame(8, 2, {11, 1, 1, 9}));
    assert(set.responesCode == ResponseCode::OK && !set.hasIntermediateResponseCode);
    assert(set.preference.type == 1 && set.preference.level == 8);
    assert(run(device.intermediateGetUserPreferenceLevel(0), {demand}).preference.level == 0);
    assert(run(device.intermediateSetUserPreferenceLevel(128, 255), {{11, 129, 128, 255}}).preference.level == 255);
    assert(port.sent.front() == makeFrame(8, 2, {11, 1, 128, 255}));
    assert(run(device.intermediateGetPresentTemperature(), {energy, temp}).intermediateResponseCode == 1);
    assert(run(device.intermediateGetUserPreferenceLevel(0), {energy}).responesCode == ResponseCode::TIMEOUT);
    for (const Bytes& bad : {Bytes{11,128}, Bytes{11,128,0}, Bytes{11,128,0,11}, Bytes{11,128,0,1,0}})
        assert(run(device.intermediateGetUserPreferenceLevel(0), {bad}).responesCode == ResponseCode::INVALID_RESPONSE);
    assert(run(device.intermediateSetUserPreferenceLevel(1, 8), {{11,129,1,11}}).responesCode == ResponseCode::INVALID_RESPONSE);
    bool rejected = false;
    try { device.intermediateSetUserPreferenceLevel(1, 11); }
    catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    rejected = false;
    try { device.intermediateGetUserPreferenceLevel(127); }
    catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    std::ifstream raw("preference_raw.csv");
    std::ostringstream contents;
    contents << raw.rdbuf();
    assert(contents.str().find("get_user_preference_level_reply,4,0B 80 01 0A") != std::string::npos);
    assert(contents.str().find("set_user_preference_level_reply,4,0B 81 01 08") != std::string::npos);
    unsetenv("CTA_RAW_MESSAGE_LOG_PATH");
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkActivationStatus()
{
    ActivationInput input;
    assert(parseActivationInput("0", false, input) && input.index == 0);
    assert(parseActivationInput("128 255 key", true, input) && input.keyed);
    assert(parseActivationInput("0 0", true, input) && !input.keyed);
    for (const char* bad : {"", "0", "0 2", "127 1", "256 1", "0 1key", "0 1 secret", "0 -1"})
        assert(!parseActivationInput(bad, true, input));
    Bytes key;
    assert(!readActivationKey(nullptr, key));
    const Bytes sample{0xDA, 0xAD, 0, 0xBE, 0xEF};
    {
        std::ofstream file("test_key.bin", std::ios::binary);
        file.write(reinterpret_cast<const char*>(sample.data()), sample.size());
    }
    assert(readActivationKey("test_key.bin", key) && sample == key);

    setenv("CTA_EVENT_LOG_PATH", "activation_events.csv", 1);
    setenv("CTA_RAW_MESSAGE_LOG_PATH", "activation_raw.csv", 1);
    RecordingPort port({}, false);
    LinkLayerCommImpl link(&port);
    UCMImpl ucm;
    ProcessMessageUCM processor(&ucm);
    CEA2045DeviceUCM device(&link, &processor);
    negotiatePayload(device, port);
    auto run = [&](std::future<ResponseCodes> result, std::initializer_list<Bytes> replies) {
        port.sent.clear();
        port.replyOnSend = {6, 0};
        for (const auto& payload : replies)
        {
            const auto frame = makeFrame(8, 2, payload);
            port.replyOnSend.insert(port.replyOnSend.end(), frame.begin(), frame.end());
        }
        device.processNextRequest();
        assert(port.sent.size() == 1 + replies.size());
        for (size_t i = 1; i < port.sent.size(); ++i) assert(port.sent[i] == Bytes({6, 0}));
        return result.get();
    };
    const Bytes inactive{10, 128, 0, 0};
    const Bytes activated{10, 129, 0, 0};
    const Bytes vendor{10, 128, 128, 255};
    const Bytes temp{3, 0x84, 1};
    auto get = run(device.intermediateGetActivationStatus(0), {activated, vendor, temp, inactive});
    assert(port.sent.front() == makeFrame(8, 2, {10, 0, 0}));
    assert(get.responesCode == ResponseCode::OK && !get.hasIntermediateResponseCode);
    assert(get.activation.index == 0 && get.activation.status == 0 && get.activation.response == -1);
    auto set = run(device.intermediateSetActivationStatus(0, 1, key), {inactive, {10, 129, 128, 4}, activated});
    assert(port.sent.front() == makeFrame(8, 2, {10, 1, 0, 1, 0xDA, 0xAD, 0, 0xBE, 0xEF}));
    assert(set.activation.response == 0 && !set.hasIntermediateResponseCode);
    for (unsigned char code = 0; code <= 7; ++code)
    {
        const unsigned char status = code < 4 ? 1 : 0;
        auto reply = run(device.intermediateSetActivationStatus(0, status), {{10, 129, 0, code}});
        assert(port.sent.front() == makeFrame(8, 2, {10, 1, 0, status}));
        assert(reply.activation.response == code && reply.activation.valid());
        assert(reply.activation.status == -1 && !reply.hasIntermediateResponseCode);
    }
    assert(run(device.intermediateGetActivationStatus(128), {vendor}).activation.status == 255);
    auto custom = run(device.intermediateSetActivationStatus(255, 128, Bytes(32, 7)), {{10, 129, 255, 128}});
    assert(custom.activation.response == 128 && port.sent.front().size() == 42);
    assert(run(device.intermediateGetPresentTemperature(), {inactive, temp}).intermediateResponseCode == 1);
    assert(run(device.intermediateGetActivationStatus(0), {vendor}).responesCode == ResponseCode::TIMEOUT);
    for (const Bytes& bad : {Bytes{10,128}, Bytes{10,128,0}, Bytes{10,128,0,2}, Bytes{10,128,0,1,1}})
        assert(run(device.intermediateGetActivationStatus(0), {bad}).responesCode == ResponseCode::INVALID_RESPONSE);
    assert(run(device.intermediateSetActivationStatus(0, 0), {{10,129,0,8}}).responesCode == ResponseCode::INVALID_RESPONSE);
    bool rejected = false;
    try { device.intermediateSetActivationStatus(0, 1, Bytes(33, 3)); }
    catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    const auto keyed = makeFrame(8, 2, {10, 1, 0, 1, 0xDA, 0xAD, 0, 0xBE, 0xEF});
    SerialFrameLog::transmitted(keyed.data(), keyed.size(), 11);
    std::ifstream events("activation_events.csv");
    std::ostringstream text;
    text << events.rdbuf();
    assert(text.str().find("temporary_lockout") != std::string::npos);
    assert(text.str().find("deactivation_accepted") != std::string::npos);
    unsetenv("CTA_RAW_MESSAGE_LOG_PATH");
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
}

static void checkSensitiveFrameLog()
{
    setenv("CTA_SERIAL_FRAME_LOG_PATH", "sensitive_frames.csv", 1);
    assert(SerialFrameLog::start());
    const std::vector<Bytes> unsupported{{0x15, 0x06}};
    const auto publicFrame = makeFrame(8, 1, {OPER_STATE_RESP, 1});
    const auto boundary = [&] { SerialFrameLog::received(publicFrame.data(), publicFrame.size()); };
    const auto testPrivate = [&](const Bytes& frame) {
        assert(receive(frame) == unsupported);
        const auto original = frame;
        SerialFrameLog::transmitted(frame.data(), frame.size(), frame.size());
        SerialFrameLog::transmitted(frame.data(), frame.size(), frame.size() - 3);
        SerialFrameLog::received(frame.data(), frame.size() - 3, "incomplete");
        assert(frame == original);
        boundary();
        auto bad = frame;
        bad.back() ^= 1;
        SerialFrameLog::received(bad.data(), bad.size(), "bad_checksum");
        boundary();
        bad[2] = 0x20;
        SerialFrameLog::received(bad.data(), bad.size(), "invalid_length");
        const Bytes fragment{0xDE, 0xAD, 0xBE, 0xEF};
        SerialFrameLog::received(fragment.data(), fragment.size(), "discarded");
        SerialFrameLog::received(fragment.data(), fragment.size(), "incomplete");
        boundary();
    };
    for (unsigned char opcode = 1; opcode <= 3; ++opcode)
        for (unsigned char scope = 0; scope <= 1; ++scope)
            testPrivate(makeFrame(8, 4, {opcode, scope, 0xDE, 0xAD, 0xBE, 0xEF}));
    for (unsigned char protocol = 1; protocol <= 12; ++protocol)
    {
        assert(receive(makeFrame(9, protocol, {})) == unsupported);
        testPrivate(makeFrame(9, protocol, {0xDE, 0xAD, 0xBE, 0xEF}));
    }
    testPrivate(makeFrame(9, 0xFE, {0xDE, 0xAD, 0xBE, 0xEF}));
    testPrivate(makeFrame(8, 4, {0xFE, 0xDE, 0xAD, 0xBE, 0xEF}));
    testPrivate(makeFrame(8, 4, {4, 0, 0xDE, 0xAD, 0xBE, 0xEF}));
    for (unsigned char opcode = 4; opcode <= 8; ++opcode)
        assert(receive(makeFrame(8, 4, {opcode, 0})) == unsupported);
    SerialFrameLog::stop();
    unsetenv("CTA_SERIAL_FRAME_LOG_PATH");

    std::ifstream input("sensitive_frames.csv");
    std::string line;
    assert(std::getline(input, line));
    int pass = 0, credentials = 0, publicControls = 0, invalid = 0, partial = 0, discarded = 0;
    while (std::getline(input, line))
    {
        assert(std::count(line.begin(), line.end(), ',') == 16);
        std::istringstream stream(line);
        std::vector<std::string> cells;
        std::string cell;
        while (std::getline(stream, cell, ',')) cells.push_back(cell);
        assert(cells.size() == 17);
        const auto& type = cells[3];
        const auto& status = cells[14];
        if (type == "basic" || type == "nak" || cells[6] == "0")
        {
            assert(cells[16] == "false");
            continue;
        }
        if (type == "commissioning" && cells[6] == "2")
        {
            assert(cells[16] == "false" && cells[9] == cells[7] + " 00");
            ++publicControls;
            continue;
        }
        assert(cells[16] == "true");
        for (int i : {7, 8, 9, 10, 13})
            assert(cells[i].find("DE") == std::string::npos && cells[i].find("AD") == std::string::npos);
        if (type == "pass_through")
        {
            assert(cells[7].empty() && cells[8].empty());
            assert(cells[9].find("XX XX XX") == 0);
            if (status == "complete") ++pass;
        }
        if (status == "complete" || status == "bad_checksum")
        {
            assert(cells[10] == "XX XX");
            assert(cells[11] == (status == "complete" ? "true" : "false"));
            if (status == "bad_checksum") ++invalid;
            if (type == "commissioning" && cells[7] <= "03" && status == "complete")
            {
                assert(cells[9] == cells[7] + " " + cells[8] + " XX XX XX XX");
                ++credentials;
            }
        }
        if (status == "short_write") ++partial;
        if (status == "discarded") { assert(cells[13] == "XX XX XX XX"); ++discarded; }
    }
    assert(pass == 26 && credentials == 12 && publicControls == 5);
    assert(invalid == 21 && partial == 21 && discarded == 21);
}

static void checkMalformedLinkAck()
{
    RecordingPort port({6, 1}, false);
    LinkLayerCommImpl link(&port);
    ProcessMessageMock processor;
    CEA2045DeviceUCM device(&link, &processor);
    ReceiveBuffer buffer(MAX_PAYLOAD_BYTES + 6);
    device.recvOne(buffer);
    assert(processor.ackNakCount == 0 && port.sent.empty() && buffer.getNumBytes() == 0);

    port.replyOnSend = {6, 0xFF};
    auto shed = device.basicShed(0);
    device.processNextRequest();
    assert(shed.get().responesCode == ResponseCode::NO_ACK_RECEIVED);
    assert(processor.ackNakCount == 0 && port.sent.size() == 1);

    port.replyOnSend = {6, 1, 6, 0};
    auto probe = device.querySuportDataLinkMessages();
    device.processNextRequest();
    assert(probe.get().responesCode == ResponseCode::OK);
    assert(processor.ackNakCount == 1);

    port.replyOnSend = {6, 1, 0x15, 3};
    auto rejected = device.basicShed(0);
    device.processNextRequest();
    const auto result = rejected.get();
    assert(result.responesCode == ResponseCode::NAK && result.nak == LinkLayerNakCode::CHECKSUM_ERROR);
    assert(processor.ackNakCount == 2 && port.sent.size() == 3);
}

static void checkFrameLog()
{
    setenv("CTA_EVENT_LOG_PATH", "basic_events.csv", 1);
    setenv("CTA_SERIAL_FRAME_LOG_PATH", "missing_directory/frames.csv", 1);
    static bool notified = false;
    assert(!SerialFrameLog::start([](const char* reason, unsigned long long sequence) {
        notified = std::string(reason) == "open_failed" && sequence == 0;
    }));
    assert(notified);
    unsetenv("CTA_SERIAL_FRAME_LOG_PATH");
    assert(SerialFrameLog::start());
    checkMalformedLinkAck();
    checkCorruptFrameRecovery();
    checkFrameDuration();
    checkActivationStatus();
    checkSerialFrameRecovery();
    checkMessageTypeProbes();
    receive(makeFrame(8, 1, {CUST_OVERRIDE, 1}), true);
    Bytes info(53, 0xBC);
    info[0] = 1;
    info[1] = 0x81;
    info[2] = 0;
    const auto frame = makeFrame(8, 2, info);
    SerialFrameLog::received(frame.data(), frame.size());
    SerialFrameLog::received(frame.data(), 40, "incomplete");
    SerialFrameLog::transmitted(frame.data(), frame.size(), -1);
    const Bytes damaged{8, 2, 0x10, 1};
    SerialFrameLog::received(damaged.data(), damaged.size(), "invalid_length");
    const Bytes nak{0x15, 2};
    SerialFrameLog::transmitted(nak.data(), 2, 2);
    SerialFrameLog::received(frame.data() + 7, 20, "discarded");
    SerialFrameLog::stop();

    std::ifstream input("cta_serial_frames.csv");
    std::string line;
    assert(std::getline(input, line) && line.find("sequence_number") != std::string::npos);
    unsigned sequence = 0;
    std::string rows;
    while (std::getline(input, line)) {
        assert(std::count(line.begin(), line.end(), ',') == 16);
        const auto start = line.find(',') + 1;
        assert(std::stoul(line.substr(start)) == ++sequence);
        rows += line + "\n";
    }
    for (const char* token : {",RX,ack,", ",TX,ack,", ",RX,nak,", ",TX,nak,",
        ",TX,data_link,08,03,0,", ",08 03 00 00 76 D3,complete,6,false",
        ",false,8,", ",bad_checksum,", ",invalid_length,", ",discarded,", ",06 FF,invalid_ack,",
        ",3,08 01 00,incomplete,", ",short_write,8,", ",write_error,59,",
        "01 81 00 XX XX", ",incomplete,,true", ",discarded,,true"})
        assert(rows.find(token) != std::string::npos);
    assert(rows.find("BC BC") == std::string::npos);
    assert(rows.find("DA AD") == std::string::npos);
    assert(rows.find("0A 01 00 01 XX XX XX XX XX,XX XX,true,15,") != std::string::npos);
    assert(rows.find("0A 01 00 01 XX XX XX,short_write,15,true") != std::string::npos);
}

int main()
{
    checkChecksumAlignment();
    checkFailedRequestWrites();
    checkPeriodicReadRetries();
    checkApplicationTiming();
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
    checkReboot();
    checkGridRefresh();
    checkUncertainWakeLoad();
    checkPayloadLimits();
    checkIntermediateCorrelation();
    checkIntermediatePayloads();
    checkCommunicationHealth();
    checkSilenceReset();
    checkDefaultBaud();
    checkReceiverShutdown();
    checkSerialRecovery();
    checkRediscovery();
    checkCapabilityRefresh();
    checkCommodityDiscovery();
    checkCommodityReads();
    checkFrameLog();
    checkSensitiveFrameLog();
    checkPendingEvents();
    checkGridGuidance();
    checkPowerLevelRequest();
    checkRelativePrices();
    checkCapabilityBitmap();
    checkSimpleTimeSync();
    checkUtcTime();
    checkSetUtcTime();
    checkSetTemperatureOffset();
    checkAutonomousCycling();
    checkDiscoveryPolicy();
    checkAdvancedLoadUp();
    checkTemperatureReadbacks();
    checkEfficiencyLevel();
    checkTier();
    checkUserPreferences();
}
