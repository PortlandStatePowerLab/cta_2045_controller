#include <cassert>
#include <chrono>
#include <sys/time.h>
#include <thread>
#include <cta2045/device/CEA2045DeviceUCM.h>
#include <cta2045/linklayer/LinkLayerCommImpl.h>
#include "unit/linklayer/ProcessMessageMock.h"

// Override only this Linux test executable's wall clock.
static int offsetSeconds = 0;
extern "C" int gettimeofday(timeval* tv, void*) noexcept
{
    timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) return -1;
    tv->tv_sec = ts.tv_sec + offsetSeconds;
    tv->tv_usec = ts.tv_nsec / 1000;
    return 0;
}

using namespace std::chrono;

struct ClockPort : ICommunicationPort {
    explicit ClockPort(int jump) : jump(jump) {}
    int jump;
    int reads = 0;
    int firstWait = 0;
    steady_clock::time_point sent;
    bool open() override { return true; }
    void close() override {}
    int send(const unsigned char*, int length) override {
        sent = steady_clock::now();
        return length;
    }
    int recv(unsigned char* bytes, int length, int waitMs) override {
        assert(length >= 1 && waitMs > 0 && waitMs <= 200);
        if (++reads == 1) {
            firstWait = waitMs;
            bytes[0] = 6;
            std::this_thread::sleep_for(milliseconds(10));
            offsetSeconds = jump;
        } else {
            assert(reads == 2 && waitMs < firstWait);
            bytes[0] = 0;
        }
        return 1;
    }
};

int main()
{
    for (int jump : {-3600, 3600}) {
        MSTimer timer(500);
        offsetSeconds = jump;
        assert(!timer.isExpired());
        offsetSeconds = 0;
        ClockPort port(jump);
        LinkLayerCommImpl link(&port);
        ProcessMessageMock processor;
        CEA2045DeviceUCM device(&link, &processor);
        auto probe = device.querySuportDataLinkMessages();
        device.processNextRequest();
        assert(probe.get().responesCode == ResponseCode::OK && port.reads == 2);
        const unsigned char response[] = {8, 1};
        auto beforeResponse = steady_clock::now();
        link.sendResponse(response, sizeof(response));
        assert(port.sent - beforeResponse >= milliseconds(100));
        auto start = steady_clock::now();
        link.sendLinkLayerAck();
        assert(port.sent - start >= milliseconds(40));
        start = steady_clock::now();
        link.sendLinkLayerNak(LinkLayerNakCode::CHECKSUM_ERROR);
        assert(port.sent - start >= milliseconds(40));
        offsetSeconds = 0;
    }
}
