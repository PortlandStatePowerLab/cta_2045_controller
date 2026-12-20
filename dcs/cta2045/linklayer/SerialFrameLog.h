#pragma once

namespace cea2045 {
namespace SerialFrameLog {
// Start before opening communication and stop after the serial worker has joined.
using FailureHandler = void (*)(const char* reason, unsigned long long sequence);
bool start(FailureHandler onFailure = nullptr);
void stop();
void received(const unsigned char* bytes, unsigned count, const char* status = "complete");
void transmitted(const unsigned char* bytes, int requested, int written);
}
}
