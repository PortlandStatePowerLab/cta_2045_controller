#pragma once

namespace cea2045 {
namespace SerialFrameLog {
// Start before opening communication and stop after the serial worker has joined.
bool start();
void stop();
void received(const unsigned char* bytes, unsigned count, const char* status = "complete");
void transmitted(const unsigned char* bytes, int requested, int written);
}
}
