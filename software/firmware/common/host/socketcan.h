// The robot bus of a board on the host: a raw SocketCAN socket (vcan0 or a
// real interface). Kept apart from the boards' logic, as common/can_frame.h
// and <linux/can.h> both define CAN_MAX_DLC.
#pragma once

#include <cstdint>
#include <string>

class SocketCan {
public:
    explicit SocketCan(const std::string &channel);  // throws std::runtime_error
    ~SocketCan();
    SocketCan(const SocketCan &) = delete;
    SocketCan &operator=(const SocketCan &) = delete;

    // Non-blocking: false when nothing waits (extended, remote and error
    // frames are skipped, never returned).
    bool receive(uint32_t &id, uint8_t &len, uint8_t data[8]);
    // Non-blocking: 0 when queued, -1 when the interface refused the frame.
    int send(uint32_t id, uint8_t len, const uint8_t data[8]);

private:
    int fd_ = -1;
};
