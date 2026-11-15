// The simulated robot bus of a board in Gazebo (ADR-054, ADR-070): classic
// CAN frames as datagrams between two abstract Unix sockets named after the
// bus, "<bus>.board" for the board and "<bus>.pi" for galileo_hal_can
// (DatagramTransport). Each datagram is one struct can_frame of SocketCAN, 16
// bytes. Like vcan, the bus has no arbitration and no acknowledgement: a frame
// nobody listens to is lost. One bus per board, each named by the bringup.
// Linux only, as the abstract namespace is.
#pragma once

#include <string>

extern "C" {
#include "common/can_frame.h"
}

class DatagramBus {
public:
    // Binds the board's end of the bus; throws std::runtime_error if it cannot.
    explicit DatagramBus(const std::string &name);
    ~DatagramBus();
    DatagramBus(const DatagramBus &) = delete;
    DatagramBus &operator=(const DatagramBus &) = delete;

    // Non-blocking: false when no frame waits; malformed datagrams are skipped.
    bool receive(can_frame_t &frame);
    // Non-blocking: 0 when sent or lost for want of a listener, -1 when the
    // receiver's queue is full.
    int send(const can_frame_t &frame);

private:
    int fd_ = -1;
    std::string peer_;
};
