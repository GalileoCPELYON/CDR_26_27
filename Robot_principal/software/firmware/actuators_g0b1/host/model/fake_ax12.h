// A Dynamixel AX-12A, protocol 1.0, on the board's half-duplex bus: it turns
// toward its goal at its moving speed and answers every packet with a status.
#pragma once

#include <cstdint>
#include <deque>
#include <vector>

class FakeAx12 {
public:
    void receive(const uint8_t *data, size_t len);
    void advance(double dt);  // seconds

    std::deque<uint8_t> rx;
    bool present = true;
    uint8_t id = 1;
    double position = 512.0;  // ticks
    uint16_t goal = 512;
    uint16_t speed = 0;       // 0: full speed
    bool torque = false;
    uint8_t error = 0;
    double blocked_at = -1.0; // an obstruction the horn cannot pass, ticks

private:
    void status(const std::vector<uint8_t> &params);
    std::vector<uint8_t> line_;
};
