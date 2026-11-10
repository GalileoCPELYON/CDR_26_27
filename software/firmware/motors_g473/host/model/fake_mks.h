// Behavioural model of the private CAN bus with two MKS SERVO42D: it answers
// the commands the client sends (with the manual's frame layouts), ramps the
// speed with the acc parameter and integrates the shaft position.
#pragma once

#include <cstdint>
#include <deque>
#include <vector>

extern "C" {
#include "common/can_frame.h"
}

struct FakeServo {
    uint8_t address = 1;
    bool powered = true;       // false: never answers
    bool enabled = false;
    double rpm = 0.0;          // current shaft speed, signed (motor frame)
    double target_rpm = 0.0;
    uint8_t acc = 0;
    double turns = 0.0;        // integrated shaft position
    bool corrupt_checksum = false;
    uint32_t commands = 0;
};

class FakeMksBus {
public:
    FakeMksBus();
    const can_port_t *port() const { return &port_; }

    std::vector<FakeServo> servos;
    bool tx_full = false;                 // port refuses frames
    uint32_t reply_delay_ms = 1;          // bus + motor latency
    std::vector<can_frame_t> sent;        // everything the client sent

    // Advance the motors by dt and return the replies due by now_ms.
    std::vector<can_frame_t> step(uint32_t now_ms, double dt_s);

private:
    static int send_cb(void *ctx, const can_frame_t *f);
    void handle(const can_frame_t &f);

    struct Pending {
        uint32_t due_ms;
        can_frame_t frame;
    };
    std::deque<Pending> pending_;
    uint32_t now_ms_ = 0;
    can_port_t port_{};
};
