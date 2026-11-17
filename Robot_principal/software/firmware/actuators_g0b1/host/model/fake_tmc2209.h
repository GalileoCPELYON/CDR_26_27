// A TMC2209 on its single-wire UART, as the board sees it through 1 k: every
// byte the board sends comes back as its echo, then the answer to a read.
#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <vector>

class FakeTmc2209 {
public:
    // The bytes the board sent; the echo and any answer go to rx.
    void receive(const uint8_t *data, size_t len);
    // Lose the configuration, as a driver whose VM dropped: GSTAT reset.
    void power_cycle();

    std::deque<uint8_t> rx;          // bytes the board will read
    bool present = true;             // absent: the echo alone comes back
    bool corrupt_echo = false;
    std::map<uint8_t, uint32_t> regs;
    uint8_t ifcnt = 0;
    unsigned writes = 0;

private:
    std::vector<uint8_t> line_;
};
