// Register-level model of the gripper's three VL53L4CD behind one i2c_bus_t
// (ADR-066), with their XSHUT lines: each boots at 0x29 when enabled, takes
// the address it is given, and ranges in continuous mode once started,
// a result every timing budget until the next interrupt clear. Whatever
// moves the robot sets what each one sees ahead.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>

extern "C" {
#include "core/i2c_bus.h"
}

class FakeVl53l4cd {
public:
    // What it sees ahead of its lens, NaN for nothing in range.
    double range_m = std::nan("");
    // Fault injection: never answers.
    bool absent = false;

    bool powered() const { return powered_; }
    uint8_t address() const { return address_; }
    void power(bool on);
    void step_ms();
    int write(const uint8_t *data, size_t len);
    int read(uint16_t reg, uint8_t *data, size_t len);

private:
    void schedule();
    void measure();

    bool powered_ = false;
    uint8_t address_ = 0x29;
    bool ranging_ = false;
    bool ready_ = false;
    uint32_t until_ready_ = 0;
    std::array<uint8_t, 0x200> regs_{};
};

class FakeTofBus {
public:
    static constexpr unsigned kRows = 3;
    FakeTofBus();

    const i2c_bus_t *bus() const { return &bus_; }
    std::array<FakeVl53l4cd, kRows> sensors;

    void enable(unsigned row, bool on);
    void step_ms();               // one millisecond of the sensors' clock

private:
    static int write_cb(void *ctx, uint8_t addr, const uint8_t *data, size_t len);
    static int write_read_cb(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen);
    static void delay_cb(void *ctx, uint32_t ms);
    FakeVl53l4cd *at(uint8_t addr);

    i2c_bus_t bus_{};
};
