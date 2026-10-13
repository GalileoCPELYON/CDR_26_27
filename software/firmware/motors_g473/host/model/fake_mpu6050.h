// Register-level model of an MPU6050 behind an i2c_bus_t, so the driver is
// tested against the protocol (auto-increment, reset, full-scale ranges)
// rather than against mocked calls.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

extern "C" {
#include "core/i2c_bus.h"
}

class FakeMpu6050 {
public:
    explicit FakeMpu6050(uint8_t address = 0x68);

    const i2c_bus_t *bus() const { return &bus_; }

    // Physical state the sensor measures.
    std::array<double, 3> accel_g{0.0, 0.0, 1.0};
    std::array<double, 3> gyro_dps{0.0, 0.0, 0.0};
    double temp_c = 25.0;

    // Fault injection.
    uint8_t who_am_i = 0x68;
    bool absent = false;           // never acknowledges
    int fail_reads_after = -1;     // >= 0: reads fail once this many succeeded
    bool ignore_range_writes = false;

    uint8_t reg(uint8_t r) const { return regs_[r]; }
    uint32_t delayed_ms() const { return delayed_ms_; }
    uint32_t reads() const { return reads_; }
    const std::vector<std::pair<uint8_t, uint8_t>> &writes() const { return writes_; }

private:
    static int write_cb(void *ctx, uint8_t addr, const uint8_t *data, size_t len);
    static int write_read_cb(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen);
    static void delay_cb(void *ctx, uint32_t ms);
    void reset();
    void refresh_measurements();

    uint8_t address_;
    std::array<uint8_t, 128> regs_{};
    uint32_t delayed_ms_ = 0;
    uint32_t reads_ = 0;
    std::vector<std::pair<uint8_t, uint8_t>> writes_;
    i2c_bus_t bus_{};
};
