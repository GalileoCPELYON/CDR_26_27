#include "fake_mpu6050.h"

#include <algorithm>
#include <cmath>

namespace {
int16_t clamp16(double v)
{
    v = std::round(v);
    return static_cast<int16_t>(std::clamp(v, -32768.0, 32767.0));
}
void put(std::array<uint8_t, 128> &regs, uint8_t at, int16_t v)
{
    regs[at] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8);
    regs[at + 1] = static_cast<uint8_t>(static_cast<uint16_t>(v) & 0xFF);
}
}  // namespace

FakeMpu6050::FakeMpu6050(uint8_t address) : address_(address)
{
    bus_.write = &FakeMpu6050::write_cb;
    bus_.write_read = &FakeMpu6050::write_read_cb;
    bus_.delay_ms = &FakeMpu6050::delay_cb;
    bus_.ctx = this;
    reset();
}

void FakeMpu6050::reset()
{
    regs_.fill(0);
    regs_[0x6B] = 0x40;  // SLEEP after reset
}

void FakeMpu6050::refresh_measurements()
{
    static const double gyro_lsb[4] = {131.0, 65.5, 32.8, 16.4};
    static const double accel_lsb[4] = {16384.0, 8192.0, 4096.0, 2048.0};
    const double gl = gyro_lsb[(regs_[0x1B] >> 3) & 3];
    const double al = accel_lsb[(regs_[0x1C] >> 3) & 3];
    for (int i = 0; i < 3; i++) {
        put(regs_, static_cast<uint8_t>(0x3B + 2 * i), clamp16(accel_g[i] * al));
        put(regs_, static_cast<uint8_t>(0x43 + 2 * i), clamp16(gyro_dps[i] * gl));
    }
    put(regs_, 0x41, clamp16((temp_c - 36.53) * 340.0));
    regs_[0x75] = who_am_i;
}

int FakeMpu6050::write_cb(void *ctx, uint8_t addr, const uint8_t *data, size_t len)
{
    auto *self = static_cast<FakeMpu6050 *>(ctx);
    if (self->absent || addr != self->address_ || len == 0) {
        return -1;
    }
    uint8_t r = data[0];
    for (size_t i = 1; i < len; i++, r++) {
        const uint8_t v = data[i];
        self->writes_.emplace_back(r, v);
        if (r == 0x6B && (v & 0x80)) {
            self->reset();
            continue;
        }
        if (self->ignore_range_writes && (r == 0x1B || r == 0x1C)) {
            continue;
        }
        if (r != 0x75) {
            self->regs_[r & 0x7F] = v;
        }
    }
    return 0;
}

int FakeMpu6050::write_read_cb(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen)
{
    auto *self = static_cast<FakeMpu6050 *>(ctx);
    if (self->absent || addr != self->address_ || wlen != 1) {
        return -1;
    }
    if (self->fail_reads_after >= 0 && self->reads_ >= static_cast<uint32_t>(self->fail_reads_after)) {
        return -1;
    }
    self->reads_++;
    self->refresh_measurements();
    for (size_t i = 0; i < rlen; i++) {
        r[i] = self->regs_[(w[0] + i) & 0x7F];
    }
    return 0;
}

void FakeMpu6050::delay_cb(void *ctx, uint32_t ms)
{
    static_cast<FakeMpu6050 *>(ctx)->delayed_ms_ += ms;
}
