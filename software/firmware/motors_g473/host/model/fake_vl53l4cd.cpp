#include "fake_vl53l4cd.h"

#include <algorithm>

namespace {
// Registers the driver reads or the sensor drives.
constexpr uint16_t kAddress = 0x0001;
constexpr uint16_t kOscFrequency = 0x0006;
constexpr uint16_t kMuxCtrl = 0x0030;
constexpr uint16_t kTioStatus = 0x0031;
constexpr uint16_t kInterruptClear = 0x0086;
constexpr uint16_t kSystemStart = 0x0087;
constexpr uint16_t kRangeStatus = 0x0089;
constexpr uint16_t kSpadNb = 0x008C;
constexpr uint16_t kDistance = 0x0096;
constexpr uint16_t kSystemStatus = 0x00E5;
constexpr uint16_t kModelId = 0x010F;
// A measurement every 10 ms, the gripper's timing budget.
constexpr uint32_t kBudgetMs = 10;
// Range status registers: 9 reads as valid once mapped, 6 as no target.
constexpr uint8_t kRawValid = 9;
constexpr uint8_t kRawNoTarget = 6;
constexpr double kRangeMax = 1.3;
}  // namespace

void FakeVl53l4cd::power(bool on)
{
    if (on == powered_) {
        return;
    }
    powered_ = on;
    // Out of its shutdown it forgot everything: default address, booted.
    regs_.fill(0);
    address_ = 0x29;
    ranging_ = false;
    ready_ = false;
    regs_[kSystemStatus] = 0x03;
    regs_[kModelId] = 0xEB;
    regs_[kModelId + 1] = 0xAA;
    regs_[kOscFrequency] = 0x0C;
    regs_[kOscFrequency + 1] = 0x35;
}

void FakeVl53l4cd::schedule()
{
    ready_ = false;
    until_ready_ = kBudgetMs;
}

void FakeVl53l4cd::measure()
{
    const bool seen = std::isfinite(range_m) && range_m >= 0.0 && range_m <= kRangeMax;
    const uint16_t mm = seen ? static_cast<uint16_t>(std::lround(range_m * 1000.0)) : 0;
    regs_[kRangeStatus] = seen ? kRawValid : kRawNoTarget;
    regs_[kSpadNb] = 0x08;
    regs_[kSpadNb + 1] = 0x00;
    regs_[kDistance] = static_cast<uint8_t>(mm >> 8);
    regs_[kDistance + 1] = static_cast<uint8_t>(mm & 0xFF);
    ready_ = true;
}

void FakeVl53l4cd::step_ms()
{
    if (!powered_ || !ranging_ || ready_) {
        return;
    }
    if (until_ready_ > 0) {
        --until_ready_;
    }
    if (until_ready_ == 0) {
        measure();
    }
}

int FakeVl53l4cd::write(const uint8_t *data, size_t len)
{
    if (len < 2) {
        return -1;
    }
    uint16_t reg = static_cast<uint16_t>(data[0] << 8 | data[1]);
    for (size_t i = 2; i < len; i++, reg++) {
        const uint8_t v = data[i];
        if (reg >= regs_.size()) {
            return -1;
        }
        regs_[reg] = v;
        if (reg == kAddress) {
            address_ = v & 0x7F;
        } else if (reg == kSystemStart) {
            ranging_ = v != 0;
            if (ranging_) {
                schedule();
            } else {
                ready_ = false;
            }
        } else if (reg == kInterruptClear && (v & 1u)) {
            if (ranging_) {
                schedule();
            } else {
                ready_ = false;
            }
        }
    }
    return 0;
}

int FakeVl53l4cd::read(uint16_t reg, uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++, reg++) {
        if (reg >= regs_.size()) {
            return -1;
        }
        if (reg == kTioStatus) {
            // Bit 4 of GPIO_HV_MUX_CTRL set: active low, a result reads 0.
            const uint8_t ready_level = (regs_[kMuxCtrl] & 0x10) ? 0 : 1;
            data[i] = ready_ ? ready_level : static_cast<uint8_t>(1 - ready_level);
        } else {
            data[i] = regs_[reg];
        }
    }
    return 0;
}

FakeTofBus::FakeTofBus()
{
    bus_.write = &FakeTofBus::write_cb;
    bus_.write_read = &FakeTofBus::write_read_cb;
    bus_.delay_ms = &FakeTofBus::delay_cb;
    bus_.ctx = this;
}

void FakeTofBus::enable(unsigned row, bool on)
{
    if (row < kRows) {
        sensors[row].power(on);
    }
}

void FakeTofBus::step_ms()
{
    for (auto &s : sensors) {
        s.step_ms();
    }
}

FakeVl53l4cd *FakeTofBus::at(uint8_t addr)
{
    FakeVl53l4cd *found = nullptr;
    for (auto &s : sensors) {
        if (s.powered() && !s.absent && s.address() == addr) {
            if (found != nullptr) {
                return nullptr;  // two answer: the bus is garbled
            }
            found = &s;
        }
    }
    return found;
}

int FakeTofBus::write_cb(void *ctx, uint8_t addr, const uint8_t *data, size_t len)
{
    FakeVl53l4cd *s = static_cast<FakeTofBus *>(ctx)->at(addr);
    return s == nullptr ? -1 : s->write(data, len);
}

int FakeTofBus::write_read_cb(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen)
{
    FakeVl53l4cd *s = static_cast<FakeTofBus *>(ctx)->at(addr);
    if (s == nullptr || wlen != 2) {
        return -1;
    }
    return s->read(static_cast<uint16_t>(w[0] << 8 | w[1]), r, rlen);
}

void FakeTofBus::delay_cb(void *ctx, uint32_t ms)
{
    auto *self = static_cast<FakeTofBus *>(ctx);
    for (uint32_t k = 0; k < ms; k++) {
        self->step_ms();
    }
}
