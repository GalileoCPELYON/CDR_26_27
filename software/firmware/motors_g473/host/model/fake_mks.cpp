#include "fake_mks.h"

#include <cmath>
#include <cstring>

extern "C" {
#include "core/mks_servo42d.h"
}

FakeMksBus::FakeMksBus()
{
    port_.send = &FakeMksBus::send_cb;
    port_.ctx = this;
    servos.resize(2);
    servos[0].address = 1;
    servos[1].address = 2;
}

int FakeMksBus::send_cb(void *ctx, const can_frame_t *f)
{
    auto *self = static_cast<FakeMksBus *>(ctx);
    if (self->tx_full) {
        return -1;
    }
    self->sent.push_back(*f);
    self->handle(*f);
    return 0;
}

static can_frame_t reply(uint8_t address, std::initializer_list<uint8_t> payload, bool corrupt)
{
    can_frame_t f{};
    f.id = address;
    uint8_t n = 0;
    for (uint8_t b : payload) {
        f.data[n++] = b;
    }
    f.data[n] = static_cast<uint8_t>(mks_checksum(address, f.data, n) + (corrupt ? 1 : 0));
    f.len = static_cast<uint8_t>(n + 1);
    return f;
}

void FakeMksBus::handle(const can_frame_t &f)
{
    for (auto &s : servos) {
        if (s.address != f.id || !s.powered) {
            continue;
        }
        if (mks_checksum(s.address, f.data, static_cast<uint8_t>(f.len - 1)) != f.data[f.len - 1]) {
            return;  // a real servo ignores a bad frame
        }
        s.commands++;
        const uint8_t cmd = f.data[0];
        can_frame_t r{};
        switch (cmd) {
        case MKS_CMD_ENABLE:
            s.enabled = f.data[1] != 0;
            if (!s.enabled) {
                s.target_rpm = 0;
                s.rpm = 0;
            }
            r = reply(s.address, {cmd, 1}, s.corrupt_checksum);
            break;
        case MKS_CMD_SPEED: {
            const int mag = ((f.data[1] & 0x0F) << 8) | f.data[2];
            const bool ok = s.enabled;
            if (ok) {
                s.target_rpm = (f.data[1] & 0x80) ? -mag : mag;
                s.acc = f.data[3];
            }
            r = reply(s.address, {cmd, static_cast<uint8_t>(ok ? 1 : 0)}, s.corrupt_checksum);
            break;
        }
        case MKS_CMD_EMERGENCY_STOP:
            s.target_rpm = 0;
            s.rpm = 0;
            r = reply(s.address, {cmd, 1}, s.corrupt_checksum);
            break;
        case MKS_CMD_READ_SPEED: {
            const auto v = static_cast<uint16_t>(static_cast<int16_t>(std::lround(s.rpm)));
            r = reply(s.address, {cmd, static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)}, s.corrupt_checksum);
            break;
        }
        case MKS_CMD_READ_ENCODER_ADDITION: {
            const auto v = static_cast<uint64_t>(static_cast<int64_t>(std::llround(s.turns * 0x4000)));
            r = reply(s.address,
                      {cmd, static_cast<uint8_t>(v >> 40), static_cast<uint8_t>(v >> 32), static_cast<uint8_t>(v >> 24),
                       static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)},
                      s.corrupt_checksum);
            break;
        }
        default:
            return;  // not modelled: no answer
        }
        pending_.push_back({now_ms_ + reply_delay_ms, r});
    }
}

std::vector<can_frame_t> FakeMksBus::step(uint32_t now_ms, double dt_s)
{
    now_ms_ = now_ms;
    for (auto &s : servos) {
        if (!s.powered) {
            continue;
        }
        if (s.acc == 0) {
            s.rpm = s.target_rpm;
        } else {
            // Manual: 1 rpm every (256 - acc) * 50 us.
            const double step = dt_s / ((256.0 - s.acc) * 50e-6);
            if (std::fabs(s.target_rpm - s.rpm) <= step) {
                s.rpm = s.target_rpm;
            } else {
                s.rpm += s.target_rpm > s.rpm ? step : -step;
            }
        }
        s.turns += s.rpm / 60.0 * dt_s;
    }
    std::vector<can_frame_t> due;
    while (!pending_.empty() && static_cast<int32_t>(now_ms - pending_.front().due_ms) >= 0) {
        due.push_back(pending_.front().frame);
        pending_.pop_front();
    }
    return due;
}
