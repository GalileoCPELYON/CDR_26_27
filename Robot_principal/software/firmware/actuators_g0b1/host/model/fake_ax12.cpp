#include "fake_ax12.h"

#include <cmath>

extern "C" {
#include "core/ax12.h"
}

void FakeAx12::status(const std::vector<uint8_t> &params)
{
    std::vector<uint8_t> p{0xFF, 0xFF, id, static_cast<uint8_t>(params.size() + 2), error};
    p.insert(p.end(), params.begin(), params.end());
    p.push_back(ax12_checksum(&p[2], p.size() - 2));
    rx.insert(rx.end(), p.begin(), p.end());
}

void FakeAx12::receive(const uint8_t *data, size_t len)
{
    line_.insert(line_.end(), data, data + len);
    while (line_.size() >= 6) {
        if (line_[0] != 0xFF || line_[1] != 0xFF) {
            line_.erase(line_.begin());
            continue;
        }
        const size_t n = static_cast<size_t>(line_[3]) + 4u;
        if (line_.size() < n) {
            return;
        }
        std::vector<uint8_t> pkt(line_.begin(), line_.begin() + static_cast<long>(n));
        line_.erase(line_.begin(), line_.begin() + static_cast<long>(n));
        if (!present || pkt[2] != id || ax12_checksum(&pkt[2], n - 3) != pkt[n - 1]) {
            continue;
        }
        const uint8_t instr = pkt[4];
        if (instr == AX12_INSTR_PING) {
            status({});
        } else if (instr == AX12_INSTR_READ && pkt[5] == AX12_ADDR_PRESENT_POSITION && pkt[6] == 2) {
            const auto pos = static_cast<uint16_t>(std::lround(position));
            status({static_cast<uint8_t>(pos & 0xFF), static_cast<uint8_t>(pos >> 8)});
        } else if (instr == AX12_INSTR_WRITE) {
            const uint8_t addr = pkt[5];
            if (addr == AX12_ADDR_TORQUE_ENABLE) {
                torque = pkt[6] != 0;
            } else if (addr == AX12_ADDR_GOAL_POSITION && n >= 11) {
                goal = static_cast<uint16_t>(pkt[6] | pkt[7] << 8);
                speed = static_cast<uint16_t>(pkt[8] | pkt[9] << 8);
            }
            status({});
        } else {
            status({});
        }
    }
}

void FakeAx12::advance(double dt)
{
    if (!torque) {
        return;
    }
    // Moving speed units of 0.111 rpm; 1023 ticks over 300 deg.
    const double rpm = speed == 0 ? 59.0 : speed * 0.111;
    const double ticks_per_s = rpm * 360.0 / 60.0 * 1023.0 / 300.0;
    const double step = ticks_per_s * dt;
    double next = position;
    if (std::fabs(goal - position) <= step) {
        next = goal;
    } else {
        next += goal > position ? step : -step;
    }
    if (blocked_at >= 0.0 && ((position < blocked_at && next >= blocked_at) || (position > blocked_at && next <= blocked_at))) {
        next = position;  // stalled against it
    }
    position = next;
}
