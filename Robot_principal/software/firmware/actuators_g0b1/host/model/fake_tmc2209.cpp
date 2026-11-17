#include "fake_tmc2209.h"

extern "C" {
#include "core/tmc2209.h"
}

void FakeTmc2209::power_cycle()
{
    regs.clear();
    regs[TMC_REG_GSTAT] = TMC_GSTAT_RESET;
}

void FakeTmc2209::receive(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        rx.push_back(corrupt_echo ? static_cast<uint8_t>(data[i] ^ 0x10u) : data[i]);
        line_.push_back(data[i]);
    }
    if (!present) {
        line_.clear();
        return;
    }
    while (line_.size() >= 4) {
        if (line_[0] != 0x05) {
            line_.erase(line_.begin());
            continue;
        }
        const uint8_t reg = line_[2];
        if ((reg & 0x80u) != 0) {
            if (line_.size() < 8) {
                return;
            }
            if (tmc2209_crc(line_.data(), 7) == line_[7]) {
                const uint8_t r = reg & 0x7Fu;
                const uint32_t v = static_cast<uint32_t>(line_[3]) << 24 | static_cast<uint32_t>(line_[4]) << 16 |
                                   static_cast<uint32_t>(line_[5]) << 8 | line_[6];
                if (r == TMC_REG_GSTAT) {
                    regs[r] &= ~v;  // write 1 to clear
                } else {
                    regs[r] = v;
                }
                ifcnt++;
                writes++;
            }
            line_.erase(line_.begin(), line_.begin() + 8);
            continue;
        }
        if (tmc2209_crc(line_.data(), 3) == line_[3]) {
            const uint32_t v = reg == TMC_REG_IFCNT ? ifcnt : regs[reg];
            uint8_t reply[8] = {0x05, 0xFF, reg, static_cast<uint8_t>(v >> 24), static_cast<uint8_t>(v >> 16),
                                static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v), 0};
            reply[7] = tmc2209_crc(reply, 7);
            rx.insert(rx.end(), reply, reply + 8);
        }
        line_.erase(line_.begin(), line_.begin() + 4);
    }
}
