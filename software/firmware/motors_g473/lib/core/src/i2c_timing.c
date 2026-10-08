#include "core/i2c_timing.h"

/* I2C fast-mode limits (UM10204) */
#define T_LOW_MIN_NS 1300u
#define T_HIGH_MIN_NS 600u
#define T_SU_DAT_MIN_NS 100u
#define T_VD_DAT_MAX_NS 900u
/* STM32 analog filter delay (datasheet: 50 ns min, 260 ns max) */
#define T_AF_MIN_NS 50u
#define T_AF_MAX_NS 260u

static uint32_t ceil_div(uint64_t a, uint64_t b)
{
    return (uint32_t)((a + b - 1u) / b);
}

bool i2c_timing_fast_mode(uint32_t kernel_hz, uint32_t target_hz, uint32_t rise_ns, uint32_t fall_ns,
                          i2c_timing_t *out)
{
    if (kernel_hz == 0 || target_hz == 0 || target_hz > 400000u) {
        return false;
    }
    /* Work in picoseconds to keep integer precision at 170 MHz. */
    const uint64_t t_clk_ps = 1000000000000ull / kernel_hz;
    const uint64_t period_ps = 1000000000000ull / target_hz;

    for (uint32_t presc = 0; presc < 16; presc++) {
        const uint64_t tp = t_clk_ps * (presc + 1u);

        /* data setup: (SCLDEL + 1) * tPRESC >= tr + tSU;DAT */
        uint32_t scldel = ceil_div((uint64_t)(rise_ns + T_SU_DAT_MIN_NS) * 1000u, tp);
        scldel = scldel > 0 ? scldel - 1u : 0u;
        if (scldel > 15) {
            continue;
        }
        /* data hold: SDADEL * tPRESC >= tf - tAF(min) - 3 tI2CCLK */
        const int64_t hold_min_ps = (int64_t)fall_ns * 1000 - (int64_t)T_AF_MIN_NS * 1000 - 3 * (int64_t)t_clk_ps;
        uint32_t sdadel = hold_min_ps > 0 ? ceil_div((uint64_t)hold_min_ps, tp) : 0u;
        const int64_t hold_max_ps = (int64_t)T_VD_DAT_MAX_NS * 1000 - (int64_t)rise_ns * 1000 -
                                    (int64_t)T_AF_MAX_NS * 1000 - 4 * (int64_t)t_clk_ps;
        if (sdadel > 15 || (int64_t)(sdadel * tp) > hold_max_ps) {
            continue;
        }
        /* low and high periods counted by the peripheral */
        const uint32_t scll = ceil_div((uint64_t)T_LOW_MIN_NS * 1000u, tp) - 1u;
        const uint64_t sync_min_ps = (uint64_t)(rise_ns + fall_ns + 2u * T_AF_MIN_NS) * 1000u + 6u * t_clk_ps;
        uint32_t sclh = ceil_div((uint64_t)T_HIGH_MIN_NS * 1000u, tp) - 1u;
        const uint64_t counted = (uint64_t)(scll + 1u + sclh + 1u) * tp;
        if (counted + sync_min_ps < period_ps) {
            sclh = ceil_div(period_ps - sync_min_ps, tp) - (scll + 1u) - 1u;
        }
        if (scll > 255 || sclh > 255) {
            continue;
        }
        const uint64_t actual_ps = (uint64_t)(scll + 1u + sclh + 1u) * tp + sync_min_ps;
        out->timingr = (presc << 28) | (scldel << 20) | (sdadel << 16) | (sclh << 8) | scll;
        out->scl_hz = (uint32_t)(1000000000000ull / actual_ps);
        out->t_low_ns = (uint32_t)((scll + 1u) * tp / 1000u);
        out->t_high_ns = (uint32_t)((sclh + 1u) * tp / 1000u);
        out->t_setup_ns = (uint32_t)((scldel + 1u) * tp / 1000u);
        out->t_hold_ns = (uint32_t)(sdadel * tp / 1000u);
        return true;
    }
    return false;
}
