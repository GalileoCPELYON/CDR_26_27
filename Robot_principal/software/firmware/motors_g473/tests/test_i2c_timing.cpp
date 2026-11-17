#include <gtest/gtest.h>

extern "C" {
#include "core/i2c_timing.h"
}

namespace {
void expect_fast_mode_compliant(const i2c_timing_t &t, uint32_t rise_ns)
{
    EXPECT_GE(t.t_low_ns, 1300u);
    EXPECT_GE(t.t_high_ns, 600u);
    EXPECT_GE(t.t_setup_ns, rise_ns + 100u);
    EXPECT_LE(t.scl_hz, 400000u);
    EXPECT_GE(t.scl_hz, 300000u) << "should stay close to the target";
}
}  // namespace

TEST(I2cTiming, FastModeAt170MHzGy521Pullups)
{
    // GY-521: 4.7 k pull-ups plus a short cable, about 300 ns rise worst case.
    i2c_timing_t t{};
    ASSERT_TRUE(i2c_timing_fast_mode(170000000, 400000, 300, 30, &t));
    expect_fast_mode_compliant(t, 300);
    EXPECT_LE((t.timingr >> 20) & 0xF, 15u);
    EXPECT_LE((t.timingr >> 16) & 0xF, 15u);
}

TEST(I2cTiming, SlowEdgesStillCompliant)
{
    i2c_timing_t t{};
    ASSERT_TRUE(i2c_timing_fast_mode(170000000, 400000, 300, 300, &t));
    expect_fast_mode_compliant(t, 300);
}

TEST(I2cTiming, FieldsPackIntoTimingr)
{
    i2c_timing_t t{};
    ASSERT_TRUE(i2c_timing_fast_mode(16000000, 400000, 100, 10, &t));
    const uint32_t presc = t.timingr >> 28;
    const uint32_t scll = t.timingr & 0xFF;
    const double tp_ns = 1e9 / 16e6 * (presc + 1);
    EXPECT_NEAR(t.t_low_ns, (scll + 1) * tp_ns, 1.0);
}

TEST(I2cTiming, RejectsOutOfRange)
{
    i2c_timing_t t{};
    EXPECT_FALSE(i2c_timing_fast_mode(170000000, 1000000, 100, 10, &t));
    EXPECT_FALSE(i2c_timing_fast_mode(0, 400000, 100, 10, &t));
}
