#include <gtest/gtest.h>

extern "C" {
#include "common/can_timing.h"
}

namespace {
void expect_valid(const can_timing_t &t, uint32_t clk, uint32_t rate)
{
    EXPECT_EQ(static_cast<uint32_t>(t.prescaler) * (1u + t.seg1 + t.seg2), clk / rate);
    EXPECT_EQ(t.tq_per_bit, 1u + t.seg1 + t.seg2);
    EXPECT_GE(t.seg2, 2);
    EXPECT_LE(t.sjw, t.seg2);
    EXPECT_GE(t.prescaler, 1);
    EXPECT_LE(t.prescaler, 512);
}
}  // namespace

TEST(CanTiming, OneMegabitAt170MHz)
{
    can_timing_t t{};
    ASSERT_TRUE(can_timing_compute(170000000, 1000000, 800, &t));
    expect_valid(t, 170000000, 1000000);
    EXPECT_EQ(t.sample_point_permille, 800) << "an exact sample point exists (10 tq)";
    EXPECT_GE(t.tq_per_bit, 8);
}

TEST(CanTiming, FiveHundredKilobitAt170MHz)
{
    can_timing_t t{};
    ASSERT_TRUE(can_timing_compute(170000000, 500000, 875, &t));
    expect_valid(t, 170000000, 500000);
    EXPECT_NEAR(t.sample_point_permille, 875, 30);
}

TEST(CanTiming, EveryStandardRateAt170MHz)
{
    for (uint32_t rate : {125000u, 250000u, 500000u, 1000000u}) {
        can_timing_t t{};
        ASSERT_TRUE(can_timing_compute(170000000, rate, 875, &t)) << rate;
        expect_valid(t, 170000000, rate);
    }
}

TEST(CanTiming, ImpossibleRatesAreRefused)
{
    can_timing_t t{};
    EXPECT_FALSE(can_timing_compute(170000000, 0, 875, &t));
    EXPECT_FALSE(can_timing_compute(170000000, 333333, 875, &t));
    EXPECT_FALSE(can_timing_compute(1000000, 1000000, 875, &t));  // 1 tick per bit
}
