#include <gtest/gtest.h>

extern "C" {
#include "core/vbat.h"
}

TEST(Vbat, VddaFromVrefint)
{
    // VREFINT_CAL measured at 3.0 V; the same count at 3.0 V gives 3.0 V.
    EXPECT_NEAR(vbat_vdda_from_vrefint(1655, 1655), 3.0f, 1e-4);
    // At 3.3 V the reference reads 3.0/3.3 of its calibration count.
    EXPECT_NEAR(vbat_vdda_from_vrefint(1505, 1655), 3.299f, 2e-3);
    EXPECT_EQ(vbat_vdda_from_vrefint(0, 1655), 0.0f);
}

TEST(Vbat, DividerScaling)
{
    // 24 V -> 2.1818 V on PC0 -> 2708 counts at VDDA 3.3 V.
    EXPECT_NEAR(vbat_from_raw(2708, 3.3f), 24.0f, 0.02f);
    EXPECT_NEAR(vbat_from_raw(4095, 3.3f), 36.3f, 0.01f);
    EXPECT_EQ(vbat_from_raw(0, 3.3f), 0.0f);
}

TEST(Vbat, VrefintCompensationRemovesLdoError)
{
    // AMS1117 at the low end (3.25 V); a firmware assuming 3.3 V reads high.
    const float vdda_true = 3.25f;
    const auto raw = static_cast<uint16_t>(24.0f / 11.0f / vdda_true * 4095.0f + 0.5f);
    const auto vrefint = static_cast<uint16_t>(1655.0f * 3.0f / vdda_true + 0.5f);
    const float naive = vbat_from_raw(raw, 3.3f);
    const float compensated = vbat_from_raw(raw, vbat_vdda_from_vrefint(vrefint, 1655));
    EXPECT_GT(naive - 24.0f, 0.3f);
    EXPECT_NEAR(compensated, 24.0f, 0.03f);
}

TEST(Vbat, Classification)
{
    EXPECT_EQ(vbat_classify(0.2f, 20, 30), VBAT_ABSENT);
    EXPECT_EQ(vbat_classify(18.0f, 20, 30), VBAT_LOW);
    EXPECT_EQ(vbat_classify(24.0f, 20, 30), VBAT_NOMINAL);
    EXPECT_EQ(vbat_classify(31.0f, 20, 30), VBAT_HIGH);
}
