#include <gtest/gtest.h>

extern "C" {
#include "core/status_led.h"
}

namespace {
int count_blinks(led_mode_t mode, unsigned code, uint32_t from, uint32_t to)
{
    int rises = 0;
    bool prev = status_led_on(mode, code, from);
    for (uint32_t t = from + 1; t < to; t++) {
        const bool on = status_led_on(mode, code, t);
        rises += on && !prev;
        prev = on;
    }
    return rises;
}
}  // namespace

TEST(StatusLed, BootIsSteady)
{
    for (uint32_t t = 0; t < 3000; t += 7) {
        EXPECT_TRUE(status_led_on(LED_BOOT, 0, t));
    }
}

TEST(StatusLed, IdleFlashesOncePerSecond)
{
    EXPECT_EQ(count_blinks(LED_IDLE, 0, 500, 10500), 10);
}

TEST(StatusLed, DrivingBlinksAtFourHertz)
{
    EXPECT_EQ(count_blinks(LED_DRIVING, 0, 100, 10100), 40);
}

TEST(StatusLed, FaultCodeBlinksNTimesPerCycle)
{
    for (unsigned code = 1; code <= 12; code++) {
        const uint32_t period = code * 400u + 1500u;
        // Start just after the pause so one full cycle is counted.
        EXPECT_EQ(count_blinks(LED_FAULT, code, period - 1, 2 * period - 1), static_cast<int>(code));
    }
}
