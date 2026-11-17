#include <gtest/gtest.h>

extern "C" {
#include "core/board_config.h"
#include "core/vacuum.h"
}

TEST(Vacuum, BootVentsEveryCircuitOnce)
{
    vacuum_t v;
    vacuum_init(&v, 0);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        EXPECT_TRUE(v.valve[i]);
        EXPECT_FALSE(v.pump[i]);
    }
    vacuum_tick(&v, VENT_MS);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        EXPECT_FALSE(v.valve[i]);
    }
    // A release the Pi repeats does not vent again.
    vacuum_set(&v, 0, VACUUM_RELEASE, VENT_MS + 10);
    EXPECT_FALSE(v.valve[0]);
}

TEST(Vacuum, PumpsStartOneAfterTheOther)
{
    vacuum_t v;
    vacuum_init(&v, 0);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        vacuum_set(&v, i, VACUUM_SUCTION, 1000);
        EXPECT_FALSE(v.valve[i]);
    }
    unsigned on = 0;
    uint32_t last = 0;
    for (uint32_t t = 1000; t < 1300; t++) {
        vacuum_tick(&v, t);
        unsigned n = 0;
        for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
            n += v.pump[i] ? 1u : 0u;
        }
        if (n > on) {
            EXPECT_EQ(n, on + 1u);
            if (on > 0) {
                EXPECT_GE(t - last, PUMP_STAGGER_MS);
            }
            last = t;
            on = n;
        }
    }
    EXPECT_EQ(on, VACUUM_CIRCUITS);
    // All six within the HAL's travel time of a circuit (1 / 4.0 s).
    EXPECT_LT(last - 1000u, 250u);
}

TEST(Vacuum, HoldStopsThePumpReleaseVents)
{
    vacuum_t v;
    vacuum_init(&v, 0);
    vacuum_tick(&v, VENT_MS);
    vacuum_set(&v, 2, VACUUM_SUCTION, 1000);
    vacuum_tick(&v, 1000);
    EXPECT_TRUE(v.pump[2]);
    vacuum_set(&v, 2, VACUUM_HOLD, 1100);
    EXPECT_FALSE(v.pump[2]);
    EXPECT_FALSE(v.valve[2]);
    vacuum_set(&v, 2, VACUUM_RELEASE, 1200);
    EXPECT_TRUE(v.valve[2]);
    vacuum_tick(&v, 1200 + VENT_MS - 1);
    EXPECT_TRUE(v.valve[2]);
    vacuum_tick(&v, 1200 + VENT_MS);
    EXPECT_FALSE(v.valve[2]);
}

TEST(Vacuum, HoldAllStopsEverySuction)
{
    vacuum_t v;
    vacuum_init(&v, 0);
    vacuum_set(&v, 0, VACUUM_SUCTION, 1000);
    vacuum_set(&v, 1, VACUUM_RELEASE, 1000);
    vacuum_tick(&v, 1000);
    vacuum_hold_all(&v, 1001);
    EXPECT_EQ(v.mode[0], VACUUM_HOLD);
    EXPECT_FALSE(v.pump[0]);
    EXPECT_EQ(v.mode[1], VACUUM_RELEASE);
}
