// The gripper's VL53L4CD (ADR-066): ST's sequences against a register model.
#include <gtest/gtest.h>

#include <cmath>

#include "fake_vl53l4cd.h"

extern "C" {
#include "core/tof.h"
#include "core/vl53l4cd.h"
}

namespace {
void enable(void *ctx, unsigned row, bool on)
{
    static_cast<FakeTofBus *>(ctx)->enable(row, on);
}

// Poll as the board does, one slot per millisecond, for ms.
void run(tof_t &t, FakeTofBus &bus, uint32_t &now, uint32_t ms)
{
    for (uint32_t k = 0; k < ms; k++) {
        bus.step_ms();
        tof_tick(&t, ++now);
    }
}
}  // namespace

TEST(Vl53l4cd, BootsChecksItsModelAndRanges)
{
    FakeTofBus bus;
    bus.enable(0, true);
    vl53l4cd_t s;
    vl53l4cd_bind(&s, bus.bus());
    ASSERT_EQ(vl53l4cd_set_address(&s, 0x30), VL53L4CD_OK);
    EXPECT_EQ(bus.sensors[0].address(), 0x30);
    ASSERT_EQ(vl53l4cd_init(&s, 10), VL53L4CD_OK);
    bus.sensors[0].range_m = 0.123;
    vl53l4cd_result_t r{};
    int got = 0;
    for (int ms = 0; ms < 30 && got == 0; ms++) {
        bus.step_ms();
        got = vl53l4cd_poll(&s, &r);
    }
    ASSERT_EQ(got, 1);
    EXPECT_EQ(r.range_status, VL53L4CD_RANGE_VALID);
    EXPECT_EQ(r.distance_mm, 123);
    // Read once: the next result waits for the next measurement.
    EXPECT_EQ(vl53l4cd_poll(&s, &r), 0);
}

TEST(Vl53l4cd, NothingAheadIsNoValidRange)
{
    FakeTofBus bus;
    bus.enable(0, true);
    vl53l4cd_t s;
    vl53l4cd_bind(&s, bus.bus());
    ASSERT_EQ(vl53l4cd_init(&s, 10), VL53L4CD_OK);
    vl53l4cd_result_t r{};
    int got = 0;
    for (int ms = 0; ms < 30 && got == 0; ms++) {
        bus.step_ms();
        got = vl53l4cd_poll(&s, &r);
    }
    ASSERT_EQ(got, 1);
    EXPECT_NE(r.range_status, VL53L4CD_RANGE_VALID);
}

TEST(Vl53l4cd, ASilentSensorIsABusError)
{
    FakeTofBus bus;
    vl53l4cd_t s;
    vl53l4cd_bind(&s, bus.bus());  // never enabled
    EXPECT_EQ(vl53l4cd_init(&s, 10), VL53L4CD_ERR_BUS);
    bus.enable(0, true);
    EXPECT_EQ(vl53l4cd_init(&s, 5), VL53L4CD_ERR_ARG) << "a budget under 10 ms";
}

TEST(Tof, ThreeSensorsComeUpAtTheirOwnAddresses)
{
    FakeTofBus bus;
    tof_t t;
    ASSERT_EQ(tof_init(&t, bus.bus(), enable, &bus), 0x7);
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        EXPECT_EQ(bus.sensors[row].address(), TOF_FIRST_ADDR + row);
        bus.sensors[row].range_m = 0.1 * (row + 1);
    }
    uint32_t now = 0;
    run(t, bus, now, 30);
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        float range = 0.0f;
        ASSERT_TRUE(tof_range(&t, row, now, &range)) << row;
        EXPECT_NEAR(range, 0.1 * (row + 1), 0.0011);
    }
    // A sensor that stops answering goes stale, never stuck on its last value.
    bus.sensors[1].absent = true;
    run(t, bus, now, TOF_FRESH_MS + 10);
    float range = 0.0f;
    EXPECT_FALSE(tof_range(&t, 1, now, &range));
    EXPECT_TRUE(tof_range(&t, 0, now, &range));
}

TEST(Tof, AMissingSensorLeavesTheOthersUp)
{
    FakeTofBus bus;
    bus.sensors[2].absent = true;
    tof_t t;
    EXPECT_EQ(tof_init(&t, bus.bus(), enable, &bus), 0x3);
    EXPECT_FALSE(bus.sensors[2].powered()) << "shut down again, off the bus";
}
