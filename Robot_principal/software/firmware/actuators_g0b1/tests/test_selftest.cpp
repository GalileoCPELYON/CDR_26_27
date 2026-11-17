#include <gtest/gtest.h>

#include "sim_board.h"

TEST(Selftest, BoardOnItsBench)
{
    SimBoard b(0.0);
    b.start();
    EXPECT_EQ(b.app.selftest.verdict[ST_CLOCK_HSE], ST_PASS);
    EXPECT_EQ(b.app.selftest.verdict[ST_CAN_SYS_LOOP], ST_PASS);
    b.run_ms(300);
    EXPECT_EQ(b.app.selftest.verdict[ST_VDDA], ST_PASS);
    EXPECT_EQ(b.app.selftest.verdict[ST_VBAT], ST_PASS);
    EXPECT_EQ(b.app.selftest.verdict[ST_V12], ST_PASS);
    EXPECT_EQ(b.app.selftest.verdict[ST_LIFT_DRIVER], ST_PASS);
    EXPECT_EQ(b.app.selftest.verdict[ST_PLATE_SERVO], ST_PASS);
    EXPECT_EQ(b.app.selftest.verdict[ST_LIFT_SWITCH], ST_NOT_RUN);
    b.command("home");
    b.run_ms(2000);
    EXPECT_EQ(b.app.selftest.verdict[ST_LIFT_SWITCH], ST_PASS);
    EXPECT_NEAR(b.app.vbat_v, 23.9, 0.1);
    EXPECT_NEAR(b.app.v12_v, 12.0, 0.1);
}

TEST(Selftest, OnTheProbeAloneTheSuppliesAreSkipped)
{
    SimBoard b;
    b.supply.vbat = 10;
    b.supply.v12 = 5;
    b.start();
    b.run_ms(200);
    EXPECT_EQ(b.app.selftest.verdict[ST_VBAT], ST_SKIP);
    EXPECT_EQ(b.app.selftest.verdict[ST_V12], ST_SKIP);
}

TEST(Selftest, RegulatorDownFails)
{
    SimBoard b;
    b.supply.v12 = 100;
    b.start();
    b.run_ms(200);
    EXPECT_EQ(b.app.selftest.verdict[ST_V12], ST_FAIL);
}
