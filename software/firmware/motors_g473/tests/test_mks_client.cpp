#include <gtest/gtest.h>

#include "fake_mks.h"

extern "C" {
#include "core/mks_client.h"
}

namespace {
struct Rig {
    FakeMksBus bus;
    mks_client_t c{};
    uint32_t now = 0;
    Rig(bool invert_right = true)
    {
        const uint8_t addr[2] = {1, 2};
        const bool inv[2] = {false, invert_right};
        mks_client_init(&c, bus.port(), addr, inv);
    }
    void run(uint32_t ms)
    {
        for (uint32_t i = 0; i < ms; i++) {
            now++;
            for (const auto &f : bus.step(now, 1e-3)) {
                mks_client_on_frame(&c, &f, now);
            }
            mks_client_tick(&c, now);
        }
    }
};
}  // namespace

TEST(MksClient, PollsBothMotorsAndGoesOnline)
{
    Rig r;
    r.run(50);
    for (unsigned i = 0; i < 2; i++) {
        EXPECT_EQ(r.c.motor[i].link, MKS_LINK_ONLINE);
        EXPECT_EQ(r.c.motor[i].misses, 0);
    }
}

TEST(MksClient, DisabledAtStartAndNoSpeedSentWhileDisabled)
{
    Rig r;
    mks_client_set_speed(&r.c, 0, 100, 0);
    r.run(50);
    EXPECT_FALSE(r.bus.servos[0].enabled);
    EXPECT_EQ(r.bus.servos[0].target_rpm, 0);
    for (const auto &f : r.bus.sent) {
        EXPECT_NE(f.data[0], MKS_CMD_SPEED);
    }
}

TEST(MksClient, EnableThenSpeedIsAcknowledgedAndInvertedOnTheRight)
{
    Rig r;
    mks_client_set_enable(&r.c, 0, true);
    mks_client_set_enable(&r.c, 1, true);
    mks_client_set_speed(&r.c, 0, 150, 0);
    mks_client_set_speed(&r.c, 1, 150, 0);
    r.run(50);
    EXPECT_TRUE(mks_client_settled(&r.c, 0));
    EXPECT_TRUE(mks_client_settled(&r.c, 1));
    EXPECT_EQ(r.bus.servos[0].target_rpm, 150);
    EXPECT_EQ(r.bus.servos[1].target_rpm, -150);  // mirrored motor
    EXPECT_EQ(r.c.motor[1].speed_rpm, 150);       // reported in the robot frame
}

TEST(MksClient, SpeedChangeInFlightIsNotMistakenForAcknowledged)
{
    Rig r;
    r.bus.reply_delay_ms = 3;
    mks_client_set_enable(&r.c, 0, true);
    mks_client_set_speed(&r.c, 0, 100, 0);
    r.run(20);
    ASSERT_TRUE(mks_client_settled(&r.c, 0));
    mks_client_set_speed(&r.c, 0, 200, 0);
    r.run(1);  // 200 sent, reply pending
    mks_client_set_speed(&r.c, 0, 300, 0);
    r.run(3);  // reply for 200 arrives
    EXPECT_FALSE(mks_client_settled(&r.c, 0));
    r.run(20);
    EXPECT_TRUE(mks_client_settled(&r.c, 0));
    EXPECT_EQ(r.bus.servos[0].target_rpm, 300);
}

TEST(MksClient, SilentMotorGoesOfflineAfterMaxMisses)
{
    Rig r;
    r.bus.servos[1].powered = false;
    r.run(r.c.reply_timeout_ms * (r.c.max_misses + 1) + 10);
    EXPECT_EQ(r.c.motor[0].link, MKS_LINK_ONLINE);
    EXPECT_EQ(r.c.motor[1].link, MKS_LINK_OFFLINE);
}

TEST(MksClient, MotorBackAfterPowerLossIsToldItsStateAgain)
{
    Rig r;
    mks_client_set_enable(&r.c, 0, true);
    mks_client_set_speed(&r.c, 0, 80, 0);
    r.run(30);
    ASSERT_TRUE(mks_client_settled(&r.c, 0));
    r.bus.servos[0].powered = false;
    r.bus.servos[0].enabled = false;  // a rebooted servo forgets everything
    r.bus.servos[0].target_rpm = 0;
    r.run(200);
    ASSERT_EQ(r.c.motor[0].link, MKS_LINK_OFFLINE);
    r.bus.servos[0].powered = true;
    r.run(100);
    EXPECT_EQ(r.c.motor[0].link, MKS_LINK_ONLINE);
    EXPECT_TRUE(r.bus.servos[0].enabled);
    EXPECT_EQ(r.bus.servos[0].target_rpm, 80);
}

TEST(MksClient, CorruptedRepliesAreCountedAndDoNotAcknowledge)
{
    Rig r;
    r.bus.servos[0].corrupt_checksum = true;
    mks_client_set_enable(&r.c, 0, true);
    r.run(100);
    EXPECT_GT(r.c.motor[0].rx_rejected, 0u);
    EXPECT_FALSE(r.c.motor[0].acked_enable_valid);
    EXPECT_NE(r.c.motor[0].link, MKS_LINK_ONLINE);
}

TEST(MksClient, FullTxFifoIsRetried)
{
    Rig r;
    r.bus.tx_full = true;
    mks_client_set_enable(&r.c, 0, true);
    r.run(10);
    EXPECT_GT(r.c.motor[0].tx_errors, 0u);
    r.bus.tx_full = false;
    r.run(20);
    EXPECT_TRUE(r.bus.servos[0].enabled);
}

TEST(MksClient, StopAllRampsToZeroAndDisableClearsSpeed)
{
    Rig r;
    for (unsigned i = 0; i < 2; i++) {
        mks_client_set_enable(&r.c, i, true);
        mks_client_set_speed(&r.c, i, 500, 0);
    }
    r.run(30);
    mks_client_stop_all(&r.c, 250);
    r.run(30);
    EXPECT_EQ(r.bus.servos[0].target_rpm, 0);
    EXPECT_EQ(r.bus.servos[1].target_rpm, 0);
    mks_client_set_enable(&r.c, 0, false);
    mks_client_set_speed(&r.c, 0, 400, 0);
    r.run(30);
    EXPECT_FALSE(r.bus.servos[0].enabled);
    EXPECT_EQ(r.c.motor[0].want_rpm, 0) << "disable must clear the wanted speed";
}

TEST(MksClient, EncoderAdditionReportedInRobotFrame)
{
    Rig r;
    for (unsigned i = 0; i < 2; i++) {
        mks_client_set_enable(&r.c, i, true);
        mks_client_set_speed(&r.c, i, 600, 0);  // 10 turns/s
    }
    r.run(1000);
    EXPECT_NEAR(static_cast<double>(r.c.motor[0].encoder_addition) / 0x4000, 10.0, 0.2);
    EXPECT_NEAR(static_cast<double>(r.c.motor[1].encoder_addition) / 0x4000, 10.0, 0.2);
}
