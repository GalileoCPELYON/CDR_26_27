#include <gtest/gtest.h>

#include <cmath>

#include "sim_board.h"

extern "C" {
#include "core/ax12.h"
#include "core/board_config.h"
}

TEST(Ax12, PacketsOfTheManual)
{
    uint8_t out[16];
    // Ping ID 1: FF FF 01 02 01 FB.
    ASSERT_EQ(ax12_packet(1, AX12_INSTR_PING, nullptr, 0, out), 6u);
    EXPECT_EQ(out[5], 0xFB);
    // Goal position 512 on ID 1: FF FF 01 05 03 1E 00 02 D6.
    const uint8_t p[] = {0x1E, 0x00, 0x02};
    ASSERT_EQ(ax12_packet(1, AX12_INSTR_WRITE, p, 3, out), 9u);
    EXPECT_EQ(out[3], 0x05);
    EXPECT_EQ(out[8], 0xD6);
}

TEST(Ax12, LimpUntilItsFirstSetPointThenTurnsThere)
{
    SimBoard b;
    b.ax12.position = 400.0;
    b.start();
    b.run_ms(100);
    EXPECT_TRUE(b.app.ax12.online);
    EXPECT_FALSE(b.ax12.torque);
    EXPECT_EQ(b.app.ax12.position, 400);
    b.command("plate 90");
    b.run_ms(1500);
    EXPECT_TRUE(b.ax12.torque);
    EXPECT_EQ(b.ax12.goal, AX12_ZERO_TICKS + 307);
    EXPECT_NEAR(b.app.ax12.position, b.ax12.goal, 1);
    EXPECT_GT(b.ax12.speed, 200);  // robot.yaml's plate speed, not full speed
}

TEST(Ax12, SetPointsStayWithinTheTurn)
{
    SimBoard b;
    b.start();
    b.command("plate -30");
    b.run_ms(1500);
    EXPECT_EQ(b.ax12.goal, AX12_ZERO_TICKS);
    b.command("plate 200");
    b.run_ms(1500);
    EXPECT_EQ(b.ax12.goal, AX12_ZERO_TICKS + 307);
}

TEST(Ax12, SilentServoGoesOffline)
{
    SimBoard b;
    b.start();
    b.run_ms(100);
    ASSERT_TRUE(b.app.ax12.online);
    b.ax12.present = false;
    b.run_ms(100);
    EXPECT_FALSE(b.app.ax12.online);
    b.ax12.present = true;
    b.run_ms(100);
    EXPECT_TRUE(b.app.ax12.online);
}
