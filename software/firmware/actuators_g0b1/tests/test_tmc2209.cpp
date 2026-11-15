#include <gtest/gtest.h>

#include "sim_board.h"

extern "C" {
#include "core/tmc2209.h"
}

TEST(Tmc2209, CrcOfThePublishedReadRequests)
{
    const uint8_t gconf[] = {0x05, 0x00, 0x00};
    const uint8_t ioin[] = {0x05, 0x00, 0x06};
    EXPECT_EQ(tmc2209_crc(gconf, 3), 0x48);
    EXPECT_EQ(tmc2209_crc(ioin, 3), 0x6F);
    uint8_t d[4];
    tmc2209_read_datagram(0x06, d);
    EXPECT_EQ(d[3], 0x6F);
}

TEST(Tmc2209, BoardConfiguresTheDriverAndProvesIt)
{
    SimBoard b;
    b.start();
    b.run_ms(200);
    EXPECT_TRUE(b.app.tmc.online);
    EXPECT_EQ(b.tmc.writes, TMC_WRITES);
    EXPECT_EQ(b.tmc.regs[TMC_REG_GCONF], 0x1C1u);
    EXPECT_EQ((b.tmc.regs[TMC_REG_CHOPCONF] >> 24) & 0xFu, 4u);  // 16 microsteps
    EXPECT_EQ(b.tmc.regs[TMC_REG_GSTAT], 0u);
    EXPECT_TRUE(b.enabled);
}

TEST(Tmc2209, DriverResetIsConfiguredAgain)
{
    SimBoard b;
    b.start();
    b.run_ms(200);
    ASSERT_TRUE(b.app.tmc.online);
    b.tmc.power_cycle();
    b.run_ms(700);
    EXPECT_TRUE(b.app.tmc.online);
    EXPECT_EQ(b.tmc.writes, 2u * TMC_WRITES);
    EXPECT_EQ(b.tmc.regs[TMC_REG_GCONF], 0x1C1u);
}

TEST(Tmc2209, AbsentDriverKeepsTheLiftStill)
{
    SimBoard b;
    b.tmc.present = false;
    b.start();
    b.run_ms(2500);
    EXPECT_FALSE(b.app.tmc.online);
    EXPECT_FALSE(b.enabled);
    b.command("lift 20");
    b.run_ms(1000);
    EXPECT_EQ(b.count, 0);
    EXPECT_NE(b.uart.find("TMC2209 is not configured"), std::string::npos);
}

TEST(Tmc2209, ForeignEchoIsAFailure)
{
    SimBoard b;
    b.tmc.corrupt_echo = true;
    b.start();
    b.run_ms(500);
    EXPECT_FALSE(b.app.tmc.online);
    EXPECT_GT(b.app.tmc.failures, 0u);
}
