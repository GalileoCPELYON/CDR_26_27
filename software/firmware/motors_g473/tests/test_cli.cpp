#include <gtest/gtest.h>

#include <string>

extern "C" {
#include "core/cli.h"
}

TEST(Cli, SimpleCommands)
{
    EXPECT_EQ(cli_parse("help").kind, CLI_HELP);
    EXPECT_EQ(cli_parse("status").kind, CLI_STATUS);
    EXPECT_EQ(cli_parse("  stop  ").kind, CLI_STOP);
    EXPECT_EQ(cli_parse("").kind, CLI_NONE);
    EXPECT_EQ(cli_parse("zero now").kind, CLI_ERROR);
}

TEST(Cli, Enable)
{
    auto c = cli_parse("en all 1");
    EXPECT_EQ(c.kind, CLI_ENABLE);
    EXPECT_EQ(c.motors, CLI_MOTOR_LEFT | CLI_MOTOR_RIGHT);
    EXPECT_EQ(c.value, 1);
    EXPECT_EQ(cli_parse("en l 2").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("en x 1").kind, CLI_ERROR);
}

TEST(Cli, SpeedWithAndWithoutAcc)
{
    auto c = cli_parse("spd r -150");
    EXPECT_EQ(c.kind, CLI_SPEED);
    EXPECT_EQ(c.motors, CLI_MOTOR_RIGHT);
    EXPECT_EQ(c.value, -150);
    EXPECT_EQ(c.acc, 200);
    c = cli_parse("spd l 100 0");
    EXPECT_EQ(c.acc, 0);
    EXPECT_EQ(cli_parse("spd l 3001").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("spd l 10 256").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("spd l 1e3").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("spd l").kind, CLI_ERROR);
}

TEST(Cli, LeaseBounds)
{
    EXPECT_EQ(cli_parse("lease 500").value, 500);
    EXPECT_EQ(cli_parse("lease 50").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("lease 20000").kind, CLI_ERROR);
}

TEST(Cli, UnknownAndTooLong)
{
    EXPECT_EQ(cli_parse("reboot").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse(std::string(100, 'a').c_str()).kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("spd l 1 2 3").kind, CLI_ERROR);
}

TEST(CliLine, AssemblesLinesAndIgnoresEmpty)
{
    cli_line_t l{};
    const char *got = nullptr;
    for (char ch : std::string("status\r\n")) {
        const char *r = cli_feed(&l, ch);
        if (r) {
            got = r;
            EXPECT_STREQ(r, "status");
        }
    }
    EXPECT_NE(got, nullptr);
}

TEST(CliLine, OverflowDiscardsTheWholeLine)
{
    cli_line_t l{};
    for (int i = 0; i < 200; i++) {
        EXPECT_EQ(cli_feed(&l, 'x'), nullptr);
    }
    EXPECT_EQ(cli_feed(&l, '\n'), nullptr);
    const char *r = nullptr;
    for (char ch : std::string("stop\n")) {
        r = cli_feed(&l, ch);
    }
    ASSERT_NE(r, nullptr);
    EXPECT_STREQ(r, "stop");
}
