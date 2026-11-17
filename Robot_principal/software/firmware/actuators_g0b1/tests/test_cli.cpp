#include <gtest/gtest.h>

extern "C" {
#include "core/cli.h"
}

TEST(Cli, ParsesEveryCommand)
{
    EXPECT_EQ(cli_parse("").kind, CLI_NONE);
    EXPECT_EQ(cli_parse("help").kind, CLI_HELP);
    EXPECT_EQ(cli_parse("status").kind, CLI_STATUS);
    EXPECT_EQ(cli_parse("home").kind, CLI_HOME);
    EXPECT_EQ(cli_parse("stop").kind, CLI_STOP);
    cli_command_t c = cli_parse("lift 12.5");
    EXPECT_EQ(c.kind, CLI_LIFT);
    EXPECT_FLOAT_EQ(c.value, 12.5f);
    c = cli_parse("plate -3");
    EXPECT_EQ(c.kind, CLI_PLATE);
    EXPECT_FLOAT_EQ(c.value, -3.0f);
    c = cli_parse("vac 4 suction");
    EXPECT_EQ(c.kind, CLI_VACUUM);
    EXPECT_EQ(c.circuit, 3);
    EXPECT_EQ(c.mode, VACUUM_SUCTION);
    c = cli_parse("vac all release");
    EXPECT_EQ(c.circuit, CLI_ALL_CIRCUITS);
    EXPECT_EQ(c.mode, VACUUM_RELEASE);
}

TEST(Cli, RefusesWhatItCannotRead)
{
    EXPECT_EQ(cli_parse("lift").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("lift up").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("vac 7 hold").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("vac 1 blow").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("help me").kind, CLI_ERROR);
    EXPECT_EQ(cli_parse("jump").kind, CLI_ERROR);
}

TEST(Cli, LinesAndOverflow)
{
    cli_line_t l{};
    for (char ch : std::string("stat")) {
        EXPECT_EQ(cli_feed(&l, ch), nullptr);
    }
    cli_feed(&l, 'x');
    cli_feed(&l, '\b');
    cli_feed(&l, 'u');
    cli_feed(&l, 's');
    EXPECT_STREQ(cli_feed(&l, '\r'), "status");
    for (int i = 0; i < 100; i++) {
        cli_feed(&l, 'a');
    }
    EXPECT_STREQ(cli_feed(&l, '\n'), "");
}
