#include <gtest/gtest.h>

#include <cstdlib>

extern "C" {
#include "core/lift.h"
}

namespace {

// A step generator that obeys the commands, and a switch at zero.
struct Rig {
    lift_t lift{};
    int32_t count = 0;       // generator's position
    double carriage = 0.0;   // steps above the switch
    bool cut = false;
    bool dead = false;
    int32_t max_count = 0;
    int32_t min_count = 0;
    double frac = 0.0;

    explicit Rig(double start_steps) : carriage(start_steps)
    {
        lift_config_t c = lift_default_config();
        lift_init(&lift, &c);
        lift.driver_ok = true;
    }

    bool pressed() const { return cut || (!dead && carriage <= 0.0); }

    void run(int ms)
    {
        for (int i = 0; i < ms; i++) {
            const lift_command_t c = lift_step(&lift, count, pressed());
            if (c.set_zero) {
                count = 0;
            }
            frac += std::abs(c.rate) * 0.001;
            while (frac >= 1.0 && count != c.limit) {
                frac -= 1.0;
                const int dir = c.rate > 0 ? 1 : -1;
                if ((dir > 0 && count >= c.limit) || (dir < 0 && count <= c.limit)) {
                    break;
                }
                count += dir;
                carriage += dir;
            }
            if (count == c.limit || c.rate == 0) {
                frac = 0.0;
            }
            max_count = count > max_count ? count : max_count;
            min_count = count < min_count ? count : min_count;
        }
    }
};

}  // namespace

TEST(Lift, HomesOnTheSwitchThenReachesItsTargetWithoutOvershoot)
{
    Rig r(1000.0);
    EXPECT_FALSE(lift_homed(&r.lift));
    ASSERT_TRUE(lift_set_target(&r.lift, 2000, r.count, r.pressed()));
    EXPECT_TRUE(lift_homing(&r.lift));
    r.run(3000);
    EXPECT_TRUE(lift_homed(&r.lift));
    EXPECT_EQ(r.count, 2000);
    EXPECT_NEAR(r.carriage, 2000.0, 1.0);
    EXPECT_LE(r.max_count, 2000);  // never past the target
    EXPECT_FALSE(lift_moving(&r.lift));
}

TEST(Lift, FullStrokeAtCruiseSpeedWithinItsTravelTime)
{
    Rig r(0.0);
    lift_set_target(&r.lift, 0, r.count, r.pressed());
    r.run(1500);
    ASSERT_TRUE(lift_homed(&r.lift));
    const int32_t top = r.lift.cfg.max_steps;
    lift_set_target(&r.lift, top + 500, r.count, r.pressed());  // beyond: its end
    int ms = 0;
    while (r.count != top && ms < 5000) {
        r.run(1);
        ms++;
    }
    EXPECT_EQ(r.count, top);
    // 50 mm at 0.05 m/s, plus the ramps at 0.5 m/s^2: about 1.1 s.
    EXPECT_LT(ms, 1250);
    EXPECT_GT(ms, 1000);
}

TEST(Lift, ReversesOnlyThroughAStop)
{
    Rig r(0.0);
    lift_set_target(&r.lift, 0, r.count, r.pressed());
    r.run(1500);
    lift_set_target(&r.lift, 3000, r.count, r.pressed());
    r.run(100);
    const int32_t going = r.count;
    lift_set_target(&r.lift, 500, r.count, r.pressed());
    r.run(1);
    EXPECT_GE(r.count, going);  // still up for the braking
    r.run(2000);
    EXPECT_EQ(r.count, 500);
}

TEST(Lift, SwitchPressedAtStartBacksOffFirst)
{
    Rig r(-50.0);
    lift_set_target(&r.lift, 400, r.count, r.pressed());
    EXPECT_EQ(r.lift.state, LIFT_BACKING_OFF);
    r.run(3000);
    EXPECT_TRUE(lift_homed(&r.lift));
    EXPECT_EQ(r.count, 400);
    EXPECT_NEAR(r.carriage, 400.0, 1.0);
}

TEST(Lift, CutWireFailsTheHoming)
{
    Rig r(1000.0);
    r.cut = true;
    lift_set_target(&r.lift, 400, r.count, r.pressed());
    r.run(3000);
    EXPECT_EQ(r.lift.state, LIFT_FAULT);
    EXPECT_LE(r.max_count, r.lift.cfg.backoff_max_steps);
    // A new target tries again.
    r.cut = false;
    lift_set_target(&r.lift, 400, r.count, r.pressed());
    r.run(5000);
    EXPECT_TRUE(lift_homed(&r.lift));
}

TEST(Lift, SilentSwitchFailsAfterTheWholeStroke)
{
    Rig r(1000.0);
    r.dead = true;
    lift_set_target(&r.lift, 400, r.count, r.pressed());
    r.run(10000);
    EXPECT_EQ(r.lift.state, LIFT_FAULT);
    EXPECT_GE(r.min_count, -r.lift.cfg.homing_travel);
}

TEST(Lift, SwitchPressedAboveZeroForgetsTheHoming)
{
    Rig r(0.0);
    lift_set_target(&r.lift, 2000, r.count, r.pressed());
    r.run(3000);
    ASSERT_TRUE(lift_homed(&r.lift));
    r.carriage = -1.0;  // the belt slipped: at the bottom, believed at 2000
    r.run(1);
    EXPECT_EQ(r.lift.state, LIFT_UNHOMED);
}

TEST(Lift, NothingMovesWithoutItsDriver)
{
    Rig r(1000.0);
    r.lift.driver_ok = false;
    EXPECT_FALSE(lift_set_target(&r.lift, 400, r.count, r.pressed()));
    r.run(500);
    EXPECT_EQ(r.count, 0);
    // A driver lost while homed: the count is no longer trusted.
    r.lift.driver_ok = true;
    lift_set_target(&r.lift, 400, r.count, r.pressed());
    r.run(3000);
    ASSERT_TRUE(lift_homed(&r.lift));
    r.lift.driver_ok = false;
    r.run(1);
    EXPECT_FALSE(lift_homed(&r.lift));
}

TEST(Lift, HoldStopsWhereItIsAndAbandonsAHoming)
{
    Rig r(1000.0);
    lift_set_target(&r.lift, 400, r.count, r.pressed());
    r.run(10);
    lift_hold(&r.lift, r.count);
    EXPECT_EQ(r.lift.state, LIFT_UNHOMED);
    const int32_t at = r.count;
    r.run(100);
    EXPECT_EQ(r.count, at);
}
