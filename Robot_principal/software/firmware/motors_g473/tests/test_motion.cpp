// The three-phase motion machine of the board (ADR-015, ADR-052).
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

extern "C" {
#include "core/motion.h"
#include "core/odometry.h"
}

namespace {
constexpr float kPi = 3.14159265358979f;

motion_t make(motion_config_t c = motion_default_config())
{
    motion_t m;
    motion_init(&m, &c);
    return m;
}

pose2d_t P(float x, float y, float th)
{
    return pose2d_t{x, y, th};
}

// Integrate a unicycle with the commands, 20 ms period like the simulation.
motion_step_t run(motion_t &m, pose2d_t &pose, uint32_t &now, int max_ticks)
{
    motion_step_t s{};
    for (int i = 0; i < max_ticks; i++) {
        now += 20;
        s = motion_step(&m, pose, now);
        if (s.state != MOTION_RUNNING) {
            return s;
        }
        pose.x += s.linear * std::cos(pose.theta) * 0.02f;
        pose.y += s.linear * std::sin(pose.theta) * 0.02f;
        pose.theta = odometry_wrap_angle(pose.theta + s.angular * 0.02f);
    }
    return s;
}
}  // namespace

TEST(Motion, PhasesMatchThePublicActionContract)
{
    // GoToPose.Feedback: PHASE_ROTATE_INIT 0, PHASE_TRANSLATE 1, PHASE_ROTATE_FINAL 2.
    EXPECT_EQ(MOTION_ROTATE_INIT, 0);
    EXPECT_EQ(MOTION_TRANSLATE, 1);
    EXPECT_EQ(MOTION_ROTATE_FINAL, 2);
}

TEST(Motion, IdleUntilStarted)
{
    auto m = make();
    EXPECT_FALSE(motion_active(&m));
    const motion_step_t s = motion_step(&m, P(0, 0, 0), 100);
    EXPECT_EQ(s.state, MOTION_IDLE);
    EXPECT_EQ(s.linear, 0.0f);
}

TEST(Motion, NegativeTranslationReversesWithoutTurning)
{
    auto m = make();
    const pose2d_t start = P(1.0f, 1.0f, 0.2f);
    motion_start_translate(&m, start, -0.5f, 0);
    const motion_step_t s = motion_step(&m, start, 10);
    EXPECT_EQ(s.state, MOTION_RUNNING);
    EXPECT_EQ(s.phase, MOTION_TRANSLATE);
    EXPECT_LT(s.linear, 0.0f);
    EXPECT_NEAR(s.angular, 0.0f, 1e-6);
    EXPECT_LT(s.distance_remaining, 0.0f);
}

TEST(Motion, TranslationProgressIsProjectedOnInitialHeading)
{
    auto m = make();
    motion_start_translate(&m, P(1.0f, 1.0f, kPi / 2), 0.5f, 0);
    const motion_step_t s = motion_step(&m, P(1.0f, 1.25f, kPi / 2), 200);
    EXPECT_NEAR(s.distance_remaining, 0.25f, 1e-5);
}

TEST(Motion, TranslationHeadingCorrectionHasItsOwnLimit)
{
    motion_config_t c = motion_default_config();
    c.translation_heading_w_max = 0.25f;
    auto m = make(c);
    motion_start_translate(&m, P(1, 1, 0), 0.5f, 0);
    const motion_step_t s = motion_step(&m, P(1, 1, 0.5f), 100);
    EXPECT_GT(s.linear, 0.0f);
    EXPECT_NEAR(s.angular, -0.25f, 1e-6);
}

TEST(Motion, StallIsReportedWithinTheWindow)
{
    auto m = make();
    const pose2d_t start = P(1, 1, 0);
    motion_start_translate(&m, start, 0.5f, 10000);
    EXPECT_EQ(motion_step(&m, start, 10590).state, MOTION_RUNNING);
    const motion_step_t blocked = motion_step(&m, start, 10610);
    EXPECT_EQ(blocked.state, MOTION_BLOCKED);
    EXPECT_EQ(blocked.linear, 0.0f);
    EXPECT_EQ(blocked.angular, 0.0f);
    EXPECT_NEAR(blocked.distance_remaining, 0.5f, 1e-6);
    EXPECT_FALSE(motion_active(&m));
}

TEST(Motion, BlockedRotationReportsTheAngleLeft)
{
    auto m = make();
    motion_start_rotate(&m, P(0, 0, 0), 1.0f, 0);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0), 300).state, MOTION_RUNNING);
    const motion_step_t s = motion_step(&m, P(0, 0, 0), 700);
    EXPECT_EQ(s.state, MOTION_BLOCKED);
    EXPECT_NEAR(s.angle_remaining, 1.0f, 1e-6);
}

TEST(Motion, MinimumSpeedHoldsNearTheTarget)
{
    // Near the target the braking speed tends to zero; the command must stay
    // at the minimum speed or the motors (1 rpm steps) would stop short and
    // the stall window would end the motion there.
    const motion_config_t c = motion_default_config();
    auto m = make(c);
    motion_start_rotate(&m, P(0, 0, 0), c.angle_tolerance + 0.0005f, 0);
    const motion_step_t s = motion_step(&m, P(0, 0, 0), 20);
    EXPECT_EQ(s.state, MOTION_RUNNING);
    EXPECT_GE(s.angular, c.w_min - 1e-6f);
    // Linear: the acceleration limit needs two periods to reach v_min.
    motion_start_translate(&m, P(0, 0, 0), c.dist_tolerance + 0.0005f, 100);
    motion_step_t t{};
    for (uint32_t now = 120; now <= 160; now += 20) {
        t = motion_step(&m, P(0, 0, 0), now);
    }
    EXPECT_EQ(t.state, MOTION_RUNNING);
    EXPECT_GE(t.linear, c.v_min - 1e-6f);
}

TEST(Motion, MinimumSpeedHoldsInsideTheToleranceOnceMoving)
{
    // Inside its tolerance a moving phase still aims at the target (ADR-052).
    const motion_config_t c = motion_default_config();
    auto m = make(c);
    motion_start_rotate(&m, P(0, 0, 0), 0.5f, 0);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0), 20).state, MOTION_RUNNING);
    const motion_step_t s = motion_step(&m, P(0, 0, 0.5f - c.angle_tolerance / 2), 40);
    EXPECT_EQ(s.state, MOTION_RUNNING);
    EXPECT_GE(s.angular, c.w_min - 1e-6f);
}

TEST(Motion, AMotionWithinItsToleranceDoesNotMove)
{
    const motion_config_t c = motion_default_config();
    auto m = make(c);
    motion_start_rotate(&m, P(0, 0, 0), c.angle_tolerance / 2, 0);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0), 20).state, MOTION_SUCCEEDED);
    motion_start_translate(&m, P(0, 0, 0), c.dist_tolerance / 2, 0);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0), 20).state, MOTION_SUCCEEDED);
}

TEST(Motion, TranslationStopsOnItsTargetNotAtTheTolerance)
{
    // Braking towards the edge of the tolerance left every motion 15 mm short.
    auto m = make();
    pose2d_t pose = P(0, 0, 0);
    uint32_t now = 0;
    motion_start_translate(&m, pose, 0.5f, now);
    EXPECT_EQ(run(m, pose, now, 500).state, MOTION_SUCCEEDED);
    EXPECT_NEAR(pose.x, 0.5f, 0.001f);
}

TEST(Motion, RotationStopsOnItsTargetNotAtTheTolerance)
{
    auto m = make();
    pose2d_t pose = P(0, 0, 0);
    uint32_t now = 0;
    motion_start_rotate(&m, pose, 1.0f, now);
    EXPECT_EQ(run(m, pose, now, 500).state, MOTION_SUCCEEDED);
    EXPECT_NEAR(pose.theta, 1.0f, 0.002f);
}

TEST(Motion, GotoEndsOnItsTarget)
{
    auto m = make();
    pose2d_t pose = P(0.25f, 1.0f, 0.0f);
    const pose2d_t target = P(0.8f, 1.3f, -1.0f);
    uint32_t now = 0;
    motion_start_goto(&m, pose, target, now);
    EXPECT_EQ(run(m, pose, now, 1000).state, MOTION_SUCCEEDED);
    EXPECT_LE(std::hypot(target.x - pose.x, target.y - pose.y), 0.002f);
    EXPECT_NEAR(odometry_wrap_angle(pose.theta - target.theta), 0.0f, 0.002f);
}

TEST(Motion, GotoEndsOnItsTargetFromAnyDistance)
{
    // Still rolling at the end of its translation, the robot coasted through
    // the final rotation: the farther, the faster, up to 10 mm past.
    for (const float distance : {0.1f, 0.3f, 0.6f, 1.2f, 2.0f}) {
        auto m = make();
        pose2d_t pose = P(0, 0, 0);
        const pose2d_t target = P(0.8f * distance, 0.6f * distance, 2.0f);
        uint32_t now = 0;
        motion_start_goto(&m, pose, target, now);
        EXPECT_EQ(run(m, pose, now, 1000).state, MOTION_SUCCEEDED) << distance;
        EXPECT_LE(std::hypot(target.x - pose.x, target.y - pose.y), 0.002f) << distance;
        EXPECT_NEAR(odometry_wrap_angle(pose.theta - target.theta), 0.0f, 0.002f) << distance;
    }
}

TEST(Motion, BrakingEndsAtRestOnTheTarget)
{
    // Whatever the speed reached, the last command is a creep that two
    // periods of braking stop, not a speed left for the motors to absorb.
    const motion_config_t c = motion_default_config();
    for (const float distance : {0.36f, 1.0f, 2.0f}) {
        auto m = make(c);
        pose2d_t pose = P(0, 0, 0);
        motion_start_translate(&m, pose, distance, 0);
        float last = 0.0f;
        uint32_t now = 0;
        for (motion_step_t s = run(m, pose, now, 1); s.state == MOTION_RUNNING; s = run(m, pose, now, 1)) {
            last = s.linear;
        }
        EXPECT_LE(last, c.v_min + 2 * c.linear_accel_max * 0.02f) << distance;
        EXPECT_NEAR(pose.x, distance, 0.001f);
    }
    for (const float angle : {1.0f, 2.0f, 3.0f}) {
        auto m = make(c);
        pose2d_t pose = P(0, 0, 0);
        motion_start_rotate(&m, pose, angle, 0);
        float last = 0.0f;
        uint32_t now = 0;
        for (motion_step_t s = run(m, pose, now, 1); s.state == MOTION_RUNNING; s = run(m, pose, now, 1)) {
            last = s.angular;
        }
        EXPECT_LE(last, c.w_min + 2 * c.angular_accel_max * 0.02f) << angle;
        EXPECT_NEAR(pose.theta, angle, 0.002f);
    }
}

TEST(Motion, PassingTheTargetWithinTheToleranceIsAnArrival)
{
    // A robot slower to stop than commanded overshoots: it never swings back.
    const motion_config_t c = motion_default_config();
    auto m = make(c);
    motion_start_rotate(&m, P(0, 0, 0), 0.5f, 0);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0), 20).state, MOTION_RUNNING);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0.5f + c.angle_tolerance / 2), 40).state, MOTION_SUCCEEDED);
}

TEST(Motion, AStallWithinTheToleranceIsAnArrival)
{
    // Wheels that no longer turn for the last millimetres: arrived, not blocked.
    const motion_config_t c = motion_default_config();
    auto m = make(c);
    const pose2d_t near = P(0.5f - c.dist_tolerance / 2, 0, 0);
    motion_start_translate(&m, P(0, 0, 0), 0.5f, 0);
    EXPECT_EQ(motion_step(&m, P(0, 0, 0), 20).state, MOTION_RUNNING);
    motion_step_t s{};
    for (uint32_t now = 40; now <= 40 + c.stall_window_ms + 20; now += 20) {
        s = motion_step(&m, near, now);
        if (s.state != MOTION_RUNNING) {
            break;
        }
    }
    EXPECT_EQ(s.state, MOTION_SUCCEEDED);
}

TEST(Motion, GotoGoesFromInitialRotationToTranslation)
{
    auto m = make();
    const pose2d_t start = P(1, 1, 0);
    motion_start_goto(&m, start, P(2, 1, kPi / 2), 0);
    const motion_step_t s = motion_step(&m, start, 10);
    EXPECT_EQ(s.phase, MOTION_TRANSLATE);
    EXPECT_GT(s.linear, 0.0f);
}

TEST(Motion, GotoOnTheSpotOnlyTurns)
{
    auto m = make();
    motion_start_goto(&m, P(1, 1, 0), P(1.01f, 1, 1.0f), 0);
    const motion_step_t s = motion_step(&m, P(1, 1, 0), 20);
    EXPECT_EQ(s.phase, MOTION_ROTATE_FINAL);
    EXPECT_EQ(s.linear, 0.0f);
    EXPECT_GT(s.angular, 0.0f);
}

TEST(Motion, RotationTakesTheShortestWay)
{
    auto m = make();
    pose2d_t pose = P(0, 0, 3.0f);
    uint32_t now = 0;
    motion_start_rotate(&m, pose, 0.5f, now);  // through +pi
    const motion_step_t first = motion_step(&m, pose, 20);
    EXPECT_GT(first.angular, 0.0f);
    const motion_step_t end = run(m, pose, now, 500);
    EXPECT_EQ(end.state, MOTION_SUCCEEDED);
    EXPECT_NEAR(odometry_wrap_angle(pose.theta - 3.5f), 0.0f, 0.02f);
}

TEST(Motion, DirectLegReachesGoalWithAContinuousBoundedCommand)
{
    // The route travels through its old midpoint without braking (ADR-027).
    const motion_config_t c = motion_default_config();
    auto m = make(c);
    pose2d_t pose = P(0.25f, 1.0f, 0.0f);
    const pose2d_t target = P(1.2f, 0.6f, 0.0f);
    motion_start_goto(&m, pose, target, 0);
    float prev_v = 0, prev_w = 0;
    std::vector<float> translating;
    bool passed_midpoint = false;
    bool done = false;
    for (int tick = 1; tick <= 1000; tick++) {
        const motion_step_t s = motion_step(&m, pose, static_cast<uint32_t>(tick * 20));
        if (s.state == MOTION_SUCCEEDED) {
            done = true;
            break;
        }
        ASSERT_EQ(s.state, MOTION_RUNNING);
        EXPECT_LE(std::fabs(s.linear - prev_v), c.linear_accel_max * 0.02f + 1e-6f);
        EXPECT_LE(std::fabs(s.angular - prev_w), c.angular_accel_max * 0.02f + 1e-6f);
        prev_v = s.linear;
        prev_w = s.angular;
        if (s.phase == MOTION_TRANSLATE) {
            translating.push_back(s.linear);
            if (pose.x >= 0.725f) {
                passed_midpoint = true;
                EXPECT_GT(s.linear, 0.0f);
            }
        }
        pose.x += s.linear * std::cos(pose.theta) * 0.02f;
        pose.y += s.linear * std::sin(pose.theta) * 0.02f;
        pose.theta = odometry_wrap_angle(pose.theta + s.angular * 0.02f);
    }
    ASSERT_TRUE(done) << "direct goal did not converge within 20 seconds";
    EXPECT_TRUE(passed_midpoint);
    for (float v : translating) {
        EXPECT_GT(v, 0.0f);
    }
    EXPECT_LE(std::hypot(target.x - pose.x, target.y - pose.y), c.dist_tolerance);
    EXPECT_LE(std::fabs(odometry_wrap_angle(target.theta - pose.theta)), c.angle_tolerance);
    EXPECT_FALSE(motion_active(&m));
}

TEST(Motion, CancelZeroesTheRamp)
{
    auto m = make();
    pose2d_t pose = P(0, 0, 0);
    uint32_t now = 0;
    motion_start_translate(&m, pose, 1.0f, now);
    run(m, pose, now, 25);
    EXPECT_GT(m.last_linear, 0.2f);
    motion_cancel(&m);
    EXPECT_FALSE(motion_active(&m));
    // A new motion starts from zero, never from the cancelled speed.
    motion_start_translate(&m, pose, 1.0f, now);
    const motion_step_t s = motion_step(&m, pose, now + 20);
    EXPECT_LE(s.linear, motion_default_config().linear_accel_max * 0.02f + 1e-6f);
}

TEST(Pose2d, ComposeAndInverse)
{
    const pose2d_t a = P(1.0f, 2.0f, kPi / 2);
    const pose2d_t b = P(0.5f, 0.0f, 0.3f);
    const pose2d_t c = pose2d_compose(a, b);
    EXPECT_NEAR(c.x, 1.0f, 1e-6);
    EXPECT_NEAR(c.y, 2.5f, 1e-6);
    EXPECT_NEAR(c.theta, kPi / 2 + 0.3f, 1e-6);
    const pose2d_t id = pose2d_compose(a, pose2d_inverse(a));
    EXPECT_NEAR(id.x, 0.0f, 1e-6);
    EXPECT_NEAR(id.y, 0.0f, 1e-6);
    EXPECT_NEAR(id.theta, 0.0f, 1e-6);
    // A declaration: the correction that makes the current odometry pose
    // read as the declared table pose.
    const pose2d_t odom = P(0.4f, -0.1f, 1.0f);
    const pose2d_t declared = P(0.25f, 0.25f, 0.0f);
    const pose2d_t got = pose2d_compose(pose2d_compose(declared, pose2d_inverse(odom)), odom);
    EXPECT_NEAR(got.x, declared.x, 1e-6);
    EXPECT_NEAR(got.y, declared.y, 1e-6);
    EXPECT_NEAR(got.theta, declared.theta, 1e-6);
}
