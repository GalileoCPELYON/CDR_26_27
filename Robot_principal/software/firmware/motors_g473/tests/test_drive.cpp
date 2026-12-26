#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

extern "C" {
#include "core/drive.h"
}

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr float kR = 0.035f;
constexpr float kL = 0.22f;

drive_t make()
{
    drive_t d;
    const drive_config_t c = drive_default_config(kR, kL);
    drive_init(&d, &c);
    return d;
}

// Wheels whose real radius differs from the configuration: the robot runs
// at what the rpm really give, measured perfectly.
struct Plant {
    double radius_scale = 1.0;
    double v = 0, w = 0;
    void apply(const drive_output_t &o)
    {
        const double rl = o.left_rpm / 60.0 * 2 * kPi * kR * radius_scale;
        const double rr = o.right_rpm / 60.0 * 2 * kPi * kR * radius_scale;
        v = 0.5 * (rl + rr);
        w = (rr - rl) / kL;
    }
};
}  // namespace

TEST(Drive, KinematicsOfAStraightLineAndAPivot)
{
    const drive_config_t c = drive_default_config(kR, kL);
    float l, r;
    drive_kinematics(&c, 0.2f, 0.0f, &l, &r);
    EXPECT_NEAR(l, 0.2 / (2 * kPi * kR) * 60, 1e-3);
    EXPECT_FLOAT_EQ(l, r);
    drive_kinematics(&c, 0.0f, 1.0f, &l, &r);
    EXPECT_NEAR(r, 0.11 / (2 * kPi * kR) * 60, 1e-3);
    EXPECT_FLOAT_EQ(l, -r);
}

TEST(Drive, FeedforwardAloneWhenMeasurementMatches)
{
    auto d = make();
    // The measure of a period answers the command sent the period before.
    drive_step(&d, 0.3f, 0.5f, 0.0f, 0.0f, 0.02f);
    const drive_output_t o = drive_step(&d, 0.3f, 0.5f, 0.3f, 0.5f, 0.02f);
    float l, r;
    drive_kinematics(&d.cfg, 0.3f, 0.5f, &l, &r);
    EXPECT_EQ(o.left_rpm, std::lround(l));
    EXPECT_EQ(o.right_rpm, std::lround(r));
    EXPECT_EQ(o.saturated, 0);
}

TEST(Drive, IntegratorRemovesAWheelRadiusError)
{
    auto d = make();
    Plant p;
    p.radius_scale = 0.95;  // worn or soft tyres, 5 % small
    for (int i = 0; i < 150; i++) {  // 3 s at 50 Hz
        p.apply(drive_step(&d, 0.3f, 0.2f, static_cast<float>(p.v), static_cast<float>(p.w), 0.02f));
    }
    // Residual: the 1 rpm quantisation of the SERVO42D speed command.
    EXPECT_NEAR(p.v, 0.3, 0.004);
    EXPECT_NEAR(p.w, 0.2, 0.03);
}

TEST(Drive, ARampIsNotAGainErrorAndEndsAtItsSpeed)
{
    auto d = make();
    Plant p;
    // Accelerated to a cap, as the motion law does: each period measures the
    // speed the previous command gave, exactly.
    drive_output_t o{};
    float v = 0.0f;
    for (int i = 0; i < 100; i++) {
        v = std::min(v + 0.4f * 0.02f, 0.2f);
        const double measured = p.v;
        o = drive_step(&d, v, 0.0f, static_cast<float>(measured), 0.0f, 0.02f);
        p.apply(o);
        // Never past the commanded speed by more than the 1 rpm quantisation.
        EXPECT_LE(p.v, v + 2 * kPi * kR / 60 + 1e-6) << i;
    }
    EXPECT_NEAR(d.i_v, 0.0f, 1e-3f);
}

TEST(Drive, ZeroCommandIsAStopAndClearsTheIntegrators)
{
    auto d = make();
    for (int i = 0; i < 50; i++) {
        drive_step(&d, 0.3f, 0.0f, 0.25f, 0.0f, 0.02f);
    }
    EXPECT_GT(d.i_v, 0.0f);
    const drive_output_t o = drive_step(&d, 0.0f, 0.0f, 0.3f, 0.0f, 0.02f);
    EXPECT_EQ(o.left_rpm, 0);
    EXPECT_EQ(o.right_rpm, 0);
    EXPECT_EQ(d.i_v, 0.0f);
}

TEST(Drive, TheSpeedFromBeforeAResetIsNoError)
{
    // Stopped on the move and sent another way at once: the first measure is
    // still the old speed, which answers no command.
    auto d = make();
    for (int i = 0; i < 10; i++) {
        drive_step(&d, -0.12f, 0.0f, -0.12f, 0.0f, 0.02f);
    }
    drive_reset(&d);
    const drive_output_t o = drive_step(&d, -0.01f, -0.08f, -0.12f, 0.0f, 0.02f);
    float l, r;
    drive_kinematics(&d.cfg, -0.01f, -0.08f, &l, &r);
    EXPECT_EQ(o.left_rpm, std::lround(l));
    EXPECT_EQ(o.right_rpm, std::lround(r));
    EXPECT_EQ(d.i_v, 0.0f);
    EXPECT_EQ(d.i_w, 0.0f);
}

TEST(Drive, SaturationKeepsTheCurvatureAndFreezesTheIntegrators)
{
    auto d = make();
    // 2 m/s is far above max_rpm; the robot does not move (stalled).
    drive_output_t o{};
    for (int i = 0; i < 100; i++) {
        o = drive_step(&d, 2.0f, 2.0f, 0.0f, 0.0f, 0.02f);
    }
    EXPECT_EQ(o.saturated, 1);
    EXPECT_EQ(std::max(std::abs(o.left_rpm), std::abs(o.right_rpm)), d.cfg.max_rpm);
    EXPECT_NEAR(o.w_ref / o.v_ref, 1.0f, 1e-5f);  // same ratio as commanded
    EXPECT_EQ(d.i_v, 0.0f);
    EXPECT_EQ(d.i_w, 0.0f);
}

TEST(Drive, IntegratorsAreBounded)
{
    auto d = make();
    // Commanded slowly, measured zero (wheels slipping on a wall).
    for (int i = 0; i < 1000; i++) {
        drive_step(&d, 0.05f, 0.1f, 0.0f, 0.0f, 0.02f);
    }
    EXPECT_FLOAT_EQ(d.i_v, d.cfg.i_limit_v);
    EXPECT_FLOAT_EQ(d.i_w, d.cfg.i_limit_w);
}
