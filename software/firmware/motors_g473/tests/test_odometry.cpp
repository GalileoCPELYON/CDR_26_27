#include <gtest/gtest.h>

#include <cmath>

extern "C" {
#include "core/odometry.h"
}

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr float kDiam = 0.060f;
constexpr float kSep = 0.200f;
constexpr int kTicks = 8000;

odometry_t make()
{
    odometry_t o;
    odometry_config_t c = odometry_config_from_geometry(kDiam, kSep, kTicks);
    odometry_init(&o, &c);
    return o;
}

// Drive with wheel speeds (m/s) for a duration; gyro reads the true rate.
void drive(odometry_t &o, double vl, double vr, double seconds, double bias = 0.0)
{
    const double tpm = kTicks / (kPi * kDiam);
    double acc_l = 0, acc_r = 0;
    for (int i = 0; i < static_cast<int>(seconds * 1000); i++) {
        acc_l += vl * 1e-3 * tpm;
        acc_r += vr * 1e-3 * tpm;
        const int dl = static_cast<int>(std::trunc(acc_l));
        const int dr = static_cast<int>(std::trunc(acc_r));
        acc_l -= dl;
        acc_r -= dr;
        const double w = (vr - vl) / kSep;
        odometry_step(&o, dl, dr, static_cast<float>(w + bias), 1e-3f, 1);
    }
}
}  // namespace

TEST(Odometry, MetersPerTick)
{
    auto o = make();
    EXPECT_NEAR(o.cfg.meters_per_tick_left, kPi * kDiam / kTicks, 1e-9);
}

TEST(Odometry, StraightLine)
{
    auto o = make();
    drive(o, 0.5, 0.5, 2.0);
    EXPECT_NEAR(o.x_m, 1.0, 1e-3);
    EXPECT_NEAR(o.y_m, 0.0, 1e-4);
    EXPECT_NEAR(o.theta_rad, 0.0, 1e-4);
    EXPECT_FALSE(o.divergence);
}

TEST(Odometry, PivotFullTurnReturnsToStart)
{
    auto o = make();
    const double v = 0.1;
    const double t = 2 * kPi * (kSep / 2) / v;  // one full turn
    drive(o, -v, v, t);
    EXPECT_NEAR(o.x_m, 0.0, 1e-3);
    EXPECT_NEAR(o.y_m, 0.0, 1e-3);
    EXPECT_NEAR(std::fabs(odometry_wrap_angle(o.theta_rad)), 0.0, 0.01);
}

TEST(Odometry, QuarterCircleArc)
{
    auto o = make();
    const double R = 0.5, v = 0.3, w = v / R;
    const double vl = w * (R - kSep / 2), vr = w * (R + kSep / 2);
    drive(o, vl, vr, (kPi / 2) / w);
    EXPECT_NEAR(o.x_m, R, 3e-3);
    EXPECT_NEAR(o.y_m, R, 3e-3);
    EXPECT_NEAR(o.theta_rad, kPi / 2, 5e-3);
}

TEST(Odometry, GyroIsThePrimaryHeading)
{
    // The left caster slips (reports 2 % short): the encoder heading drifts,
    // the gyro heading does not.
    auto o = make();
    const double tpm = kTicks / (kPi * kDiam);
    double acc_l = 0, acc_r = 0;
    for (int i = 0; i < 4000; i++) {
        acc_l += 0.4 * 1e-3 * tpm * 0.98;
        acc_r += 0.4 * 1e-3 * tpm;
        const int dl = static_cast<int>(acc_l);
        const int dr = static_cast<int>(acc_r);
        acc_l -= dl;
        acc_r -= dr;
        odometry_step(&o, dl, dr, 0.0f, 1e-3f, 1);
    }
    EXPECT_NEAR(o.theta_rad, 0.0, 1e-4);
    EXPECT_GT(std::fabs(o.theta_enc_rad), 0.05);
}

TEST(Odometry, DivergenceFlagIsStickyUntilReset)
{
    auto o = make();
    // gyro says turning, encoders say straight
    for (int i = 0; i < 1000; i++) {
        odometry_step(&o, 10, 10, 1.0f, 1e-3f, 1);
    }
    EXPECT_TRUE(o.divergence);
    drive(o, 0.2, 0.2, 0.1);
    EXPECT_TRUE(o.divergence);
    odometry_reset(&o, 1.0f, 2.0f, 0.5f);
    EXPECT_FALSE(o.divergence);
    EXPECT_FLOAT_EQ(o.x_m, 1.0f);
    EXPECT_FLOAT_EQ(o.theta_enc_rad, 0.5f);
}

TEST(Odometry, BiasLearnedAtStandstillAndHeadingFrozen)
{
    auto o = make();
    const float bias = 0.01f;  // rad/s, about 0.57 deg/s
    for (int i = 0; i < 10000; i++) {
        odometry_step(&o, 0, 0, bias, 1e-3f, 1);
    }
    EXPECT_NEAR(o.gyro_bias_rad_s, bias, 1e-4);
    EXPECT_NEAR(o.theta_rad, 0.0, 1e-6) << "a robot at rest must not turn";
    // Then a straight run with the same bias keeps the heading.
    drive(o, 0.5, 0.5, 4.0, bias);
    EXPECT_NEAR(o.theta_rad, 0.0, 2e-3);
}

TEST(Odometry, GyroSignFlipsMounting)
{
    odometry_t o;
    odometry_config_t c = odometry_config_from_geometry(kDiam, kSep, kTicks);
    c.gyro_sign = -1.0f;
    odometry_init(&o, &c);
    odometry_step(&o, 1, 1, 1.0f, 0.1f, 100);
    EXPECT_NEAR(o.theta_rad, -0.1f, 1e-6);
}

TEST(Odometry, WrapAngle)
{
    EXPECT_NEAR(odometry_wrap_angle(3.5f), 3.5f - 2 * kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(-3.5f), -3.5f + 2 * kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(static_cast<float>(kPi)), kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(static_cast<float>(-kPi)), kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(20.0f), std::remainder(20.0, 2 * kPi), 1e-4);
}
