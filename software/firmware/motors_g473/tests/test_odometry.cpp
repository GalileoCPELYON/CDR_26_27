#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <random>
#include <string>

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

// The robot and its sensors: caster wheel speeds (m/s), true heading, and a
// gyro with bias (rad/s), scale error and white noise.
struct Bench {
    odometry_t o = make();
    double theta = 0.0;          // ground truth
    double acc_l = 0, acc_r = 0;
    double bias = 0.0, scale = 0.0, noise = 0.0;
    double left_slip = 0.0;      // fraction of the left caster travel lost
    double sep_error = 0.0;      // true caster separation = kSep * (1 + sep_error)
    double caster_scale = 0.0;   // both casters report (1 + caster_scale) times too much
    double x = 0.0, y = 0.0;     // ground truth position
    std::mt19937 rng{1};

    void drive(double vl, double vr, double seconds)
    {
        const double tpm = kTicks / (kPi * kDiam);
        std::normal_distribution<double> n(0.0, 1.0);
        for (int i = 0; i < static_cast<int>(std::lround(seconds * 1000)); i++) {
            acc_l += vl * 1e-3 * tpm * (1.0 - left_slip) * (1.0 + caster_scale);
            acc_r += vr * 1e-3 * tpm * (1.0 + caster_scale);
            const int dl = static_cast<int>(std::trunc(acc_l));
            const int dr = static_cast<int>(std::trunc(acc_r));
            acc_l -= dl;
            acc_r -= dr;
            const double w = (vr - vl) / (kSep * (1.0 + sep_error));
            const double mid = theta + 0.5 * w * 1e-3;
            x += 0.5 * (vl + vr) * 1e-3 * std::cos(mid);
            y += 0.5 * (vl + vr) * 1e-3 * std::sin(mid);
            theta += w * 1e-3;
            const double meas = w * (1.0 + scale) + bias + noise * n(rng);
            odometry_step(&o, dl, dr, static_cast<float>(meas), true, 1e-3f, 1);
        }
    }
    double heading_error() const { return std::remainder(odometry_theta(&o) - theta, 2 * kPi); }
};

bool positive_definite(const odometry_t &o, int n)
{
    // Cholesky on the leading n x n block.
    double L[ODO_N][ODO_N] = {};
    for (int i = 0; i < n; i++) {
        for (int j = 0; j <= i; j++) {
            double s = o.P[i][j];
            for (int k = 0; k < j; k++) {
                s -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (s <= 0) {
                    return false;
                }
                L[i][i] = std::sqrt(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
    }
    return true;
}
}  // namespace

TEST(Odometry, MetersPerTick)
{
    auto o = make();
    EXPECT_NEAR(o.cfg.meters_per_tick_left, kPi * kDiam / kTicks, 1e-9);
}

TEST(Odometry, StraightLine)
{
    Bench b;
    b.drive(0.5, 0.5, 2.0);
    EXPECT_NEAR(odometry_x(&b.o), 1.0, 1e-3);
    EXPECT_NEAR(odometry_y(&b.o), 0.0, 1e-4);
    EXPECT_NEAR(odometry_theta(&b.o), 0.0, 1e-4);
    EXPECT_FALSE(b.o.divergence);
}

TEST(Odometry, PivotFullTurnReturnsToStart)
{
    Bench b;
    const double v = 0.1;
    b.drive(-v, v, 2 * kPi * (kSep / 2) / v);
    EXPECT_NEAR(odometry_x(&b.o), 0.0, 1e-3);
    EXPECT_NEAR(odometry_y(&b.o), 0.0, 1e-3);
    EXPECT_NEAR(b.heading_error(), 0.0, 0.01);
}

TEST(Odometry, QuarterCircleArc)
{
    Bench b;
    const double R = 0.5, v = 0.3, w = v / R;
    b.drive(w * (R - kSep / 2), w * (R + kSep / 2), (kPi / 2) / w);
    EXPECT_NEAR(odometry_x(&b.o), R, 3e-3);
    EXPECT_NEAR(odometry_y(&b.o), R, 3e-3);
    EXPECT_NEAR(odometry_theta(&b.o), kPi / 2, 5e-3);
}

TEST(Odometry, CasterSlipIsRejectedNotFused)
{
    // The left caster reports 2 % short: the encoder heading drifts. The gate
    // refuses every comparison, so the gyro errors are not corrupted.
    Bench b;
    b.left_slip = 0.02;
    b.drive(0.4, 0.4, 4.0);
    EXPECT_NEAR(odometry_theta(&b.o), 0.0, 1e-4);
    EXPECT_GT(std::fabs(b.o.theta_enc_rad), 0.05);
    EXPECT_GT(b.o.rejections, 15u);
    EXPECT_EQ(b.o.updates, 0u);
    EXPECT_NEAR(odometry_bias(&b.o), 0.0, 1e-6);
}

TEST(Odometry, DivergenceFlagIsStickyUntilReset)
{
    auto o = make();
    // gyro says turning, encoders say straight
    for (int i = 0; i < 1000; i++) {
        odometry_step(&o, 10, 10, 1.0f, true, 1e-3f, 1);
    }
    EXPECT_TRUE(o.divergence);
    odometry_step(&o, 10, 10, 0.0f, true, 1e-3f, 1);
    EXPECT_TRUE(o.divergence);
    odometry_reset(&o, 1.0f, 2.0f, 0.5f);
    EXPECT_FALSE(o.divergence);
    EXPECT_FLOAT_EQ(odometry_x(&o), 1.0f);
    EXPECT_FLOAT_EQ(o.theta_enc_rad, 0.5f);
}

TEST(Odometry, BiasLearnedAtStandstillAndHeadingFrozen)
{
    Bench b;
    b.bias = 0.01;  // rad/s, about 0.57 deg/s, unknown to the filter
    b.drive(0, 0, 10.0);
    EXPECT_NEAR(odometry_bias(&b.o), b.bias, 1e-4);
    EXPECT_NEAR(odometry_theta(&b.o), 0.0, 1e-6) << "a robot at rest must not turn";
    b.drive(0.5, 0.5, 4.0);
    EXPECT_NEAR(b.heading_error(), 0.0, 2e-3);
}

TEST(Odometry, GyroScaleLearnedFromTurns)
{
    // A 3 % sensitivity error is within the MPU6050 tolerance: ten turns
    // would cost 108 degrees uncorrected. Turns both ways, with stops, let
    // the filter tell the scale from the bias.
    Bench b;
    b.scale = 0.03;
    const double v = 0.15, turn = 2 * kPi * (kSep / 2) / v;
    for (int k = 0; k < 10; k++) {
        const double dir = k % 2 ? -1.0 : 1.0;
        b.drive(-dir * v, dir * v, turn);
        b.drive(0, 0, 0.6);
    }
    // The casters bound what can be learned: s is known to about their
    // separation accuracy.
    EXPECT_NEAR(odometry_scale(&b.o), b.scale, 0.002);
    EXPECT_LT(std::fabs(b.heading_error()), 1.0 * kPi / 180);
    EXPECT_GT(b.o.updates, 100u);
    EXPECT_EQ(b.o.rejections, 0u);
}

TEST(Odometry, BiasTrackedWhileDriving)
{
    // A bias that appears during the match (warm-up) and no stop long
    // enough for a zero-velocity update: forward and backward runs separate
    // it from a caster mismatch, turns both ways from the scale.
    Bench b;
    b.bias = 0.004;
    const double quarter = kPi / 2 * (kSep / 2) / 0.1;
    for (int k = 0; k < 10; k++) {
        b.drive(0.4, 0.4, 2.0);
        b.drive(-0.1, 0.1, quarter);
        b.drive(-0.4, -0.4, 2.0);
        b.drive(0.1, -0.1, quarter);
    }
    EXPECT_NEAR(odometry_bias(&b.o), b.bias, 0.001);
    // Uncorrected, 64 s of this bias is 15 degrees.
    EXPECT_LT(std::fabs(b.heading_error()), 1.5 * kPi / 180);
}

TEST(Odometry, CasterErrorsDoNotLeakIntoTheGyro)
{
    // A caster mismatch the filter does not know about (within its prior):
    // the gyro bias must not absorb it.
    Bench b;
    b.left_slip = 0.004;
    for (int k = 0; k < 10; k++) {
        b.drive(0.4, 0.4, 3.0);
        b.drive(-0.4, -0.4, 3.0);
    }
    EXPECT_NEAR(odometry_bias(&b.o), 0.0, 1e-3);
    EXPECT_NEAR(b.o.x[ODO_D], b.left_slip, 0.0015);
}

TEST(Odometry, CovarianceGrowsAndStaysPositive)
{
    Bench b;
    b.drive(0.3, 0.3, 0.5);
    const float p1 = b.o.P[ODO_X][ODO_X];
    const float t1 = b.o.P[ODO_TH][ODO_TH];
    b.drive(0.2, 0.3, 2.0);
    EXPECT_GT(b.o.P[ODO_X][ODO_X], p1);
    EXPECT_GT(b.o.P[ODO_TH][ODO_TH], t1);
    EXPECT_TRUE(positive_definite(b.o, ODO_N));
    for (int i = 0; i < ODO_N; i++) {
        for (int j = 0; j < ODO_N; j++) {
            EXPECT_FLOAT_EQ(b.o.P[i][j], b.o.P[j][i]);
        }
    }
}

TEST(Odometry, HeadingUncertaintyIsHonest)
{
    // Monte Carlo: gyro bias and scale, caster mismatch and separation drawn
    // from the filter's own model, noisy gyro. The heading error must stay within the claimed sigma on
    // average (normalised squared error near 1, never far above).
    const odometry_config_t c = make().cfg;
    std::mt19937 rng(7);
    std::normal_distribution<double> bias(0.0, c.bias0_sigma), scale(0.0, c.scale0_sigma);
    double nees = 0, nees_xy = 0;
    const int runs = 60;
    for (int r = 0; r < runs; r++) {
        Bench b;
        b.rng.seed(static_cast<unsigned>(100 + r));
        b.bias = bias(rng);
        b.scale = scale(rng);
        b.noise = 2.7e-3;  // datasheet noise density at 1 kHz
        // Caster calibration errors drawn from the filter's model too.
        b.left_slip = std::normal_distribution<double>(0.0, c.diff_scale_sigma)(rng);
        b.sep_error = std::normal_distribution<double>(0.0, c.separation_sigma)(rng);
        b.caster_scale = std::normal_distribution<double>(0.0, c.distance_scale_sigma)(rng);
        b.drive(0.3, 0.3, 2.0);
        b.drive(-0.15, 0.15, 3.0);
        b.drive(0.3, 0.25, 4.0);
        const double e = b.heading_error();
        nees += e * e / b.o.P[ODO_TH][ODO_TH];
        // Position: 2 x 2 block.
        const double ex = odometry_x(&b.o) - b.x, ey = odometry_y(&b.o) - b.y;
        const double a = b.o.P[ODO_X][ODO_X], d = b.o.P[ODO_Y][ODO_Y], o = b.o.P[ODO_X][ODO_Y];
        const double det = a * d - o * o;
        nees_xy += (d * ex * ex - 2 * o * ex * ey + a * ey * ey) / det;
    }
    nees /= runs;
    nees_xy /= runs;
    std::printf("position NEES %.2f (2 dof)\n", nees_xy);
    EXPECT_LT(nees_xy, 4.0) << "position covariance overconfident";
    EXPECT_GT(nees_xy, 0.1) << "position covariance uselessly pessimistic";
    RecordProperty("nees", std::to_string(nees));
    std::printf("heading NEES %.2f\n", nees);
    // Known limit: the systematic errors make the filter slightly optimistic
    // (about 1.3 on the heading, 2.7 for 2 dof on 200 runs).
    EXPECT_LT(nees, 2.0) << "the filter is overconfident";
    EXPECT_GT(nees, 0.05) << "the filter is uselessly pessimistic";
}

TEST(Odometry, EncodersCarryTheHeadingWithoutGyro)
{
    auto o = make();
    const float b0 = odometry_bias(&o);
    // Pivot left: right caster forward, left backward, gyro absent.
    for (int i = 0; i < 1000; i++) {
        odometry_step(&o, -4, 4, 0.0f, false, 1e-3f, 1);
    }
    const double expect = 8.0 * 1000 * (kPi * kDiam / kTicks) / kSep;
    EXPECT_NEAR(odometry_theta(&o), expect, 1e-4);
    EXPECT_GT(o.P[ODO_TH][ODO_TH], 0.0f);
    EXPECT_EQ(odometry_bias(&o), b0);
    EXPECT_FALSE(o.divergence);
}

TEST(Odometry, ResetKeepsWhatWasLearnedAboutTheGyro)
{
    Bench b;
    b.bias = 0.01;
    b.drive(0, 0, 5.0);
    b.drive(0.3, 0.3, 1.0);
    const float bias = odometry_bias(&b.o);
    const float pbb = b.o.P[ODO_B][ODO_B];
    odometry_reset(&b.o, 1.0f, 0.5f, 0.2f);
    EXPECT_EQ(odometry_bias(&b.o), bias);
    EXPECT_EQ(b.o.P[ODO_B][ODO_B], pbb);
    EXPECT_EQ(b.o.P[ODO_X][ODO_X], 0.0f);
    EXPECT_EQ(b.o.P[ODO_TH][ODO_B], 0.0f);
    odometry_restart_bias(&b.o);
    EXPECT_EQ(odometry_bias(&b.o), 0.0f);
    EXPECT_FLOAT_EQ(b.o.P[ODO_B][ODO_B], b.o.cfg.bias0_sigma * b.o.cfg.bias0_sigma);
}

TEST(Odometry, CorrectedRate)
{
    auto o = make();
    o.x[ODO_B] = 0.1f;
    o.x[ODO_S] = 0.02f;
    EXPECT_NEAR(odometry_rate(&o, 1.0f), (1.0 - 0.1) / 1.02, 1e-6);
    o.cfg.gyro_sign = -1.0f;
    EXPECT_NEAR(odometry_rate(&o, 1.0f), (-1.0 - 0.1) / 1.02, 1e-6);
}

TEST(Odometry, GyroSignFlipsMounting)
{
    odometry_t o;
    odometry_config_t c = odometry_config_from_geometry(kDiam, kSep, kTicks);
    c.gyro_sign = -1.0f;
    odometry_init(&o, &c);
    odometry_step(&o, 1, 1, 1.0f, true, 0.1f, 100);
    EXPECT_NEAR(odometry_theta(&o), -0.1f, 1e-6);
}

TEST(Odometry, WrapAngle)
{
    EXPECT_NEAR(odometry_wrap_angle(3.5f), 3.5f - 2 * kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(-3.5f), -3.5f + 2 * kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(static_cast<float>(kPi)), kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(static_cast<float>(-kPi)), kPi, 1e-5);
    EXPECT_NEAR(odometry_wrap_angle(20.0f), std::remainder(20.0, 2 * kPi), 1e-4);
}
