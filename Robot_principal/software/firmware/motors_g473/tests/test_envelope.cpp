// The error envelope of the table pose against the errors it bounds: a
// caster scale, a gyro bias and a gyro scale, each at its configured bound.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

extern "C" {
#include "core/envelope.h"
}

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.02;

struct Segment {
    double v, w, seconds;
};

// Drive a robot whose sensors err by f, b and g; return the largest margin
// envelope - |error| seen (negative: the envelope missed the error).
double worst_margin(const envelope_config_t &cfg, const std::vector<Segment> &path, double sign,
                    envelope_t *out = nullptr)
{
    envelope_t e;
    envelope_set(&e, &cfg, 0.01f, 0.01f, 0.01f);
    double tx = 0, ty = 0, tth = 0;            // truth
    double ex = 0, ey = 0, eth = 0.01 * sign;  // estimate, starting at its bound
    double t = 0, worst = 1e9;
    for (const Segment &s : path) {
        for (double k = 0; k < s.seconds; k += kDt) {
            t += kDt;
            const double dth = s.w * kDt;
            tth += dth;
            tx += s.v * kDt * std::cos(tth);
            ty += s.v * kDt * std::sin(tth);
            const double edth = dth * (1 + sign * cfg.rotation_fraction) + sign * cfg.heading_rate * kDt;
            const double step = s.v * kDt * (1 + sign * cfg.distance_fraction);
            const double before[2] = {ex, ey};
            eth += edth;
            ex += step * std::cos(eth);
            ey += step * std::sin(eth);
            envelope_advance(&e, static_cast<float>(ex - before[0]), static_cast<float>(ey - before[1]),
                             static_cast<float>(edth), static_cast<float>(kDt));
            worst = std::min({worst, e.x - std::abs(ex - tx), e.y - std::abs(ey - ty),
                              e.theta - std::abs(std::remainder(eth - tth, 2 * kPi))});
        }
    }
    if (out != nullptr) {
        *out = e;
    }
    return worst;
}

const std::vector<Segment> kLap = {
    {0.0, 1.0, 1.57}, {0.4, 0.0, 5.0}, {0.0, -1.0, 1.57}, {0.4, 0.0, 3.0},
    {0.0, -2.0, 1.57}, {0.4, 0.0, 5.0}, {0.0, 1.0, 1.57}, {0.3, 0.2, 4.0},
};

}  // namespace

TEST(Envelope, StartsFromTheDeclaredBounds)
{
    const envelope_config_t cfg = envelope_default_config();
    envelope_t e;
    envelope_set(&e, &cfg, 0.02f, 0.03f, 0.04f);
    EXPECT_FLOAT_EQ(e.x, 0.02f);
    EXPECT_FLOAT_EQ(e.y, 0.03f);
    EXPECT_FLOAT_EQ(e.theta, 0.04f);
    envelope_unknown(&e, &cfg);
    EXPECT_FLOAT_EQ(e.x, ENVELOPE_UNKNOWN_M);
    EXPECT_NEAR(e.theta, kPi, 1e-6);
}

TEST(Envelope, ContainsSystematicErrorsAtTheirBounds)
{
    const envelope_config_t cfg = envelope_default_config();
    // At its bound, the heading error meets the envelope exactly: float rounding.
    EXPECT_GE(worst_margin(cfg, kLap, +1.0), -1e-6);
    EXPECT_GE(worst_margin(cfg, kLap, -1.0), -1e-6);
}

TEST(Envelope, HeadingGrowsWithTimeAndRotationOnly)
{
    const envelope_config_t cfg = envelope_default_config();
    envelope_t e;
    envelope_set(&e, &cfg, 0.01f, 0.01f, 0.01f);
    for (int k = 0; k < 500; k++) {
        envelope_advance(&e, 0.0f, 0.0f, 0.0f, 0.02f);  // ten seconds parked
    }
    const double lost = 1.0 / (1.0 - cfg.rotation_fraction);
    EXPECT_NEAR(e.theta, 0.01 + cfg.heading_rate * 10.0 * lost, 1e-5);
    EXPECT_FLOAT_EQ(e.x, 0.01f) << "parked, the position bound holds";
    envelope_advance(&e, 0.0f, 0.0f, static_cast<float>(2 * kPi), 0.0f);
    EXPECT_NEAR(e.theta, 0.01 + (cfg.heading_rate * 10.0 + cfg.rotation_fraction * 2 * kPi) * lost, 1e-5);
    for (int k = 0; k < 1000; k++) {
        envelope_advance(&e, 0.0f, 0.0f, 10.0f, 1.0f);
    }
    EXPECT_NEAR(e.theta, kPi, 1e-5) << "never beyond half a turn";
}

TEST(Envelope, AnOutAndBackLargelyCancels)
{
    const envelope_config_t cfg = envelope_default_config();
    const std::vector<Segment> out_and_back = {{0.4, 0.0, 5.0}, {0.0, 2.0, 1.5708}, {0.4, 0.0, 5.0}};
    envelope_t e;
    EXPECT_GE(worst_margin(cfg, out_and_back, +1.0, &e), -1e-6);
    const double path_bound = 4.0 * (cfg.distance_fraction + e.theta * (1 + cfg.distance_fraction));
    EXPECT_LT(e.x - 0.01, 0.5 * path_bound) << "systematic errors are bounded by where the robot went";
}

TEST(Envelope, ARecentringKeepsEveryPositionAdmittedBefore)
{
    // A sensorless contact moved the pose: the bounds widen by the shift, and
    // grow from there as before (ADR-022).
    const envelope_config_t cfg = envelope_default_config();
    envelope_t e;
    envelope_set(&e, &cfg, 0.02f, 0.02f, 0.03f);
    envelope_advance(&e, 0.5f, 0.0f, 0.0f, 2.0f);
    const float x = e.x, y = e.y, theta = e.theta;
    envelope_recenter(&e, -0.03f, 0.0f, 0.05f);
    EXPECT_FLOAT_EQ(e.x, x + 0.03f);
    EXPECT_FLOAT_EQ(e.y, y);
    EXPECT_FLOAT_EQ(e.theta, theta + 0.05f);
    envelope_advance(&e, 0.1f, 0.0f, 0.0f, 0.5f);
    EXPECT_GT(e.x, x + 0.03f);
    EXPECT_EQ(e.cfg.distance_fraction, cfg.distance_fraction);
}
