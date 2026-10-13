// Ported from galileo_hal_sim/test/test_recalibration.py: the board judges a
// contact with the semantics the simulated HAL was accepted with (ADR-053).
#include <gtest/gtest.h>

#include <cmath>

extern "C" {
#include "core/dock.h"
}

namespace {
constexpr float kPi = 3.14159265358979f;

// The west edge: pushing towards -x, the reference point 0.125 m from it.
const dock_contact_t kWest = {DOCK_AXIS_X, 0.125f, kPi, 0.3f, 1.7f};
// The north edge of a 2 m wide table: pushing towards +y.
const dock_contact_t kNorth = {DOCK_AXIS_Y, 1.875f, kPi / 2, 0.3f, 2.7f};
}  // namespace

TEST(Dock, ApproachIsTheBelievedDistanceNeverABackwardOne)
{
    EXPECT_NEAR(dock_remaining_approach(&kWest, pose2d_t{0.5f, 1.0f, kPi}), 0.375f, 1e-6f);
    EXPECT_NEAR(dock_remaining_approach(&kNorth, pose2d_t{1.0f, 1.5f, 0.0f}), 0.375f, 1e-6f);
    // Believed at or beyond the edge: push, never reverse.
    EXPECT_EQ(dock_remaining_approach(&kWest, pose2d_t{0.1f, 1.0f, kPi}), 0.0f);
    const dock_config_t d = dock_default_config();
    EXPECT_NEAR(dock_budget(&d, &kWest, pose2d_t{0.5f, 1.0f, kPi}), 0.375f + d.contact_margin, 1e-6f);
}

TEST(Dock, TheApproachIsSlowAndRecognizesAShortStall)
{
    const dock_config_t d = dock_default_config();
    const motion_config_t base = motion_default_config();
    const motion_config_t c = dock_approach_config(&base, &d);
    EXPECT_EQ(c.v_max, d.approach_speed);
    EXPECT_LE(c.v_min, c.v_max);
    EXPECT_EQ(c.stall_window_ms, d.contact_window_ms);
    EXPECT_EQ(c.min_linear_progress, d.contact_progress);
    EXPECT_EQ(c.w_max, base.w_max);
    // A free approach travels several times its progress within the window,
    // or free travel would read as a contact.
    EXPECT_GT(d.approach_speed * static_cast<float>(d.contact_window_ms) * 1e-3f, 2.0f * d.contact_progress);
}

TEST(Dock, OnlyAStallNearTheEdgeIsTheEdge)
{
    const dock_config_t d = dock_default_config();
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.0f, kPi}, true), DOCK_INFERRED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.0f, kPi}, false), DOCK_NO_CONTACT);
    // Too early, outside the span, askew.
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.125f + d.max_contact_error + 0.01f, 1.0f, kPi}, true),
              DOCK_UNCONFIRMED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.8f, kPi}, true), DOCK_UNCONFIRMED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.0f, kPi - d.max_heading_error - 0.01f}, true),
              DOCK_UNCONFIRMED);
}

TEST(Dock, AContactPinsAcrossAndHeadingNeverAlong)
{
    const pose2d_t west = dock_corrected(&kWest, pose2d_t{0.16f, 1.02f, 3.0f});
    EXPECT_FLOAT_EQ(west.x, 0.125f);
    EXPECT_FLOAT_EQ(west.y, 1.02f);
    EXPECT_NEAR(std::fabs(west.theta), kPi, 1e-6f);
    const pose2d_t north = dock_corrected(&kNorth, pose2d_t{1.3f, 1.86f, 1.5f});
    EXPECT_FLOAT_EQ(north.x, 1.3f);
    EXPECT_FLOAT_EQ(north.y, 1.875f);
    EXPECT_FLOAT_EQ(north.theta, kPi / 2);
}
