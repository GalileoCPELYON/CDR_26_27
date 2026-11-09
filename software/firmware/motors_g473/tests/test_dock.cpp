// The board judges a contact (ADR-020, ADR-022, ADR-053, ADR-065).
#include <gtest/gtest.h>

#include <cmath>

extern "C" {
#include "core/dock.h"
}

namespace {
constexpr float kPi = 3.14159265358979f;

// The west edge: backing towards -x, facing +x, the reference point 0.125 m
// from it with the rear face flush.
const dock_contact_t kWest = {DOCK_AXIS_X, 0.125f, 0.0f, 0.3f, 1.7f};
// The north edge of a 2 m wide table: backing towards +y, facing -y.
const dock_contact_t kNorth = {DOCK_AXIS_Y, 1.875f, -kPi / 2, 0.3f, 2.7f};
}  // namespace

TEST(Dock, ApproachIsTheBelievedDistanceBackwardsNeverAway)
{
    EXPECT_NEAR(dock_remaining_approach(&kWest, pose2d_t{0.5f, 1.0f, 0.0f}), 0.375f, 1e-6f);
    EXPECT_NEAR(dock_remaining_approach(&kNorth, pose2d_t{1.0f, 1.5f, 0.0f}), 0.375f, 1e-6f);
    // Believed at or beyond the edge: push, never move away.
    EXPECT_EQ(dock_remaining_approach(&kWest, pose2d_t{0.1f, 1.0f, 0.0f}), 0.0f);
    const dock_config_t d = dock_default_config();
    EXPECT_NEAR(dock_budget(&d, &kWest, pose2d_t{0.5f, 1.0f, 0.0f}), 0.375f + d.contact_margin, 1e-6f);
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

TEST(Dock, ThePivotMovesTheFreeSwitchNoFasterThanTheApproach)
{
    const dock_config_t d = dock_default_config();
    const motion_config_t base = motion_default_config();
    const motion_config_t approach = dock_approach_config(&base, &d);
    const motion_config_t pivot = dock_pivot_config(&approach, &d);
    EXPECT_LE(pivot.w_max * 2.0f * d.switch_y, d.approach_speed + 1e-6f);
    EXPECT_LE(pivot.w_min, pivot.w_max);
    EXPECT_EQ(pivot.stall_window_ms, approach.stall_window_ms);
}

TEST(Dock, BothSwitchesNearTheEdgeConfirmTheContact)
{
    const dock_config_t d = dock_default_config();
    const float at = 0.125f + d.trigger_reach;
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{at, 1.0f, 0.0f}, DOCK_END_SWITCHES), DOCK_CONFIRMED);
    // Anything flat pressed away from the edge, outside the span or askew is not the edge.
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{at + d.max_contact_error + 0.01f, 1.0f, 0.0f}, DOCK_END_SWITCHES),
              DOCK_UNCONFIRMED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{at, 1.8f, 0.0f}, DOCK_END_SWITCHES), DOCK_UNCONFIRMED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{at, 1.0f, d.max_heading_error + 0.01f}, DOCK_END_SWITCHES),
              DOCK_UNCONFIRMED);
    // One switch alone is never a contact.
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{at, 1.0f, 0.0f}, DOCK_END_ONE_SWITCH), DOCK_UNCONFIRMED);
}

TEST(Dock, SilentSwitchesFallBackOnTheStall)
{
    const dock_config_t d = dock_default_config();
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.0f, 0.0f}, DOCK_END_STALL), DOCK_INFERRED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.0f, 0.0f}, DOCK_END_BUDGET), DOCK_NO_CONTACT);
    // Too early, outside the span, askew.
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.125f + d.max_contact_error + 0.01f, 1.0f, 0.0f}, DOCK_END_STALL),
              DOCK_UNCONFIRMED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.8f, 0.0f}, DOCK_END_STALL), DOCK_UNCONFIRMED);
    EXPECT_EQ(dock_judge(&d, &kWest, pose2d_t{0.15f, 1.0f, -d.max_heading_error - 0.01f}, DOCK_END_STALL),
              DOCK_UNCONFIRMED);
}

TEST(Dock, AContactPinsAcrossAndHeadingNeverAlong)
{
    const dock_config_t d = dock_default_config();
    const pose2d_t west = dock_corrected(&d, &kWest, pose2d_t{0.16f, 1.02f, 0.1f}, DOCK_INFERRED);
    EXPECT_FLOAT_EQ(west.x, 0.125f);
    EXPECT_FLOAT_EQ(west.y, 1.02f);
    EXPECT_FLOAT_EQ(west.theta, 0.0f);
    const pose2d_t north = dock_corrected(&d, &kNorth, pose2d_t{1.3f, 1.86f, -1.5f}, DOCK_INFERRED);
    EXPECT_FLOAT_EQ(north.x, 1.3f);
    EXPECT_FLOAT_EQ(north.y, 1.875f);
    EXPECT_FLOAT_EQ(north.theta, -kPi / 2);
}

TEST(Dock, TriggeredSwitchesLeaveTheFaceShortOfTheEdge)
{
    const dock_config_t d = dock_default_config();
    const pose2d_t west = dock_corrected(&d, &kWest, pose2d_t{0.13f, 1.02f, 0.01f}, DOCK_CONFIRMED);
    EXPECT_FLOAT_EQ(west.x, 0.125f + d.trigger_reach);
    EXPECT_FLOAT_EQ(west.y, 1.02f);
    const pose2d_t north = dock_corrected(&d, &kNorth, pose2d_t{1.3f, 1.86f, -1.5f}, DOCK_CONFIRMED);
    EXPECT_FLOAT_EQ(north.y, 1.875f - d.trigger_reach);
    // What the switches measure is tighter than what the window admits.
    EXPECT_LT(dock_confirmed_across_bound(&d), d.max_contact_error);
    EXPECT_LT(dock_confirmed_heading_bound(&d), d.max_heading_error);
}
