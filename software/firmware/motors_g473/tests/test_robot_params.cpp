// The generated header must carry robot.yaml's values; this also proves the
// generation step ran (the build fails without it).
#include <gtest/gtest.h>

extern "C" {
#include "robot_params.h"
}

TEST(RobotParams, GeometryIsPlausible)
{
    EXPECT_GT(ROBOT_ODOM_WHEEL_DIAMETER_M, 0.02f);
    EXPECT_LT(ROBOT_ODOM_WHEEL_DIAMETER_M, 0.2f);
    EXPECT_GT(ROBOT_ODOM_WHEEL_SEPARATION_M, 0.05f);
    EXPECT_LT(ROBOT_ODOM_WHEEL_SEPARATION_M, 0.35f);  // inside the 350 mm chassis
    EXPECT_GT(ROBOT_ODOM_TICKS_PER_REV, 0);
    EXPECT_EQ(ROBOT_ODOM_TICKS_PER_REV % 4, 0) << "quadrature x4 count";
    EXPECT_GT(ROBOT_DRIVE_WHEEL_RADIUS_M, 0.01f);
}

TEST(RobotParams, ProfilesAreCoherent)
{
    EXPECT_LT(ROBOT_MOTION_V_MIN, ROBOT_MOTION_V_MAX);
    EXPECT_LT(ROBOT_MOTION_W_MIN, ROBOT_MOTION_W_MAX);
    EXPECT_LE(ROBOT_DOCKING_APPROACH_SPEED, ROBOT_MOTION_V_MAX);
    // A contact is recognized sooner than an obstacle stalls a motion.
    EXPECT_LT(ROBOT_DOCKING_CONTACT_WINDOW, ROBOT_MOTION_STALL_WINDOW);
}
