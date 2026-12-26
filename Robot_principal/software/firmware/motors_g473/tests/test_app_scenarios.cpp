// End-to-end scenarios: the real application drives simulated motors, the
// simulated robot moves, and the firmware's own odometry is checked against
// the ground truth.
#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "sim_robot.h"

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TEST(Scenario, HealthyBoardPassesTheSelfTest)
{
    SimRobot r;
    r.boot();
    r.run_ms(700);
    EXPECT_EQ(selftest_fail_mask(&r.app.selftest), 0u) << r.uart;
    EXPECT_NE(r.uart.find("IMU_ID         PASS"), std::string::npos) << r.uart;
    EXPECT_NE(r.uart.find("MKS_LEFT       PASS"), std::string::npos) << r.uart;
    EXPECT_EQ(r.app.led_mode, LED_IDLE);
    EXPECT_NEAR(r.app.imu.gyro_bias_dps[2], r.gyro_bias_dps, 0.02);
}

TEST(Scenario, MotorsStayStillUntilEnabled)
{
    SimRobot r;
    r.boot();
    r.command("spd all 300");
    r.run_ms(1000);
    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_FALSE(r.mks.servos[0].enabled);
}

TEST(Scenario, StraightRunOdometryMatchesGroundTruth)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.command("lease 5000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd all 120 230");  // 120 rpm -> 0.44 m/s with 35 mm wheels
    r.run_ms(3000);
    r.command("stop");
    r.run_ms(800);
    ASSERT_GT(r.x, 1.0) << r.uart;
    EXPECT_NEAR(odometry_x(&r.app.odo), r.x, 0.002 * r.x + 1e-3);
    EXPECT_NEAR(odometry_y(&r.app.odo), r.y, 2e-3);
    EXPECT_NEAR(odometry_theta(&r.app.odo), r.theta, 2e-3);
    EXPECT_FALSE(r.app.odo.divergence);
}

TEST(Scenario, PivotWithGyroBiasKeepsHeading)
{
    SimRobot r;
    r.gyro_bias_dps = 0.6;
    r.boot();
    r.run_ms(600);
    r.command("lease 10000");
    r.command("en all 1");
    r.run_ms(50);
    // Left backwards, right forwards: pivot to the left.
    r.command("spd l -60 230");
    r.command("spd r 60 230");
    r.run_ms(4000);
    r.command("stop");
    r.run_ms(1000);
    ASSERT_GT(std::fabs(r.theta), 1.0);
    const double err = std::remainder(odometry_theta(&r.app.odo) - r.theta, 2 * kPi);
    EXPECT_NEAR(err, 0.0, 0.01) << "heading error in rad";
    EXPECT_NEAR(odometry_x(&r.app.odo), r.x, 0.005);
}

TEST(Scenario, LeaseExpiryStopsTheMotors)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.command("lease 500");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd all 100 0");
    r.run_ms(300);
    EXPECT_NE(r.mks.servos[0].rpm, 0.0);
    EXPECT_EQ(r.app.led_mode, LED_DRIVING);
    r.run_ms(400);
    EXPECT_EQ(r.mks.servos[0].target_rpm, 0.0);
    EXPECT_EQ(r.mks.servos[1].target_rpm, 0.0);
    EXPECT_NE(r.uart.find("lease expired"), std::string::npos);
    EXPECT_EQ(r.app.lease.expirations, 1u);
}

TEST(Scenario, SilentMotorFailsTheSelfTestAndBlinksItsCode)
{
    SimRobot r;
    r.mks.servos[1].powered = false;
    r.boot();
    r.run_ms(700);
    EXPECT_EQ(r.app.selftest.verdict[ST_MKS_RIGHT], ST_FAIL);
    EXPECT_EQ(r.app.led_mode, LED_FAULT);
    EXPECT_EQ(selftest_first_failure(&r.app.selftest), static_cast<unsigned>(ST_MKS_RIGHT) + 1);
}

TEST(Scenario, UsbOnlyPowerSkipsTheMotors)
{
    SimRobot r;
    r.vbat_v = 0.1;
    r.mks.servos[0].powered = false;
    r.mks.servos[1].powered = false;
    r.boot();
    r.run_ms(700);
    EXPECT_EQ(r.app.selftest.verdict[ST_VBAT], ST_SKIP);
    EXPECT_EQ(r.app.selftest.verdict[ST_MKS_LEFT], ST_SKIP);
    EXPECT_EQ(selftest_fail_mask(&r.app.selftest), 0u) << r.uart;
}

TEST(Scenario, MissingImuIsReportedAndEncodersTakeTheHeading)
{
    SimRobot r;
    r.mpu.absent = true;
    r.boot();
    r.run_ms(600);
    EXPECT_EQ(r.app.selftest.verdict[ST_IMU_ID], ST_FAIL);
    r.command("lease 5000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd l 40 230");
    r.command("spd r 80 230");
    r.run_ms(3000);
    EXPECT_NEAR(odometry_theta(&r.app.odo), r.theta, 0.01);
    EXPECT_NEAR(odometry_x(&r.app.odo), r.x, 0.01);
}

TEST(Scenario, ImuLostDuringARunFallsBackWithoutAJump)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.command("lease 8000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd l 50 230");
    r.command("spd r 80 230");
    r.run_ms(1500);
    r.mpu.fail_reads_after = 0;  // cable pulled
    r.run_ms(1500);
    EXPECT_FALSE(r.app.imu_ok);
    EXPECT_NE(r.uart.find("IMU lost"), std::string::npos);
    EXPECT_NEAR(odometry_theta(&r.app.odo), r.theta, 0.02);
}

TEST(Scenario, CasterSlipRaisesTheDivergenceFlag)
{
    SimRobot r;
    r.left_slip = 0.05;
    r.boot();
    r.run_ms(600);
    r.command("lease 10000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd all 150 230");
    r.run_ms(6000);
    EXPECT_TRUE(r.app.odo.divergence);
    // The gyro heading stays right.
    EXPECT_NEAR(odometry_theta(&r.app.odo), r.theta, 0.005);
}

TEST(Scenario, IndexPulsesValidateBothEncoders)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.command("lease 5000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd all 150 230");
    r.run_ms(3000);
    EXPECT_EQ(r.app.selftest.verdict[ST_ENC_LEFT], ST_PASS) << r.uart;
    EXPECT_EQ(r.app.selftest.verdict[ST_ENC_RIGHT], ST_PASS) << r.uart;
    EXPECT_EQ(r.app.enc[0].index_errors + r.app.enc[1].index_errors, 0u);
}

TEST(Scenario, WiringConfigurationMatchesTheRobot)
{
    // Left caster on ENC2, both counters counting down when going forward:
    // the configuration must undo it.
    SimRobot r;
    r.left_counter = 2;
    r.left_counter_sign = -1;
    r.right_counter_sign = -1;
    r.cfg.left_encoder = 2;
    r.cfg.left_encoder_sign = -1;
    r.cfg.right_encoder_sign = -1;
    r.boot();
    r.run_ms(600);
    r.command("lease 5000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd l 60 230");
    r.command("spd r 90 230");
    r.run_ms(2000);
    EXPECT_NEAR(odometry_x(&r.app.odo), r.x, 0.005);
    EXPECT_NEAR(odometry_y(&r.app.odo), r.y, 0.005);
    EXPECT_NEAR(odometry_theta(&r.app.odo), r.theta, 0.005);
}

TEST(Scenario, ConsoleErrorsAreReported)
{
    SimRobot r;
    r.boot();
    r.command("spd z 10");
    EXPECT_NE(r.uart.find("error: usage: spd"), std::string::npos);
    r.command("frobnicate");
    EXPECT_NE(r.uart.find("unknown command"), std::string::npos);
    r.command("status");
    EXPECT_NE(r.uart.find("table x="), std::string::npos);
}

TEST(Scenario, GyroRecalibrationRefusedWhileMoving)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.command("lease 5000");
    r.command("en all 1");
    r.run_ms(50);
    r.command("spd l -40 0");
    r.command("spd r 40 0");  // steady pivot: constant gyro rate, no spread
    r.run_ms(1000);
    r.command("cal");
    EXPECT_NE(r.uart.find("error: robot moving"), std::string::npos) << r.uart;
    r.command("stop");
    r.run_ms(1500);
    r.command("cal");
    EXPECT_NE(r.uart.find("ok, bias z="), std::string::npos) << r.uart;
    EXPECT_NEAR(r.app.imu.gyro_bias_dps[2], r.gyro_bias_dps, 0.02);
}

TEST(Scenario, HardwareCheckFailuresAreReported)
{
    SimRobot r;
    r.hse_ok = false;
    r.can_loop_ok[1] = false;
    r.vbat_v = 33.0;
    r.vdda_v = 3.0;
    r.boot();
    r.run_ms(700);
    EXPECT_EQ(r.app.selftest.verdict[ST_CLOCK_HSE], ST_FAIL);
    EXPECT_EQ(r.app.selftest.verdict[ST_CAN_SYS_LOOP], ST_FAIL);
    EXPECT_EQ(r.app.selftest.verdict[ST_CAN_MOT_LOOP], ST_PASS);
    EXPECT_EQ(r.app.selftest.verdict[ST_VBAT], ST_FAIL);
    EXPECT_EQ(r.app.selftest.verdict[ST_VDDA], ST_FAIL);
    EXPECT_EQ(selftest_first_failure(&r.app.selftest), 1u);
    EXPECT_NE(r.uart.find("HSI fallback"), std::string::npos);
}

TEST(Scenario, LowBatteryIsAWarningOnly)
{
    SimRobot r;
    r.vbat_v = 18.5;
    r.boot();
    r.run_ms(700);
    EXPECT_EQ(r.app.selftest.verdict[ST_VBAT], ST_WARN);
    EXPECT_EQ(selftest_fail_mask(&r.app.selftest), 0u);
    EXPECT_EQ(r.app.led_mode, LED_IDLE);
}

TEST(Scenario, InputAboveTheTvsThresholdFailsTheSelfTest)
{
    SimRobot r;
    r.vbat_v = 28.0;
    r.boot();
    EXPECT_EQ(r.app.selftest.verdict[ST_VBAT], ST_FAIL);
}

// Whatever the axis, |a| stays 1 g: only the yaw axis tells the mounting.
TEST(Scenario, ImuNotFlatFailsAndLeavesTheHeadingToTheEncoders)
{
    for (const std::array<double, 3> &g :
         {std::array<double, 3>{1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}}) {
        SimRobot r;
        r.mpu.accel_g = g;
        r.boot();
        r.run_ms(700);
        EXPECT_EQ(r.app.selftest.verdict[ST_IMU_ID], ST_PASS) << r.uart;
        EXPECT_EQ(r.app.selftest.verdict[ST_IMU_DATA], ST_FAIL) << r.uart;
        EXPECT_FALSE(r.app.imu_ok);
    }
}

TEST(Scenario, CloneImuIdentityFailsWithItsId)
{
    SimRobot r;
    r.mpu.who_am_i = 0x70;
    r.boot();
    EXPECT_EQ(r.app.selftest.verdict[ST_IMU_ID], ST_FAIL);
    EXPECT_NE(r.uart.find("who=0x70"), std::string::npos) << r.uart;
}

TEST(Scenario, SelftestCanBeRerunFromTheConsole)
{
    SimRobot r;
    r.boot();
    r.run_ms(700);
    const auto before = r.uart.size();
    r.command("selftest");
    EXPECT_NE(r.uart.find("--- self-test ---", before), std::string::npos);
    r.command("help");
    EXPECT_NE(r.uart.find("spd <l|r|all>"), std::string::npos);
    r.command("zero");
    EXPECT_FLOAT_EQ(odometry_x(&r.app.odo), 0.0f);
}
