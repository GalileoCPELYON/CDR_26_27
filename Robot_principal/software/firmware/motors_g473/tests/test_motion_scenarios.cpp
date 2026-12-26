// Closed-loop motion on the whole simulated board: console command, motion
// machine, velocity loop, SERVO42D on the private bus, robot, casters and
// gyro, EKF. The ground truth judges where the robot really ended.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "sim_robot.h"

namespace {
constexpr double kPi = 3.14159265358979323846;

// Booted, self-tested, motors online, start pose declared.
struct Table {
    SimRobot r;
    double x0, y0, th0;  // declared start pose

    explicit Table(double x = 0.25, double y = 0.25, double th_deg = 0.0) : x0(x), y0(y), th0(th_deg * kPi / 180)
    {
    }
    void start()
    {
        r.boot();
        r.run_ms(600);
        r.command("lease 10000");
        r.command("pose " + std::to_string(x0) + " " + std::to_string(y0) + " " + std::to_string(th0 * 180 / kPi));
    }
    // Ground truth expressed on the table.
    double tx() const { return x0 + std::cos(th0) * r.x - std::sin(th0) * r.y; }
    double ty() const { return y0 + std::sin(th0) * r.x + std::cos(th0) * r.y; }
    double tth() const { return std::remainder(th0 + r.theta, 2 * kPi); }

    // Run until a console line containing one of the markers appears.
    std::string await(uint32_t timeout_ms)
    {
        const size_t from = r.uart.size();
        for (uint32_t t = 0; t < timeout_ms; t += 10) {
            r.run_ms(10);
            for (const char *m : {"motion done", "motion blocked", "motion aborted", "motion cancelled", "error"}) {
                if (r.uart.find(m, from) != std::string::npos) {
                    return m;
                }
            }
        }
        return "timeout";
    }
    double heading_error_deg(double target_deg) const
    {
        return std::remainder(tth() - target_deg * kPi / 180, 2 * kPi) * 180 / kPi;
    }
};
}  // namespace

TEST(MotionScenario, GotoReachesTheTablePose)
{
    Table t;
    t.start();
    t.r.command("goto 1.2 0.6 45");
    const uint32_t t0 = t.r.now_ms;
    ASSERT_EQ(t.await(15000), "motion done") << t.r.uart;
    EXPECT_LT(t.r.now_ms - t0, 8000u) << "a 1 m move should take a few seconds";
    // On the target, not at the edge of the tolerance (ADR-052): truth within
    // a few millimetres plus the estimation error.
    EXPECT_NEAR(t.tx(), 1.2, 0.01);
    EXPECT_NEAR(t.ty(), 0.6, 0.01);
    EXPECT_NEAR(t.heading_error_deg(45), 0.0, 0.5);
    // The firmware's estimate agrees with the truth.
    const pose2d_t est = app_table_pose(&t.r.app);
    EXPECT_NEAR(est.x, t.tx(), 0.01);
    EXPECT_NEAR(est.y, t.ty(), 0.01);
    // Motors stopped, lease released.
    EXPECT_EQ(t.r.mks.servos[0].target_rpm, 0.0);
    EXPECT_EQ(t.r.mks.servos[1].target_rpm, 0.0);
    EXPECT_FALSE(t.r.app.lease.active);
    EXPECT_FALSE(motion_active(&t.r.app.motion));
}

TEST(MotionScenario, RotationThenBackwardTranslation)
{
    Table t(1.0, 1.0, 0.0);
    t.start();
    t.r.command("rot 90");
    ASSERT_EQ(t.await(5000), "motion done") << t.r.uart;
    EXPECT_NEAR(t.heading_error_deg(90), 0.0, 2.0);
    t.r.command("tr -0.3");
    ASSERT_EQ(t.await(5000), "motion done") << t.r.uart;
    EXPECT_NEAR(t.tx(), 1.0, 0.02);
    EXPECT_NEAR(t.ty(), 0.7, 0.02);
    EXPECT_NEAR(t.heading_error_deg(90), 0.0, 2.0);
}

TEST(MotionScenario, WornDriveWheelsStillReachTheGoal)
{
    // Drive wheels 5 % smaller than robot.yaml: the velocity loop measures
    // the real speed on the casters and makes up for it.
    Table t;
    t.r.drive_radius_scale = 0.95;
    t.start();
    t.r.command("goto 1.25 0.25 0");
    ASSERT_EQ(t.await(10000), "motion done") << t.r.uart;
    EXPECT_NEAR(t.tx(), 1.25, 0.025);
    EXPECT_NEAR(t.ty(), 0.25, 0.025);
}

TEST(MotionScenario, WallBlocksTheTranslation)
{
    Table t;
    t.start();
    t.r.command("tr 1.0");
    t.r.run_ms(800);
    t.r.blocked = true;  // bumper against the wall
    const uint32_t t0 = t.r.now_ms;
    ASSERT_EQ(t.await(3000), "motion blocked") << t.r.uart;
    // Stall window 0.6 s, detected at the next control period.
    EXPECT_LT(t.r.now_ms - t0, 700u);
    t.r.run_ms(50);
    EXPECT_EQ(t.r.mks.servos[0].rpm, 0.0);
    EXPECT_EQ(t.r.mks.servos[1].rpm, 0.0);
    EXPECT_FALSE(t.r.app.lease.active);
}

TEST(MotionScenario, LeaseExpiryCancelsAMotion)
{
    Table t;
    t.start();
    t.r.command("lease 500");
    t.r.command("tr 1.5");
    ASSERT_EQ(t.await(2000), "motion cancelled") << t.r.uart;
    EXPECT_NE(t.r.uart.find("lease expired: motion cancelled"), std::string::npos);
    t.r.run_ms(20);
    EXPECT_EQ(t.r.mks.servos[0].rpm, 0.0) << "no ramp after a lost lease (ADR-027)";
    const double x = t.r.x;
    t.r.run_ms(500);
    EXPECT_NEAR(t.r.x, x, 1e-9);
}

TEST(MotionScenario, AliveKeepsALongMotionGoingAndNeverStartsOne)
{
    Table t;
    t.start();
    t.r.command("lease 500");
    t.r.command("alive");  // nothing running: no lease, nothing moves
    EXPECT_FALSE(t.r.app.lease.active);
    t.r.command("tr 3.0");  // the longest the console takes: over 4 s at 1 m/s
    const size_t before = t.r.uart.size();
    for (int i = 0; i < 12; i++) {  // 3 s of motion, renewed every 250 ms
        t.r.run_ms(250);
        t.r.command("alive");
    }
    EXPECT_EQ(t.r.uart.find("lease expired", before), std::string::npos) << t.r.uart.substr(before);
    // Silent: no reply line (the encoder self-test may report its index).
    const std::string during = t.r.uart.substr(before);
    EXPECT_EQ(during.find("\nok"), std::string::npos) << during;
    EXPECT_EQ(during.find("error"), std::string::npos) << during;
    // The operator lets go: the motion stops within the lease.
    ASSERT_EQ(t.await(1500), "motion cancelled") << t.r.uart.substr(before);
}

TEST(MotionScenario, MotionRefusedWithAMotorOffline)
{
    Table t;
    t.r.mks.servos[1].powered = false;
    t.start();
    t.r.command("goto 1 1 0");
    EXPECT_NE(t.r.uart.find("error: motors offline"), std::string::npos);
    EXPECT_FALSE(motion_active(&t.r.app.motion));
}

TEST(MotionScenario, MotorLostDuringAMotionAbortsIt)
{
    Table t;
    t.start();
    t.r.command("tr 1.0");
    t.r.run_ms(400);
    t.r.mks.servos[0].powered = false;
    ASSERT_EQ(t.await(1000), "motion aborted") << t.r.uart;
    t.r.run_ms(20);
    EXPECT_EQ(t.r.mks.servos[1].rpm, 0.0);
}

TEST(MotionScenario, StopCancelsTheMotion)
{
    Table t;
    t.start();
    t.r.command("tr 1.0");
    t.r.run_ms(400);
    t.r.command("stop");
    EXPECT_FALSE(motion_active(&t.r.app.motion));
    t.r.run_ms(20);
    EXPECT_EQ(t.r.mks.servos[0].rpm, 0.0);
}

TEST(MotionScenario, PoseCannotBeDeclaredDuringAMotion)
{
    Table t;
    t.start();
    t.r.command("tr 0.5");
    t.r.run_ms(100);
    t.r.command("pose 0 0 0");
    EXPECT_NE(t.r.uart.find("error: motion in progress"), std::string::npos);
}

TEST(MotionScenario, GyroScaleErrorIsLearnedDuringTheMatch)
{
    // An MPU6050 3 % off in sensitivity. Four laps of a square: sixteen
    // quarter turns, the uncorrected error would reach 43 degrees.
    Table t(0.5, 0.5, 0.0);
    t.r.gyro_scale = 0.03;
    t.start();
    const char *corners[] = {"goto 1.3 0.5 90", "goto 1.3 1.3 180", "goto 0.5 1.3 -90", "goto 0.5 0.5 0"};
    for (int lap = 0; lap < 4; lap++) {
        for (const char *c : corners) {
            t.r.command(c);
            ASSERT_EQ(t.await(10000), "motion done") << c << "\n" << t.r.uart;
        }
    }
    // The casters only tell s - w: the gyro scale is learned to the caster
    // separation accuracy (0.5 % prior), which still leaves the estimate a
    // few degrees off after 1440 degrees of turns, inside its own sigma.
    EXPECT_NEAR(odometry_scale(&t.r.app.odo), 0.03, 0.005);
    const double est_error =
        std::remainder(app_table_pose(&t.r.app).theta - t.tth(), 2 * kPi);
    EXPECT_LT(std::fabs(est_error) * 180 / kPi, 3.0);
    EXPECT_LT(std::fabs(est_error), 3.0 * std::sqrt(t.r.app.odo.P[ODO_TH][ODO_TH]));
    EXPECT_NEAR(t.tx(), 0.5, 0.04);
    EXPECT_NEAR(t.ty(), 0.5, 0.04);
}
