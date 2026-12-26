// The board's side of the CAN catalogue (ADR-048), on the whole simulated
// board: the real application, simulated motors and robot, and a Pi that
// speaks the generated codec. Each test follows a sentence of catalog.yaml.
#include <gtest/gtest.h>

#include <cmath>
#include <map>

#include "fake_pi.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

int count(const SimRobot &r, uint32_t id, size_t from = 0)
{
    int n = 0;
    for (size_t i = from; i < r.sys_frames.size(); i++) {
        n += r.sys_frames[i].id == id;
    }
    return n;
}

// A board after its self-test, linked to a Pi that declared the start pose
// where the robot really stands.
struct Linked {
    SimRobot r;
    explicit Linked(double x = 0.5, double y = 0.5, double theta = 0.0, bool tof_sensors = true)
    {
        r.tof_sensors = tof_sensors;
        r.x = x;
        r.y = y;
        r.theta = theta;
        r.boot();
        r.run_ms(600);
        pi::open_link(r);
        r.run_ms(5);
        pi::declare(r, 1, static_cast<float>(x), static_cast<float>(y), static_cast<float>(theta));
        r.run_ms(20);  // up to the first estimate of the declared revision
        EXPECT_EQ(pi::declared(r).back().verdict, CC_DECLARE_VERDICT_ACCEPTED);
    }

    double table_x() const { return app_table_pose(&r.app).x; }
    double table_y() const { return app_table_pose(&r.app).y; }
};

}  // namespace

// --- Periodic frames ----------------------------------------------------------

TEST(PiLink, EveryPeriodicFrameAtItsRate)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    const size_t from = r.sys_frames.size();
    r.run_ms(1000);
    EXPECT_EQ(count(r, CC_ESTIMATE_POSE_ID, from), 50);
    EXPECT_EQ(count(r, CC_ESTIMATE_TWIST_ID, from), 50);
    EXPECT_EQ(count(r, CC_ESTIMATE_BOUNDS_ID, from), 50);
    EXPECT_EQ(count(r, CC_ESTIMATE_SIGMA_ID, from), 50);
    EXPECT_EQ(count(r, CC_MOTION_STATUS_ID, from), 10);
    EXPECT_EQ(count(r, CC_MOTORS_HEARTBEAT_ID, from), 10);
    EXPECT_EQ(count(r, CC_CORRECTION_ID, from), 2);
    EXPECT_EQ(count(r, CC_MOTORS_HEALTH_ID, from), 2);
    EXPECT_EQ(count(r, CC_MOTORS_IDENTITY_ID, from), 1);
    EXPECT_EQ(count(r, CC_MOTORS_PROFILE_ID, from), 1);
    EXPECT_EQ(count(r, CC_MOTORS_STALL_ID, from), 1);
    EXPECT_EQ(r.app.link.tx.dropped, 0u);
    EXPECT_EQ(r.app.link.tx_refused, 0u);
    // Nothing of the bring-up diagnostics is left on the bus.
    EXPECT_EQ(count(r, 0x7F0, from) + count(r, 0x7F1, from), 0);
}

TEST(PiLink, AnEstimateIsFourFramesOfOneStamp)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    const size_t from = r.sys_frames.size();
    r.run_ms(100);
    const auto poses = pi::sent(r, CC_ESTIMATE_POSE_ID, cc_estimate_pose_decode, from);
    const auto twists = pi::sent(r, CC_ESTIMATE_TWIST_ID, cc_estimate_twist_decode, from);
    const auto bounds = pi::sent(r, CC_ESTIMATE_BOUNDS_ID, cc_estimate_bounds_decode, from);
    const auto sigmas = pi::sent(r, CC_ESTIMATE_SIGMA_ID, cc_estimate_sigma_decode, from);
    ASSERT_EQ(poses.size(), 5u);
    for (size_t i = 0; i < poses.size(); i++) {
        EXPECT_EQ(twists[i].stamp_ms, poses[i].stamp_ms);
        EXPECT_EQ(bounds[i].stamp_ms, poses[i].stamp_ms);
        EXPECT_EQ(sigmas[i].stamp_ms, poses[i].stamp_ms);
        if (i > 0) {
            EXPECT_EQ(static_cast<uint16_t>(poses[i].stamp_ms - poses[i - 1].stamp_ms), 20);
        }
    }
    // Nothing declared yet: the board vouches for nothing.
    EXPECT_FLOAT_EQ(bounds.back().x, CC_ESTIMATE_BOUNDS_X_MAX);
    EXPECT_NEAR(bounds.back().theta, kPi, 1e-3);
    EXPECT_EQ(twists.back().revision, 0);
}

TEST(PiLink, HeartbeatCarriesTheBootAndTheBoard)
{
    SimRobot r;
    r.boot_id = 0x2468;
    r.boot();
    r.run_ms(600);
    const auto beats = pi::sent(r, CC_MOTORS_HEARTBEAT_ID, cc_motors_heartbeat_decode);
    ASSERT_FALSE(beats.empty());
    const cc_motors_heartbeat_t &h = beats.back();
    EXPECT_EQ(h.boot_id, 0x2468);
    EXPECT_EQ(h.uptime_ms, r.now_ms - r.now_ms % 100);
    EXPECT_FALSE(h.status.link_open);
    EXPECT_TRUE(h.status.left_motor_online);
    EXPECT_TRUE(h.status.right_motor_online);
    EXPECT_TRUE(h.status.imu_ok);
    EXPECT_FALSE(h.status.driving);
    const auto health = pi::sent(r, CC_MOTORS_HEALTH_ID, cc_motors_health_decode);
    ASSERT_FALSE(health.empty());
    EXPECT_NEAR(health.back().battery, 24.0, 0.01);
    EXPECT_FALSE(health.back().failures.imu_id);
    EXPECT_TRUE(health.back().warnings.left_encoder) << "no index seen yet";
}

TEST(PiLink, ZeroBootIdIsNeverSent)
{
    SimRobot r;
    r.boot_id = 0;
    r.boot();
    r.run_ms(200);
    const auto beats = pi::sent(r, CC_MOTORS_HEARTBEAT_ID, cc_motors_heartbeat_decode);
    ASSERT_FALSE(beats.empty());
    EXPECT_NE(beats.back().boot_id, 0);
}

TEST(PiLink, ProfileAndIdentityAreTheBoards)
{
    SimRobot r;
    r.cfg.firmware_build = 0xC0FFEE01u;
    r.boot();
    r.run_ms(1000);
    const auto profile = pi::sent(r, CC_MOTORS_PROFILE_ID, cc_motors_profile_decode);
    ASSERT_EQ(profile.size(), 1u);
    EXPECT_NEAR(profile[0].linear_speed, r.cfg.motion.v_max, 1e-3);
    EXPECT_NEAR(profile[0].angular_speed, r.cfg.motion.w_max, 1e-3);
    EXPECT_LE(profile[0].linear_acceleration, r.cfg.motion.linear_accel_max) << "a limit rounds down";
    EXPECT_NEAR(profile[0].distance_tolerance, r.cfg.motion.dist_tolerance, 1e-3);
    EXPECT_NEAR(profile[0].angle_tolerance, r.cfg.motion.angle_tolerance, 1e-3);
    const auto identity = pi::sent(r, CC_MOTORS_IDENTITY_ID, cc_motors_identity_decode);
    ASSERT_EQ(identity.size(), 1u);
    EXPECT_EQ(identity[0].fingerprint, CC_FINGERPRINT);
    EXPECT_EQ(identity[0].firmware_build, 0xC0FFEE01u);
}

// --- Link -------------------------------------------------------------------------

TEST(PiLink, LinkOpenIsAnsweredWithIdentityAndProfile)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    const size_t from = r.sys_frames.size();
    pi::open_link(r, 0x1357);
    r.run_ms(1);
    const auto acks = pi::acks(r, from);
    ASSERT_EQ(acks.size(), 1u);
    EXPECT_EQ(acks[0].nonce, 0x1357);
    EXPECT_EQ(acks[0].boot_id, r.boot_id);
    EXPECT_EQ(acks[0].verdict, CC_LINK_VERDICT_OPEN);
    // Right after the ack, in that order.
    std::vector<uint32_t> ids;
    for (size_t i = from; i < r.sys_frames.size(); i++) {
        ids.push_back(r.sys_frames[i].id);
    }
    ASSERT_GE(ids.size(), 3u);
    EXPECT_EQ(ids[0], CC_LINK_ACK_ID);
    EXPECT_EQ(ids[1], CC_MOTORS_IDENTITY_ID);
    EXPECT_EQ(ids[2], CC_MOTORS_PROFILE_ID);
    r.run_ms(100);
    EXPECT_TRUE(pi::sent(r, CC_MOTORS_HEARTBEAT_ID, cc_motors_heartbeat_decode).back().status.link_open);
}

TEST(PiLink, AnotherCatalogueNeverDrives)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    pi::open_link(r, 0x1357, CC_FINGERPRINT ^ 1u);
    r.run_ms(1);
    ASSERT_EQ(pi::acks(r).back().verdict, CC_LINK_VERDICT_CATALOG_MISMATCH);
    EXPECT_FALSE(r.app.link.open);
    pi::caps(r, 1);
    pi::translate(r, 1, 0.3f);
    r.run_ms(1);
    const auto s = pi::statuses(r).back();
    EXPECT_EQ(s.state, CC_MOTION_STATE_REJECTED);
    EXPECT_EQ(s.cause, CC_MOTION_CAUSE_LINK_CLOSED);
}

TEST(PiLink, NothingRunsBeforeTheLink)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    pi::caps(r, 1);
    pi::go_to(r, 1, 1.0f, 0.0f, 0.0f);
    pi::declare(r, 1, 1.0f, 1.0f, 0.0f);
    r.run_ms(1);
    EXPECT_EQ(pi::statuses(r).back().cause, CC_MOTION_CAUSE_LINK_CLOSED);
    EXPECT_EQ(pi::declared(r).back().verdict, CC_DECLARE_VERDICT_LINK_CLOSED);
    EXPECT_EQ(r.app.link.revision, 0);
}

TEST(PiLink, LinkOpenStopsAndForgetsTheMotion)
{
    Linked t;
    pi::caps(t.r, 7);
    pi::translate(t.r, 7, 1.0f);
    ASSERT_EQ(pi::drive(t.r, 7, 400), CC_MOTION_STATE_RUNNING);
    ASSERT_GT(std::abs(t.r.mks.servos[0].rpm), 0.0);
    pi::open_link(t.r, 0x2222);  // the Pi restarted
    t.r.run_ms(25);
    EXPECT_EQ(t.r.mks.servos[0].rpm, 0.0) << "stopped without a ramp";
    EXPECT_FALSE(motion_active(&t.r.app.motion));
    // Forgotten: the new Pi's first txn runs, even if it is the same number.
    pi::caps(t.r, 7);
    pi::translate(t.r, 7, -0.1f);
    t.r.run_ms(1);
    EXPECT_EQ(pi::statuses(t.r).back().state, CC_MOTION_STATE_RUNNING);
}

// --- Motions ----------------------------------------------------------------------

TEST(PiLink, GotoUnderGrantsReachesTheTarget)
{
    Linked t;
    const size_t from = t.r.sys_frames.size();
    pi::caps(t.r, 1);
    pi::go_to(t.r, 1, 1.2f, 0.9f, static_cast<float>(kPi / 2));
    t.r.run_ms(1);
    const auto accepted = pi::statuses(t.r, from);
    ASSERT_FALSE(accepted.empty());
    EXPECT_EQ(accepted[0].txn, 1);
    EXPECT_EQ(accepted[0].state, CC_MOTION_STATE_RUNNING) << "the first running status is the acceptance";
    EXPECT_EQ(accepted[0].phase, CC_MOTION_PHASE_ROTATE_INITIAL);
    EXPECT_NEAR(accepted[0].distance_remaining, std::hypot(0.7, 0.4), 2e-3);

    ASSERT_EQ(pi::drive(t.r, 1, 15000), CC_MOTION_STATE_SUCCEEDED) << t.r.uart;
    EXPECT_NEAR(t.r.x, 1.2, 0.03);
    EXPECT_NEAR(t.r.y, 0.9, 0.03);
    EXPECT_NEAR(std::remainder(t.r.theta - kPi / 2, 2 * kPi), 0.0, 0.05);
    // Every phase was reported, in order.
    std::vector<cc_motion_phase_t> phases;
    for (const auto &s : pi::statuses(t.r, from)) {
        if (phases.empty() || phases.back() != s.phase) {
            phases.push_back(s.phase);
        }
    }
    const std::vector<cc_motion_phase_t> expected = {CC_MOTION_PHASE_ROTATE_INITIAL, CC_MOTION_PHASE_TRANSLATE,
                                                     CC_MOTION_PHASE_ROTATE_FINAL};
    EXPECT_EQ(phases, expected);
    t.r.run_ms(200);
    EXPECT_EQ(pi::statuses(t.r).back().state, CC_MOTION_STATE_SUCCEEDED) << "repeated while idle";
}

TEST(PiLink, RotateAndTranslate)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::rotate(t.r, 1, static_cast<float>(-kPi / 2));
    ASSERT_EQ(pi::drive(t.r, 1, 5000), CC_MOTION_STATE_SUCCEEDED);
    EXPECT_NEAR(std::remainder(t.r.theta + kPi / 2, 2 * kPi), 0.0, 0.05);
    pi::caps(t.r, 2);
    pi::translate(t.r, 2, -0.3f);
    ASSERT_EQ(pi::drive(t.r, 2, 5000), CC_MOTION_STATE_SUCCEEDED);
    EXPECT_NEAR(t.r.x, 0.5, 0.02);
    EXPECT_NEAR(t.r.y, 0.8, 0.02) << "backwards while facing -y";
    EXPECT_EQ(pi::statuses(t.r).back().phase, CC_MOTION_PHASE_NONE) << "phases are a goto's";
}

TEST(PiLink, CapsLowerTheProfileNeverRaiseIt)
{
    Linked t;
    pi::caps(t.r, 1, 0.15f, 2.0f, 0.8f, 4.0f);
    pi::translate(t.r, 1, 0.6f);
    double fastest = 0.0;
    for (int k = 0; k < 400 && t.r.app.link.state == CC_MOTION_STATE_RUNNING; k++) {
        pi::grant(t.r, 1, true);
        const double x0 = t.r.x;
        t.r.run_ms(20);
        fastest = std::max(fastest, (t.r.x - x0) / 0.02);
    }
    EXPECT_EQ(t.r.app.link.state, CC_MOTION_STATE_SUCCEEDED);
    EXPECT_LT(fastest, 0.15 * 1.1);
    EXPECT_GT(fastest, 0.15 * 0.8);

    pi::caps(t.r, 2, 3.0f, 9.0f, 3.0f, 9.0f);  // above the profile
    pi::translate(t.r, 2, -0.6f);
    t.r.run_ms(1);
    pi::grant(t.r, 2, true);
    t.r.run_ms(1);
    EXPECT_FLOAT_EQ(t.r.app.motion.cfg.v_max, t.r.cfg.motion.v_max);
    EXPECT_FLOAT_EQ(t.r.app.motion.cfg.linear_accel_max, t.r.cfg.motion.linear_accel_max);
}

TEST(PiLink, AMotionWithoutItsCapsIsIncomplete)
{
    Linked t;
    pi::caps(t.r, 4);
    pi::translate(t.r, 5, 0.2f);  // caps of another txn
    t.r.run_ms(1);
    EXPECT_EQ(pi::statuses(t.r).back().state, CC_MOTION_STATE_REJECTED);
    EXPECT_EQ(pi::statuses(t.r).back().cause, CC_MOTION_CAUSE_INCOMPLETE);
    pi::grant(t.r, 5, true);
    t.r.run_ms(100);
    EXPECT_NEAR(t.r.x, 0.5, 1e-9);
}

TEST(PiLink, ARepeatedTxnIsAnsweredNeverRunTwice)
{
    Linked t;
    pi::caps(t.r, 3);
    pi::translate(t.r, 3, 0.2f);
    ASSERT_EQ(pi::drive(t.r, 3, 5000), CC_MOTION_STATE_SUCCEEDED);
    const double x = t.r.x;
    const size_t from = t.r.sys_frames.size();
    pi::caps(t.r, 3);
    pi::translate(t.r, 3, 0.2f);  // the Pi did not hear the result and sends again
    t.r.run_ms(1);
    const auto again = pi::statuses(t.r, from);
    ASSERT_FALSE(again.empty());
    EXPECT_EQ(again[0].txn, 3);
    EXPECT_EQ(again[0].state, CC_MOTION_STATE_SUCCEEDED);
    pi::drive(t.r, 3, 300);
    EXPECT_NEAR(t.r.x, x, 1e-6);
}

TEST(PiLink, AMotionRunsOnlyUnderAGrant)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 0.5f);
    t.r.run_ms(480);
    EXPECT_NEAR(t.r.x, 0.5, 1e-9) << "accepted, but not granted";
    EXPECT_EQ(pi::statuses(t.r).back().state, CC_MOTION_STATE_RUNNING);
    t.r.run_ms(40);
    const auto s = pi::statuses(t.r).back();
    EXPECT_EQ(s.state, CC_MOTION_STATE_STOPPED);
    EXPECT_EQ(s.cause, CC_MOTION_CAUSE_EXPIRED);
    EXPECT_NEAR(t.r.x, 0.5, 1e-9);
}

TEST(PiLink, AGrantForAnotherTxnRenewsNothing)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 0.5f);
    for (int k = 0; k < 30; k++) {
        pi::grant(t.r, 2, true);
        t.r.run_ms(20);
    }
    EXPECT_EQ(pi::statuses(t.r).back().cause, CC_MOTION_CAUSE_EXPIRED);
    EXPECT_NEAR(t.r.x, 0.5, 1e-9);
}

TEST(PiLink, AnExpiredGrantStopsWithoutARamp)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 1.5f);
    ASSERT_EQ(pi::drive(t.r, 1, 600, 0.1f), CC_MOTION_STATE_RUNNING);
    const uint32_t last_grant = t.r.now_ms - 20;  // drive() grants, then runs 20 ms
    while (t.r.app.link.state == CC_MOTION_STATE_RUNNING && t.r.now_ms - last_grant < 1000) {
        t.r.run_ms(1);
    }
    EXPECT_EQ(t.r.now_ms - last_grant, 100u) << "the duration counts from the grant's reception";
    const auto s = pi::statuses(t.r).back();
    EXPECT_EQ(s.state, CC_MOTION_STATE_STOPPED);
    EXPECT_EQ(s.cause, CC_MOTION_CAUSE_EXPIRED);
    EXPECT_GT(s.distance_remaining, 0.5f);
    t.r.run_ms(20);
    EXPECT_EQ(t.r.mks.servos[0].rpm, 0.0);
    EXPECT_EQ(t.r.mks.servos[1].rpm, 0.0);
}

TEST(PiLink, ARevokedGrantStopsAtOnceWhateverItsTxn)
{
    Linked t;
    pi::caps(t.r, 9);
    pi::translate(t.r, 9, 1.5f);
    ASSERT_EQ(pi::drive(t.r, 9, 600), CC_MOTION_STATE_RUNNING);
    pi::grant(t.r, 1, false);
    t.r.run_ms(1);
    const auto s = pi::statuses(t.r).back();
    EXPECT_EQ(s.txn, 9);
    EXPECT_EQ(s.state, CC_MOTION_STATE_STOPPED);
    EXPECT_EQ(s.cause, CC_MOTION_CAUSE_REVOKED);
    t.r.run_ms(20);
    EXPECT_EQ(t.r.mks.servos[0].rpm, 0.0);
}

TEST(PiLink, ASecondMotionIsBusyAndTheFirstGoesOn)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 0.6f);
    ASSERT_EQ(pi::drive(t.r, 1, 300), CC_MOTION_STATE_RUNNING);
    const size_t from = t.r.sys_frames.size();
    pi::caps(t.r, 2);
    pi::rotate(t.r, 2, 1.0f);
    t.r.run_ms(1);
    const auto busy = pi::statuses(t.r, from);
    ASSERT_FALSE(busy.empty());
    EXPECT_EQ(busy[0].txn, 2);
    EXPECT_EQ(busy[0].state, CC_MOTION_STATE_REJECTED);
    EXPECT_EQ(busy[0].cause, CC_MOTION_CAUSE_BUSY);
    EXPECT_EQ(pi::drive(t.r, 1, 5000), CC_MOTION_STATE_SUCCEEDED);
    EXPECT_NEAR(t.r.x, 1.1, 0.02);
}

TEST(PiLink, AWallEndsBlocked)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 1.0f);
    ASSERT_EQ(pi::drive(t.r, 1, 600), CC_MOTION_STATE_RUNNING);
    t.r.blocked = true;
    EXPECT_EQ(pi::drive(t.r, 1, 2000), CC_MOTION_STATE_BLOCKED);
    EXPECT_EQ(pi::statuses(t.r).back().cause, CC_MOTION_CAUSE_NONE);
}

TEST(PiLink, LostMotorsFailTheMotion)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 1.0f);
    ASSERT_EQ(pi::drive(t.r, 1, 300), CC_MOTION_STATE_RUNNING);
    t.r.mks.servos[1].powered = false;
    EXPECT_EQ(pi::drive(t.r, 1, 3000), CC_MOTION_STATE_FAILED);
    EXPECT_EQ(pi::statuses(t.r).back().cause, CC_MOTION_CAUSE_MOTORS_OFFLINE);
    pi::caps(t.r, 2);
    pi::translate(t.r, 2, 0.1f);
    t.r.run_ms(1);
    EXPECT_EQ(pi::statuses(t.r).back().cause, CC_MOTION_CAUSE_MOTORS_OFFLINE);
}

// --- Declarations -----------------------------------------------------------------

TEST(PiLink, ADeclarationLandsInTheCorrection)
{
    Linked t(0.3, 0.4, 0.0);
    const uint16_t before = t.r.app.link.revision;
    const size_t from = t.r.sys_frames.size();
    pi::declare(t.r, 2, 2.5f, 1.5f, static_cast<float>(kPi), 0.02f, 0.03f, 0.04f);
    t.r.run_ms(40);
    const auto answer = pi::declared(t.r, from);
    ASSERT_EQ(answer.size(), 1u);
    EXPECT_EQ(answer[0].req, 2);
    EXPECT_EQ(answer[0].verdict, CC_DECLARE_VERDICT_ACCEPTED);
    EXPECT_EQ(answer[0].revision, before + 1);
    // The correction of the new revision precedes the first estimate carrying it.
    size_t correction_at = 0, estimate_at = 0;
    for (size_t i = from; i < t.r.sys_frames.size(); i++) {
        const can_frame_t &f = t.r.sys_frames[i];
        if (f.id == CC_CORRECTION_ID && correction_at == 0) {
            cc_correction_t c;
            ASSERT_TRUE(cc_correction_decode(f.data, f.len, &c));
            ASSERT_EQ(c.revision, answer[0].revision);
            correction_at = i;
        }
        if (f.id == CC_ESTIMATE_TWIST_ID && estimate_at == 0) {
            cc_estimate_twist_t e;
            ASSERT_TRUE(cc_estimate_twist_decode(f.data, f.len, &e));
            EXPECT_EQ(e.revision, answer[0].revision);
            estimate_at = i;
        }
    }
    ASSERT_GT(correction_at, 0u);
    EXPECT_LT(correction_at, estimate_at);
    // The odometry is untouched; the table pose is the declared one.
    EXPECT_NEAR(odometry_x(&t.r.app.odo), 0.0, 1e-3);
    EXPECT_NEAR(t.table_x(), 2.5, 1e-3);
    EXPECT_NEAR(t.table_y(), 1.5, 1e-3);
    // The envelope is exactly what the Pi vouched for.
    const auto bounds = pi::sent(t.r, CC_ESTIMATE_BOUNDS_ID, cc_estimate_bounds_decode, from).back();
    EXPECT_NEAR(bounds.x, 0.02, 1e-3);
    EXPECT_NEAR(bounds.y, 0.03, 1e-3);
    EXPECT_NEAR(bounds.theta, 0.04, 1e-3);
}

TEST(PiLink, ARepeatedReqIsAnsweredNeverAppliedTwice)
{
    Linked t;
    pi::declare(t.r, 2, 1.0f, 1.0f, 0.0f);
    t.r.run_ms(1);
    const uint16_t revision = pi::declared(t.r).back().revision;
    pi::declare(t.r, 2, 2.0f, 2.0f, 0.0f);
    t.r.run_ms(1);
    EXPECT_EQ(pi::declared(t.r).back().revision, revision);
    EXPECT_EQ(t.r.app.link.revision, revision);
    EXPECT_NEAR(t.table_x(), 1.0, 1e-3);
}

TEST(PiLink, DeclarationsNeedTheirBoundsAndARobotAtRest)
{
    Linked t;
    cc_pose_declare_t d{};
    d.req = 3;
    d.x = 1.0f;
    d.y = 1.0f;
    t.r.pi_send(pi::frame(CC_POSE_DECLARE_ID, CC_POSE_DECLARE_SIZE, cc_pose_declare_encode, d));
    t.r.run_ms(1);
    EXPECT_EQ(pi::declared(t.r).back().verdict, CC_DECLARE_VERDICT_INCOMPLETE);

    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 1.0f);
    ASSERT_EQ(pi::drive(t.r, 1, 300), CC_MOTION_STATE_RUNNING);
    pi::declare(t.r, 4, 1.0f, 1.0f, 0.0f);
    t.r.run_ms(1);
    EXPECT_EQ(pi::declared(t.r).back().verdict, CC_DECLARE_VERDICT_MOVING);
    EXPECT_NEAR(t.table_y(), 0.5, 1e-2);
}

// --- Envelope ---------------------------------------------------------------------

TEST(PiLink, TheEnvelopeContainsTheTruthAndGrowsWithTravel)
{
    Linked t(0.3, 0.3, 0.0);
    t.r.gyro_scale = 0.003;  // what the EKF has not learnt yet
    const float declared = pi::sent(t.r, CC_ESTIMATE_BOUNDS_ID, cc_estimate_bounds_decode).back().x;
    struct Goal {
        float x, y, theta;
    };
    const Goal goals[] = {{2.5f, 0.4f, 1.57f}, {2.5f, 1.6f, 3.14f}, {0.5f, 1.5f, -1.57f}, {0.4f, 0.4f, 0.0f}};
    uint8_t txn = 1;
    for (const Goal &g : goals) {
        pi::caps(t.r, txn);
        pi::go_to(t.r, txn, g.x, g.y, g.theta);
        ASSERT_EQ(pi::drive(t.r, txn, 20000), CC_MOTION_STATE_SUCCEEDED) << t.r.uart;
        txn++;
        t.r.run_ms(20);
        const auto b = pi::sent(t.r, CC_ESTIMATE_BOUNDS_ID, cc_estimate_bounds_decode).back();
        EXPECT_GE(b.x, std::abs(t.table_x() - t.r.x));
        EXPECT_GE(b.y, std::abs(t.table_y() - t.r.y));
        const double heading = std::remainder(app_table_pose(&t.r.app).theta - t.r.theta, 2 * kPi);
        EXPECT_GE(b.theta, std::abs(heading));
    }
    const auto b = pi::sent(t.r, CC_ESTIMATE_BOUNDS_ID, cc_estimate_bounds_decode).back();
    EXPECT_GT(b.x, declared) << "a drive never shrinks the envelope";
    EXPECT_LT(b.x, 0.2) << "a lap of the table keeps a usable envelope";
}

// --- Docking (ADR-053, ADR-065) ------------------------------------------------------

namespace {

// The robot on the table, with its footprint: an edge stops it (ADR-020),
// and its rear switches press within trigger_reach of one (ADR-065).
// The reference point stands kRear from an edge its rear face is flush with.
constexpr float kRear = 0.125f;

void on_table(SimRobot &r)
{
    r.table.enabled = true;
    r.table.length_x = 3.0;
    r.table.width_y = 2.0;
    r.table.front = 0.125;
    r.table.back = kRear;
    r.table.half_width = 0.15;
}

using Fault = SimBoard::SwitchFault;

// Backed against the west edge from (0.40, 1.0), facing east, where the Pi
// believes the robot 3 cm further east than it stands, heading 0 whatever
// the true heading.
struct Docked {
    Linked t;
    uint16_t revision_before = 0;
    float bound_before = 0.0f;
    size_t from = 0;
    cc_motion_state_t end = CC_MOTION_STATE_UNKNOWN;

    explicit Docked(float span_min = 0.3f, float span_max = 1.7f, bool table = true, double theta = 0.0,
                    Fault left = Fault::None, Fault right = Fault::None)
        : t(0.40, 1.0, theta)
    {
        if (table) {
            on_table(t.r);
        }
        t.r.dock_switch_fault[0] = left;
        t.r.dock_switch_fault[1] = right;
        pi::declare(t.r, 2, 0.43f, 1.0f, 0.0f);
        t.r.run_ms(20);
        revision_before = t.r.app.link.revision;
        bound_before = t.r.app.link.envelope.x;
        from = t.r.sys_frames.size();
        pi::caps(t.r, 1);
        pi::dock(t.r, 1, CC_DOCK_DIRECTION_X_NEGATIVE, kRear, span_min, span_max);
        end = pi::drive(t.r, 1, 15000);
    }

    cc_dock_verdict_t verdict() const
    {
        const auto results = pi::dock_results(t.r, from);
        return results.empty() ? CC_DOCK_VERDICT_UNKNOWN : results.back().verdict;
    }
};

}  // namespace

TEST(PiLink, BothRearSwitchesConfirmTheContact)
{
    Docked d;
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED) << d.t.r.uart;
    const auto results = pi::dock_results(d.t.r, d.from);
    ASSERT_FALSE(results.empty());
    EXPECT_EQ(results[0].txn, 1);
    EXPECT_EQ(results[0].verdict, CC_DOCK_VERDICT_CONFIRMED);
    EXPECT_EQ(results[0].revision, d.revision_before + 1);
    const dock_config_t &c = d.t.r.cfg.dock;
    // Where it believed to stand when the switches pressed.
    EXPECT_NEAR(results[0].normal_residual, 0.03, 0.005);
    EXPECT_NEAR(d.t.r.x, kRear + c.trigger_reach, 0.002) << "the switches stop the robot before its face touches";
    // Across and heading pinned, along kept.
    const pose2d_t pose = app_table_pose(&d.t.r.app);
    EXPECT_NEAR(pose.x, d.t.r.x, 0.002);
    EXPECT_NEAR(pose.y, 1.0, 0.005);
    EXPECT_NEAR(std::remainder(pose.theta - d.t.r.theta, 2 * kPi), 0.0, 0.002);
    // A measurement: the envelope is what the switches measure, grown only
    // by the few milliseconds since.
    EXPECT_GE(d.t.r.app.link.envelope.x, c.switch_tolerance);
    EXPECT_LT(d.t.r.app.link.envelope.x, c.switch_tolerance + 0.001f);
    EXPECT_GE(d.t.r.app.link.envelope.theta, c.switch_tolerance / c.switch_y);
    EXPECT_LT(d.t.r.app.link.envelope.theta, c.switch_tolerance / c.switch_y + 0.001f);
    EXPECT_LT(d.t.r.app.link.envelope.x, d.bound_before);
    // And the heartbeat shows both levers held.
    d.t.r.run_ms(100);
    const auto beat = pi::sent(d.t.r, CC_MOTORS_HEARTBEAT_ID, cc_motors_heartbeat_decode).back();
    EXPECT_TRUE(beat.status.rear_left_switch);
    EXPECT_TRUE(beat.status.rear_right_switch);
}

TEST(PiLink, AfterAContactTheRobotDrivesOffTheEdge)
{
    Docked d;
    ASSERT_EQ(d.verdict(), CC_DOCK_VERDICT_CONFIRMED) << d.t.r.uart;
    const double from = d.t.r.x;
    pi::caps(d.t.r, 2);
    pi::translate(d.t.r, 2, 0.12f);
    EXPECT_EQ(pi::drive(d.t.r, 2, 5000), CC_MOTION_STATE_SUCCEEDED) << d.t.r.uart;
    EXPECT_NEAR(d.t.r.x - from, 0.12, 0.01);
}

TEST(PiLink, OneSwitchFirstPivotsUntilTheOtherPresses)
{
    // Truly turned 0.06 rad, believed square: the left switch meets the edge first.
    Docked d(0.3f, 1.7f, true, 0.06);
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED) << d.t.r.uart;
    EXPECT_EQ(d.verdict(), CC_DOCK_VERDICT_CONFIRMED) << d.t.r.uart;
    EXPECT_NEAR(std::remainder(d.t.r.theta, 2 * kPi), 0.0, 0.01) << "flush against the edge";
    const pose2d_t pose = app_table_pose(&d.t.r.app);
    EXPECT_NEAR(std::remainder(pose.theta - d.t.r.theta, 2 * kPi), 0.0, 0.01);
    EXPECT_NEAR(pose.x, d.t.r.x, 0.003);
}

TEST(PiLink, ThePivotHoldsThePressedSwitchFromAnyHeading)
{
    // The first switch presses anywhere in the control period: at 0.12 rad on
    // the very millisecond of a control step. The wheels stop at once and the
    // pivot keeps the switch on the edge, never thrown off it.
    for (const double theta : {-0.12, -0.06, 0.02, 0.04, 0.06, 0.08, 0.10, 0.12}) {
        Docked d(0.3f, 1.7f, true, theta);
        ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED) << theta << d.t.r.uart;
        EXPECT_EQ(d.verdict(), CC_DOCK_VERDICT_CONFIRMED) << theta << d.t.r.uart;
        EXPECT_NEAR(std::remainder(d.t.r.theta, 2 * kPi), 0.0, 0.01) << theta;
    }
}

TEST(PiLink, SilentSwitchesFallBackOnTheStall)
{
    Docked d(0.3f, 1.7f, true, 0.0, Fault::Dead, Fault::Dead);
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED) << d.t.r.uart;
    const auto results = pi::dock_results(d.t.r, d.from);
    ASSERT_FALSE(results.empty());
    EXPECT_EQ(results[0].verdict, CC_DOCK_VERDICT_INFERRED);
    EXPECT_EQ(results[0].revision, d.revision_before + 1);
    EXPECT_NEAR(results[0].normal_residual, 0.03, 0.005);
    EXPECT_NEAR(d.t.r.x, kRear, 0.002) << "the edge stops the robot";
    const pose2d_t pose = app_table_pose(&d.t.r.app);
    EXPECT_NEAR(pose.x, kRear, 0.001);
    EXPECT_NEAR(pose.y, 1.0, 0.005);
    EXPECT_NEAR(std::remainder(pose.theta, 2 * kPi), 0.0, 0.001);
    // A stall is no measurement: the envelope keeps the 3 cm it moved by.
    EXPECT_GE(d.t.r.app.link.envelope.x, d.bound_before + 0.029f);
    // And the switches are suspect.
    EXPECT_EQ(d.t.r.app.selftest.verdict[ST_DOCK_SWITCHES], ST_WARN);
    d.t.r.run_ms(500);
    EXPECT_TRUE(pi::sent(d.t.r, CC_MOTORS_HEALTH_ID, cc_motors_health_decode).back().warnings.dock_switches);
}

TEST(PiLink, CutWiresNeverConfirmAContact)
{
    // Pressed from the start, never seen released: no press counts.
    Docked d(0.3f, 1.7f, true, 0.0, Fault::Cut, Fault::Cut);
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED) << d.t.r.uart;
    EXPECT_EQ(d.verdict(), CC_DOCK_VERDICT_INFERRED);
    EXPECT_GE(d.t.r.app.link.envelope.x, d.bound_before + 0.029f);
}

TEST(PiLink, OneSwitchAloneIsUnconfirmedAndCorrectsNothing)
{
    Docked d(0.3f, 1.7f, true, 0.0, Fault::None, Fault::Dead);
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED) << d.t.r.uart;
    EXPECT_EQ(d.verdict(), CC_DOCK_VERDICT_UNCONFIRMED) << d.t.r.uart;
    EXPECT_EQ(d.t.r.app.link.revision, d.revision_before);
}

TEST(PiLink, ADockingReportsItsPhasesThenItsVerdictBeforeItsEnd)
{
    Docked d;
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED);
    std::vector<cc_motion_phase_t> phases;
    for (const cc_motion_status_t &s : pi::statuses(d.t.r, d.from)) {
        if (s.txn == 1 && s.state == CC_MOTION_STATE_RUNNING && (phases.empty() || phases.back() != s.phase)) {
            phases.push_back(s.phase);
        }
    }
    EXPECT_EQ(phases, (std::vector<cc_motion_phase_t>{CC_MOTION_PHASE_FACE_WALL, CC_MOTION_PHASE_APPROACH}));
    // The correction, then the verdict, then the end.
    size_t correction = 0, result = 0, concluded = 0;
    for (size_t i = d.from; i < d.t.r.sys_frames.size(); i++) {
        const can_frame_t &f = d.t.r.sys_frames[i];
        if (f.id == CC_CORRECTION_ID && correction == 0) {
            cc_correction_t c;
            ASSERT_TRUE(cc_correction_decode(f.data, f.len, &c));
            correction = c.revision == d.revision_before + 1 ? i : 0;
        } else if (f.id == CC_DOCK_RESULT_ID && result == 0) {
            result = i;
        } else if (f.id == CC_MOTION_STATUS_ID && concluded == 0) {
            cc_motion_status_t s;
            ASSERT_TRUE(cc_motion_status_decode(f.data, f.len, &s));
            concluded = s.state == CC_MOTION_STATE_CONCLUDED ? i : 0;
        }
    }
    ASSERT_GT(correction, 0u);
    EXPECT_LT(correction, result);
    EXPECT_LT(result, concluded);
    // A verdict lost on the bus is read again with the status.
    const size_t after = d.t.r.sys_frames.size();
    d.t.r.run_ms(300);
    EXPECT_GE(pi::dock_results(d.t.r, after).size(), 2u);
}

TEST(PiLink, AContactOutsideTheSpanIsUnconfirmedAndCorrectsNothing)
{
    Docked d(1.2f, 1.7f);
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED);
    EXPECT_EQ(d.verdict(), CC_DOCK_VERDICT_UNCONFIRMED);
    EXPECT_EQ(d.t.r.app.link.revision, d.revision_before);
    EXPECT_NEAR(d.t.table_x(), kRear + d.t.r.cfg.dock.trigger_reach + 0.03, 0.005) << "the believed pose stays";
}

TEST(PiLink, APushThatTouchesNothingIsNoContact)
{
    Docked d(0.3f, 1.7f, false);
    ASSERT_EQ(d.end, CC_MOTION_STATE_CONCLUDED);
    EXPECT_EQ(pi::dock_results(d.t.r, d.from).back().verdict, CC_DOCK_VERDICT_NO_CONTACT);
    EXPECT_EQ(d.t.r.app.link.revision, d.revision_before);
}

// --- Approach of a stack (ADR-066) ------------------------------------------------

namespace {

// The south outer quarry against the south edge, its face at y = 0.11; the
// robot drives south at it from 0.29 m of its face, the ToF sensors 0.115 m
// ahead of the reference point (the plate face 0.125, the lenses 0.010
// behind it). The Pi believes the robot 1 cm further north than it stands.
constexpr float kFace = 0.11f;
constexpr float kPlate = 0.125f;
constexpr float kTolerance = 0.007f;

struct Approached {
    Linked t;
    uint16_t revision_before = 0;
    size_t from = 0;
    cc_motion_state_t end = CC_MOTION_STATE_UNKNOWN;

    explicit Approached(bool landmark = true, double stack_face = kFace, bool stack = true, float bound = 0.02f,
                        bool sensors = true, float distance = 0.40f)
        : t(0.75, kFace + kPlate + 0.29, -kPi / 2, sensors)
    {
        on_table(t.r);
        t.r.table.tof_ahead = kPlate - t.r.cfg.approach.recess;
        if (stack) {
            t.r.table.stacks.push_back({0.59, stack_face - 0.11, 0.91, stack_face, 0.33});
        }
        pi::declare(t.r, 2, 0.75f, static_cast<float>(t.r.y) + 0.01f, static_cast<float>(-kPi / 2), bound, bound,
                    0.01f);
        t.r.run_ms(20);
        revision_before = t.r.app.link.revision;
        from = t.r.sys_frames.size();
        pi::caps(t.r, 1, 0.15f);
        pi::approach(t.r, 1, distance, CC_DOCK_DIRECTION_Y_NEGATIVE, landmark, kFace + kPlate, kTolerance);
        end = pi::drive(t.r, 1, 8000);
    }

    cc_approach_result_t result() const
    {
        const auto results = pi::approach_results(t.r, from);
        return results.empty() ? cc_approach_result_t{} : results.back();
    }
};

}  // namespace

TEST(PiLink, AnApproachStopsOnTheStackWithoutTouchingIt)
{
    Approached a(false);
    ASSERT_EQ(a.end, CC_MOTION_STATE_CONCLUDED) << a.t.r.uart;
    const cc_approach_result_t r = a.result();
    EXPECT_EQ(r.verdict, CC_APPROACH_VERDICT_STOPPED);
    EXPECT_TRUE(r.rows.low && r.rows.middle && r.rows.high);
    const double gap = a.t.r.y - kPlate - kFace;
    EXPECT_GT(gap, 0.0) << "never pushed";
    EXPECT_LT(gap, a.t.r.cfg.approach.stop_distance + 0.004) << "stopped where the cups seal";
    EXPECT_EQ(a.t.r.app.link.revision, a.revision_before) << "no landmark, nothing corrected";
}

TEST(PiLink, AStackWhereTheMapSaysCorrectsOneAxis)
{
    Approached a;
    ASSERT_EQ(a.end, CC_MOTION_STATE_CONCLUDED) << a.t.r.uart;
    const cc_approach_result_t r = a.result();
    ASSERT_EQ(r.verdict, CC_APPROACH_VERDICT_MEASURED) << a.t.r.uart;
    EXPECT_EQ(r.revision, a.revision_before + 1);
    EXPECT_NEAR(r.residual, 0.01, 0.003) << "the centimetre the Pi was off";
    const pose2d_t pose = app_table_pose(&a.t.r.app);
    EXPECT_NEAR(pose.y, a.t.r.y, 0.003) << "y measured";
    EXPECT_NEAR(pose.x, 0.75, 0.002) << "x kept";
    EXPECT_LE(a.t.r.app.link.envelope.y, kTolerance + 0.001f);
    EXPECT_GE(a.t.r.app.link.envelope.x, 0.02f) << "the other axis keeps its bound";
}

TEST(PiLink, AStackPushedBeyondTheEnvelopeCorrectsNothing)
{
    // Pushed 4 cm north of its place, the envelope 1 cm.
    Approached a(true, kFace + 0.04, true, 0.01f);
    ASSERT_EQ(a.end, CC_MOTION_STATE_CONCLUDED) << a.t.r.uart;
    EXPECT_EQ(a.result().verdict, CC_APPROACH_VERDICT_STOPPED);
    EXPECT_EQ(a.t.r.app.link.revision, a.revision_before);
}

TEST(PiLink, NothingAheadTravelsTheDistance)
{
    // Short of the south edge, which the low row would see under 70 mm.
    Approached a(true, kFace, false, 0.02f, true, 0.15f);
    ASSERT_EQ(a.end, CC_MOTION_STATE_CONCLUDED) << a.t.r.uart;
    EXPECT_EQ(a.result().verdict, CC_APPROACH_VERDICT_TRAVELLED);
}

TEST(PiLink, TheLowRowSeesTheTableEdgeTheOthersPassOver)
{
    Approached a(true, kFace, false);
    ASSERT_EQ(a.end, CC_MOTION_STATE_CONCLUDED) << a.t.r.uart;
    const cc_approach_result_t r = a.result();
    EXPECT_EQ(r.verdict, CC_APPROACH_VERDICT_STOPPED) << "one row: never a correction";
    EXPECT_TRUE(r.rows.low);
    EXPECT_FALSE(r.rows.middle || r.rows.high);
}

TEST(PiLink, WithoutItsSensorsTheStackStallsTheApproach)
{
    Approached a(true, kFace, true, 0.02f, false);
    ASSERT_EQ(a.end, CC_MOTION_STATE_CONCLUDED) << a.t.r.uart;
    EXPECT_EQ(a.result().verdict, CC_APPROACH_VERDICT_STALLED);
    EXPECT_NEAR(a.t.r.y, kPlate + kFace, 0.002) << "the stack stopped it";
    EXPECT_EQ(a.t.r.app.link.revision, a.revision_before);
    EXPECT_EQ(a.t.r.app.selftest.verdict[ST_TOF], ST_SKIP);
}

TEST(PiLink, ADockingBeyondTheBudgetIsRefused)
{
    Linked t(1.5, 1.0, 0.0);
    pi::caps(t.r, 1);
    pi::dock(t.r, 1, CC_DOCK_DIRECTION_X_NEGATIVE, kRear, 0.3f, 1.7f);
    t.r.run_ms(1);
    const cc_motion_status_t s = pi::statuses(t.r).back();
    EXPECT_EQ(s.state, CC_MOTION_STATE_REJECTED);
    EXPECT_EQ(s.cause, CC_MOTION_CAUSE_OUT_OF_REACH);
}

TEST(PiLink, TheDockingProfileIsTheBoards)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    const size_t from = r.sys_frames.size();
    pi::open_link(r);
    r.run_ms(1);
    const auto docking = pi::sent(r, CC_MOTORS_DOCKING_ID, cc_motors_docking_decode, from);
    ASSERT_EQ(docking.size(), 1u) << "sent right after link_ack";
    EXPECT_LE(docking[0].max_approach, r.cfg.dock.max_approach) << "a limit rounds down";
    EXPECT_NEAR(docking[0].max_approach, r.cfg.dock.max_approach, 1e-3);
    r.run_ms(1000);
    EXPECT_EQ(pi::sent(r, CC_MOTORS_DOCKING_ID, cc_motors_docking_decode, from).size(), 2u);
}

TEST(PiLink, TheStallWindowIsTheBoards)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    const size_t from = r.sys_frames.size();
    pi::open_link(r);
    r.run_ms(1);
    const auto stall = pi::sent(r, CC_MOTORS_STALL_ID, cc_motors_stall_decode, from);
    ASSERT_EQ(stall.size(), 1u) << "sent right after link_ack";
    const float window = r.cfg.motion.stall_window_ms * 1e-3f;
    EXPECT_GE(stall[0].window, window) << "when a blocked result is due rounds up";
    EXPECT_NEAR(stall[0].window, window, 1e-3);
    r.run_ms(1000);
    EXPECT_EQ(pi::sent(r, CC_MOTORS_STALL_ID, cc_motors_stall_decode, from).size(), 2u);
}

// --- Bench console ----------------------------------------------------------------

TEST(PiLink, TheConsoleNeverDrivesBesideThePi)
{
    Linked t;
    for (const char *line : {"goto 1 1 0", "tr 0.2", "rot 90", "spd all 100", "en all 1", "pose 1 1 0", "zero"}) {
        t.r.uart.clear();
        t.r.command(line);
        EXPECT_NE(t.r.uart.find("the Pi link is open"), std::string::npos) << line;
    }
    t.r.run_ms(500);
    EXPECT_NEAR(t.r.x, 0.5, 1e-9);
    EXPECT_NEAR(t.table_x(), 0.5, 1e-3);
}

TEST(PiLink, ConsoleStopStopsThePi)
{
    Linked t;
    pi::caps(t.r, 1);
    pi::translate(t.r, 1, 1.5f);
    ASSERT_EQ(pi::drive(t.r, 1, 600), CC_MOTION_STATE_RUNNING);
    t.r.command("alive");
    t.r.command("stop");
    t.r.run_ms(1);
    EXPECT_EQ(pi::statuses(t.r).back().state, CC_MOTION_STATE_STOPPED);
    EXPECT_EQ(pi::statuses(t.r).back().cause, CC_MOTION_CAUSE_REVOKED);
}

TEST(PiLink, AConsoleDeclarationIsANewRevisionVouchingForNothing)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.command("pose 1 1 0");
    r.run_ms(20);
    const auto twist = pi::sent(r, CC_ESTIMATE_TWIST_ID, cc_estimate_twist_decode).back();
    EXPECT_EQ(twist.revision, 1);
    const auto bounds = pi::sent(r, CC_ESTIMATE_BOUNDS_ID, cc_estimate_bounds_decode).back();
    EXPECT_FLOAT_EQ(bounds.x, CC_ESTIMATE_BOUNDS_X_MAX);
}

// --- Robustness -------------------------------------------------------------------

TEST(PiLink, InvalidFramesAreRefusedAndCounted)
{
    Linked t;
    can_frame_t f{};
    f.id = CC_MOTION_GOTO_ID;
    f.len = CC_MOTION_GOTO_SIZE;  // txn zero: reserved
    t.r.pi_send(f);
    f.len = 3;
    f.id = CC_DRIVE_GRANT_ID;
    t.r.pi_send(f);
    f.id = 0x123;  // another node
    t.r.pi_send(f);
    EXPECT_EQ(t.r.app.link.rx_refused, 2u);
    t.r.run_ms(100);
    EXPECT_NEAR(t.r.x, 0.5, 1e-9);
}

TEST(PiLink, AnUnencodableEstimateIsNotSentNeverClipped)
{
    SimRobot r;
    r.boot();
    r.run_ms(600);
    r.app.odo.x[ODO_X] = 40.0f;  // beyond the 32.767 m of estimate_pose.x
    const size_t from = r.sys_frames.size();
    r.run_ms(20);
    EXPECT_EQ(count(r, CC_ESTIMATE_POSE_ID, from), 0);
    EXPECT_EQ(count(r, CC_ESTIMATE_TWIST_ID, from), 1) << "the Pi assembles nothing without the pose";
    EXPECT_EQ(r.app.link.tx_refused, 1u);
}
