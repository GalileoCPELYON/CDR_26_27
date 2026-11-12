// The board face to the Pi, as galileo_hal_can drives it (ADR-069).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "fake_pi.h"

extern "C" {
#include "core/board_config.h"
}

namespace {

SimBoard *linked(SimBoard &b)
{
    b.start();
    b.run_ms(300);  // the driver configured, the servo read
    pi::open_link(b);
    b.run_ms(1);
    return &b;
}

}  // namespace

TEST(PiLink, OpensWithTheSameCatalogueOnly)
{
    SimBoard b(12.0, 0x4242);
    b.start();
    b.run_ms(10);
    pi::open_link(b, 0x1357, CC_FINGERPRINT ^ 1u);
    b.run_ms(1);
    auto acks = pi::acks(b);
    ASSERT_EQ(acks.size(), 1u);
    EXPECT_EQ(acks[0].nonce, 0x1357);
    EXPECT_EQ(acks[0].boot_id, 0x4242);
    EXPECT_EQ(acks[0].verdict, CC_LINK_VERDICT_CATALOG_MISMATCH);
    pi::lift(b, 0.02f);
    b.run_ms(500);
    EXPECT_FALSE(b.app.lift.has_target);
    EXPECT_GT(b.app.link.rx_refused, 0u);

    pi::open_link(b, 0x2468);
    b.run_ms(1);
    acks = pi::acks(b);
    ASSERT_EQ(acks.size(), 2u);
    EXPECT_EQ(acks[1].verdict, CC_LINK_VERDICT_OPEN);
    // The identity follows the acknowledgement.
    auto ids = pi::sent(b, CC_ACTUATORS_IDENTITY_ID, cc_actuators_identity_decode);
    ASSERT_FALSE(ids.empty());
    EXPECT_EQ(ids.back().fingerprint, CC_FINGERPRINT);
    EXPECT_TRUE(pi::last_heartbeat(b).status.link_open || (b.run_ms(100), pi::last_heartbeat(b).status.link_open));
}

TEST(PiLink, LiftHomesThenReachesTheSetPointAndEchoesIt)
{
    SimBoard b(12.0);
    linked(b);
    auto s = pi::last_lift(b);
    EXPECT_FALSE(s.status.homed);
    EXPECT_FLOAT_EQ(s.position, 0.0f);
    pi::lift(b, 0.03f);
    pi::alive(b, 300, pi::all(CC_CIRCUIT_MODE_RELEASE));
    EXPECT_TRUE(pi::last_lift(b).status.homing);
    pi::alive(b, 2500, pi::all(CC_CIRCUIT_MODE_RELEASE));
    s = pi::last_lift(b);
    EXPECT_TRUE(s.status.homed);
    EXPECT_FALSE(s.status.moving);
    EXPECT_NEAR(s.position, 0.03f, 0.0001f);
    EXPECT_FLOAT_EQ(s.target, 0.03f);
    EXPECT_NEAR(b.lift_mm(), 30.0, 0.05);
    EXPECT_TRUE(pi::last_heartbeat(b).status.lift_homed);
}

TEST(PiLink, ANewHomingCountHomesTheLiftAgainOnce)
{
    SimBoard b(12.0);
    linked(b);
    pi::lift(b, 0.01f);
    pi::alive(b, 2500, pi::all(CC_CIRCUIT_MODE_RELEASE));
    ASSERT_TRUE(pi::last_lift(b).status.homed);
    EXPECT_EQ(pi::last_lift(b).home, 0u);
    // Too small a slip for the switch to tell: the count still says 10 mm.
    b.lift_lost_mm = 2.0;
    pi::alive(b, 10, pi::all(CC_CIRCUIT_MODE_RELEASE));
    EXPECT_NEAR(b.lift_mm(), 8.0, 0.05);
    pi::lift(b, 0.01f, 1);
    pi::alive(b, 100, pi::all(CC_CIRCUIT_MODE_RELEASE));
    auto s = pi::last_lift(b);
    EXPECT_TRUE(s.status.homing);
    EXPECT_FALSE(s.status.homed);
    EXPECT_EQ(s.home, 1u);
    pi::alive(b, 3000, pi::all(CC_CIRCUIT_MODE_RELEASE));
    s = pi::last_lift(b);
    EXPECT_TRUE(s.status.homed);
    EXPECT_NEAR(s.position, 0.01f, 0.0001f);
    EXPECT_NEAR(b.lift_mm(), 10.0, 0.05);
    // The same count again is the same set-point: nothing homes.
    pi::lift(b, 0.01f, 1);
    pi::alive(b, 100, pi::all(CC_CIRCUIT_MODE_RELEASE));
    EXPECT_TRUE(pi::last_lift(b).status.homed);
    EXPECT_FALSE(pi::last_lift(b).status.homing);
}

TEST(PiLink, AtTheBottomAHomingBacksOffThenPressesTheSwitchAgain)
{
    SimBoard b(12.0);
    linked(b);
    pi::lift(b, 0.0f);
    pi::alive(b, 2500, pi::all(CC_CIRCUIT_MODE_RELEASE));
    ASSERT_TRUE(pi::last_lift(b).status.homed);
    ASSERT_TRUE(b.switch_pressed());
    pi::lift(b, 0.0f, 1);
    double highest = 0.0;
    for (int ms = 0; ms < 2000; ms += 10) {
        pi::alive(b, 10, pi::all(CC_CIRCUIT_MODE_RELEASE));
        highest = std::max(highest, b.lift_mm());
    }
    // Up off the switch, then down onto it.
    EXPECT_GE(highest, LIFT_BACKOFF * 1000.0 - 0.05);
    EXPECT_TRUE(pi::last_lift(b).status.homed);
    EXPECT_TRUE(b.switch_pressed());
    EXPECT_NEAR(b.lift_mm(), 0.0, 0.05);
}

TEST(PiLink, PlateTurnsToItsSetPoint)
{
    SimBoard b;
    linked(b);
    pi::plate(b, 1.5708f);
    pi::alive(b, 1500, pi::all(CC_CIRCUIT_MODE_RELEASE));
    const auto s = pi::last_plate(b);
    EXPECT_TRUE(s.status.online);
    EXPECT_TRUE(s.status.torque);
    EXPECT_FALSE(s.status.moving);
    EXPECT_NEAR(s.angle, 1.5708f, 0.006f);  // within a tick
    EXPECT_FLOAT_EQ(s.target, 1.5708f);
}

TEST(PiLink, CircuitsFollowVacuumSetPumpsOneByOne)
{
    SimBoard b;
    linked(b);
    pi::alive(b, 600, pi::all(CC_CIRCUIT_MODE_RELEASE));
    pi::vacuum(b, pi::all(CC_CIRCUIT_MODE_SUCTION));
    pi::alive(b, 400, pi::all(CC_CIRCUIT_MODE_SUCTION));
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        EXPECT_TRUE(b.pump[i]) << i;
        EXPECT_FALSE(b.valve[i]) << i;
        EXPECT_EQ(b.pump_starts[i], 1u) << "a repeated suction never restarts a pump";
    }
    ASSERT_EQ(b.pump_start_ms.size(), VACUUM_CIRCUITS);
    for (size_t i = 1; i < b.pump_start_ms.size(); i++) {
        EXPECT_GE(b.pump_start_ms[i] - b.pump_start_ms[i - 1], PUMP_STAGGER_MS);
    }
    cc_vacuum_set_t m = pi::all(CC_CIRCUIT_MODE_HOLD);
    m.low_left = CC_CIRCUIT_MODE_RELEASE;
    pi::alive(b, 600, m);
    EXPECT_FALSE(b.pump[0]);
    EXPECT_FALSE(b.pump[1]);
    EXPECT_FALSE(b.valve[1]);
    auto states = pi::sent(b, CC_VACUUM_STATE_ID, cc_vacuum_state_decode);
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.back().low_left, CC_CIRCUIT_MODE_RELEASE);
    EXPECT_EQ(states.back().high_right, CC_CIRCUIT_MODE_HOLD);
}

TEST(PiLink, SilentPiClosesTheLinkEverythingHolds)
{
    SimBoard b(12.0);
    linked(b);
    pi::lift(b, 0.04f);
    pi::alive(b, 1800, pi::all(CC_CIRCUIT_MODE_SUCTION));
    ASSERT_TRUE(b.pump[5]);
    ASSERT_TRUE(b.app.lift.state == LIFT_READY);
    pi::lift(b, 0.0f);
    b.run_ms(200);  // going down, then the Pi falls silent
    const double moving_at = b.lift_mm();
    b.run_ms(400);
    EXPECT_FALSE(b.app.link.open);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        EXPECT_FALSE(b.pump[i]);
        EXPECT_FALSE(b.valve[i]) << "a lost link drops nothing";
        EXPECT_EQ(b.app.vacuum.mode[i], VACUUM_HOLD);
    }
    const double held = b.lift_mm();
    EXPECT_LT(held, moving_at);
    b.run_ms(500);
    EXPECT_NEAR(b.lift_mm(), held, 1.0);  // stopped, after its braking
    EXPECT_FALSE(pi::last_heartbeat(b).status.link_open);
    // Closed: set-points are refused until the Pi opens it again.
    pi::lift(b, 0.0f);
    b.run_ms(500);
    EXPECT_GT(b.lift_mm(), 1.0);
}

TEST(PiLink, ANewLinkStopsAndVents)
{
    SimBoard b;
    linked(b);
    pi::alive(b, 400, pi::all(CC_CIRCUIT_MODE_SUCTION));
    pi::open_link(b, 0x5151);
    b.run_ms(1);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        EXPECT_FALSE(b.pump[i]);
        EXPECT_TRUE(b.valve[i]);
    }
}

TEST(PiLink, ConsoleDrivesOnlyWithoutAPi)
{
    SimBoard b;
    linked(b);
    b.command("vac all suction");
    EXPECT_NE(b.uart.find("the Pi drives"), std::string::npos);
    EXPECT_EQ(b.app.vacuum.mode[0], VACUUM_RELEASE);
}

TEST(PiLink, PeriodicFramesAndBusLoadOfTheBoard)
{
    SimBoard b;
    b.start();
    b.run_ms(1000);
    auto count = [&b](uint32_t id) {
        size_t n = 0;
        for (const auto &f : b.sys_frames) {
            n += f.id == id ? 1u : 0u;
        }
        return n;
    };
    EXPECT_EQ(count(CC_LIFT_STATE_ID), 20u);
    EXPECT_EQ(count(CC_PLATE_STATE_ID), 20u);
    EXPECT_EQ(count(CC_VACUUM_STATE_ID), 2u);
    EXPECT_EQ(count(CC_ACTUATORS_HEARTBEAT_ID), 10u);
    EXPECT_EQ(count(CC_ACTUATORS_HEALTH_ID), 2u);
    EXPECT_EQ(count(CC_ACTUATORS_IDENTITY_ID), 1u);
    EXPECT_EQ(b.app.link.tx_refused, 0u);
    EXPECT_EQ(b.app.link.tx.dropped, 0u);
    const auto hb = pi::last_heartbeat(b);
    EXPECT_EQ(hb.uptime_ms, 1000u);
    EXPECT_TRUE(hb.status.lift_driver_online);
    EXPECT_TRUE(hb.status.plate_online);
}

TEST(PiLink, FramesForTheMotorBoardAreNotOurs)
{
    SimBoard b;
    linked(b);
    const uint32_t before = b.app.link.rx_frames;
    can_frame_t f{};
    f.id = CC_LINK_OPEN_ID;  // the motor board's
    f.len = CC_LINK_OPEN_SIZE;
    b.pi_send(f);
    EXPECT_EQ(b.app.link.rx_frames, before);
    EXPECT_EQ(pi::acks(b).size(), 1u);
}
