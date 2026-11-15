/*
 * The Pi protocol of the actuator board, as the CAN catalogue describes it
 * (galileo_can_catalog/config/catalog.yaml, ADR-048, ADR-069). The Pi side is
 * galileo_hal_can (actuators.py); its fake board follows the same
 * descriptions.
 *
 *  - actuators_link_open stops the lift and the plate where they are, vents
 *    every circuit (what a starting Pi believes, robot.yaml's initial
 *    positions) and opens the link only to a Pi built from the same
 *    catalogue (fingerprint);
 *  - lift_target, plate_target and vacuum_set are set-points: a repeated one
 *    changes nothing, so the Pi sends one again until the state frames echo
 *    it. Refused while the link is closed;
 *  - vacuum_set is also the Pi's liveness: without it for link_timeout_ms the
 *    link closes and everything holds where it is, every pump off;
 *  - the state frames, the heartbeat, the identity and the health are sent
 *    whether a link is open or not.
 */
#include <string.h>

#include "app_internal.h"

#define LIFT_STATE_PERIOD_MS 50u
#define PLATE_STATE_PERIOD_MS 50u
#define VACUUM_STATE_PERIOD_MS 500u
#define HEARTBEAT_PERIOD_MS 100u
#define HEALTH_PERIOD_MS 500u
#define IDENTITY_PERIOD_MS 1000u
/* The AX-12 counts as moving while this far from its set-point. */
#define PLATE_MOVING_TICKS 2

static float saturate(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void queue(app_t *app, bool encoded, uint32_t id, uint32_t size, const uint8_t *data)
{
    if (!encoded) {
        app->link.tx_refused++;
        return;
    }
    can_frame_t f = {.id = id, .len = (uint8_t)size};
    memcpy(f.data, data, size);
    (void)can_queue_push(&app->link.tx, &f);
}

/* Modes between the catalogue and the board. */
static cc_circuit_mode_t wire_mode(vacuum_mode_t m)
{
    return m == VACUUM_SUCTION ? CC_CIRCUIT_MODE_SUCTION
                               : (m == VACUUM_HOLD ? CC_CIRCUIT_MODE_HOLD : CC_CIRCUIT_MODE_RELEASE);
}

static vacuum_mode_t board_mode(cc_circuit_mode_t m)
{
    return m == CC_CIRCUIT_MODE_SUCTION ? VACUUM_SUCTION : (m == CC_CIRCUIT_MODE_HOLD ? VACUUM_HOLD : VACUUM_RELEASE);
}

/* Frames to the Pi ------------------------------------------------------------ */

static void send_identity(app_t *app)
{
    const cc_actuators_identity_t m = {.fingerprint = CC_FINGERPRINT, .firmware_build = app->cfg.firmware_build};
    uint8_t data[CC_ACTUATORS_IDENTITY_SIZE];
    queue(app, cc_actuators_identity_encode(&m, data), CC_ACTUATORS_IDENTITY_ID, CC_ACTUATORS_IDENTITY_SIZE, data);
}

static void send_lift_state(app_t *app)
{
    const lift_t *l = &app->lift;
    const bool homed = lift_homed(l);
    const int32_t position = app->io.stepper_position(app->io.ctx);
    const cc_lift_state_t m = {
        .position = homed ? saturate(app_lift_metres(position), CC_LIFT_STATE_POSITION_MIN, CC_LIFT_STATE_POSITION_MAX)
                          : 0.0f,
        .target = homed ? saturate(app->link.lift_target, CC_LIFT_STATE_TARGET_MIN, CC_LIFT_STATE_TARGET_MAX) : 0.0f,
        .home = app->link.lift_home,
        .status =
            {
                .homed = homed,
                .moving = lift_moving(l),
                .homing = lift_homing(l),
                .bottom_switch = app->io.bottom_switch(app->io.ctx),
                .fault = l->state == LIFT_FAULT || !l->driver_ok,
            },
    };
    uint8_t data[CC_LIFT_STATE_SIZE];
    queue(app, cc_lift_state_encode(&m, data), CC_LIFT_STATE_ID, CC_LIFT_STATE_SIZE, data);
}

static void send_plate_state(app_t *app)
{
    const ax12_t *a = &app->ax12;
    const int32_t gap = (int32_t)a->position - (int32_t)a->goal;
    const float angle = app_plate_radians(a->position);
    const cc_plate_state_t m = {
        .angle = saturate(angle, CC_PLATE_STATE_ANGLE_MIN, CC_PLATE_STATE_ANGLE_MAX),
        /* Before any set-point, the servo is limp where it stands. */
        .target = saturate(app->link.plate_targeted ? app->link.plate_target : angle, CC_PLATE_STATE_TARGET_MIN,
                           CC_PLATE_STATE_TARGET_MAX),
        .status =
            {
                .online = a->online,
                .moving = a->torque && (gap > PLATE_MOVING_TICKS || gap < -PLATE_MOVING_TICKS),
                .torque = a->torque,
                .overload = (a->error & AX12_ERR_OVERLOAD) != 0,
                .overheating = (a->error & AX12_ERR_OVERHEATING) != 0,
                .voltage = (a->error & AX12_ERR_VOLTAGE) != 0,
            },
    };
    uint8_t data[CC_PLATE_STATE_SIZE];
    queue(app, cc_plate_state_encode(&m, data), CC_PLATE_STATE_ID, CC_PLATE_STATE_SIZE, data);
}

static void send_vacuum_state(app_t *app)
{
    const vacuum_mode_t *v = app->vacuum.mode;
    const cc_vacuum_state_t m = {
        .low_left = wire_mode(v[0]),
        .low_right = wire_mode(v[1]),
        .middle_left = wire_mode(v[2]),
        .middle_right = wire_mode(v[3]),
        .high_left = wire_mode(v[4]),
        .high_right = wire_mode(v[5]),
    };
    uint8_t data[CC_VACUUM_STATE_SIZE];
    queue(app, cc_vacuum_state_encode(&m, data), CC_VACUUM_STATE_ID, CC_VACUUM_STATE_SIZE, data);
}

static void send_heartbeat(app_t *app)
{
    const cc_actuators_heartbeat_t m = {
        .boot_id = app->link.boot_id,
        .uptime_ms = app->now_ms,
        .status =
            {
                .link_open = app->link.open,
                .lift_homed = lift_homed(&app->lift),
                .lift_driver_online = app->tmc.online,
                .plate_online = app->ax12.online,
                .bottom_switch = app->io.bottom_switch(app->io.ctx),
            },
    };
    uint8_t data[CC_ACTUATORS_HEARTBEAT_SIZE];
    queue(app, cc_actuators_heartbeat_encode(&m, data), CC_ACTUATORS_HEARTBEAT_ID, CC_ACTUATORS_HEARTBEAT_SIZE,
          data);
}

/* The catalogue lists the self-test items in the board's order, by name. */
#define SELFTEST_BITS(bits, v, verdict)                           \
    do {                                                          \
        (bits).clock = (v)[ST_CLOCK_HSE] == (verdict);            \
        (bits).vdda = (v)[ST_VDDA] == (verdict);                  \
        (bits).battery = (v)[ST_VBAT] == (verdict);               \
        (bits).rail_12v = (v)[ST_V12] == (verdict);               \
        (bits).robot_bus = (v)[ST_CAN_SYS_LOOP] == (verdict);     \
        (bits).lift_driver = (v)[ST_LIFT_DRIVER] == (verdict);    \
        (bits).lift_switch = (v)[ST_LIFT_SWITCH] == (verdict);    \
        (bits).plate_servo = (v)[ST_PLATE_SERVO] == (verdict);    \
    } while (0)

static void send_health(app_t *app)
{
    cc_actuators_health_t m;
    memset(&m, 0, sizeof m);
    SELFTEST_BITS(m.failures, app->selftest.verdict, ST_FAIL);
    SELFTEST_BITS(m.warnings, app->selftest.verdict, ST_WARN);
    m.battery = saturate(app->vbat_v, CC_ACTUATORS_HEALTH_BATTERY_MIN, CC_ACTUATORS_HEALTH_BATTERY_MAX);
    m.rail_12v = saturate(app->v12_v, CC_ACTUATORS_HEALTH_RAIL_12V_MIN, CC_ACTUATORS_HEALTH_RAIL_12V_MAX);
    uint8_t data[CC_ACTUATORS_HEALTH_SIZE];
    queue(app, cc_actuators_health_encode(&m, data), CC_ACTUATORS_HEALTH_ID, CC_ACTUATORS_HEALTH_SIZE, data);
}

/* Frames from the Pi ---------------------------------------------------------- */

void app_link_init(app_t *app)
{
    app_link_t *l = &app->link;
    memset(l, 0, sizeof *l);
    l->boot_id = app->io.boot_id != 0 ? app->io.boot_id : 1u;
    can_queue_init(&l->tx);
}

/* Echo of the set-points: what the mechanisms now hold. */
static void echo_hold(app_t *app)
{
    app->link.lift_target = app_lift_metres(app->lift.target);
    if (app->ax12.torque) {
        app->link.plate_target = app_plate_radians(app->ax12.goal);
    } else {
        app->link.plate_targeted = false;
    }
}

static void on_link_open(app_t *app, const cc_actuators_link_open_t *m)
{
    app_link_t *l = &app->link;
    /* A starting Pi: what ran before stops, the circuits vent. */
    lift_hold(&app->lift, app->io.stepper_position(app->io.ctx));
    ax12_hold(&app->ax12);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        app_circuit(app, i, VACUUM_RELEASE);
    }
    echo_hold(app);
    /* A starting Pi has asked for no homing yet. */
    l->lift_home = 0;
    l->open = m->fingerprint == CC_FINGERPRINT;
    l->last_pi_ms = app->now_ms;
    const cc_actuators_link_ack_t ack = {
        .nonce = m->nonce,
        .boot_id = l->boot_id,
        .verdict = l->open ? CC_LINK_VERDICT_OPEN : CC_LINK_VERDICT_CATALOG_MISMATCH,
    };
    uint8_t data[CC_ACTUATORS_LINK_ACK_SIZE];
    queue(app, cc_actuators_link_ack_encode(&ack, data), CC_ACTUATORS_LINK_ACK_ID, CC_ACTUATORS_LINK_ACK_SIZE, data);
    if (l->open) {
        send_identity(app);
        app_out(app, "pi link open\r\n");
    } else {
        app_out(app, "pi link refused: catalogue %08lX, board %08lX\r\n", (unsigned long)m->fingerprint,
                (unsigned long)CC_FINGERPRINT);
    }
}

static void on_vacuum_set(app_t *app, const cc_vacuum_set_t *m)
{
    const cc_circuit_mode_t modes[VACUUM_CIRCUITS] = {m->low_left,   m->low_right, m->middle_left,
                                                      m->middle_right, m->high_left, m->high_right};
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        app_circuit(app, i, board_mode(modes[i]));
    }
    app->link.last_pi_ms = app->now_ms;
}

void app_link_on_frame(app_t *app, const can_frame_t *f)
{
    app_link_t *l = &app->link;
    if (CC_NODE_OF(f->id) != CC_NODE_ACTUATORS) {
        return;
    }
    bool ok = true;
    bool linked = true;
    switch (f->id) {
    case CC_ACTUATORS_LINK_OPEN_ID: {
        cc_actuators_link_open_t m;
        if ((ok = cc_actuators_link_open_decode(f->data, f->len, &m))) {
            on_link_open(app, &m);
        }
        break;
    }
    case CC_LIFT_TARGET_ID: {
        cc_lift_target_t m;
        if ((ok = cc_lift_target_decode(f->data, f->len, &m)) && (linked = l->open)) {
            l->lift_target = m.position;
            if (m.home != l->lift_home) {
                l->lift_home = m.home;
                app_lift_home(app, m.position);
            } else {
                app_lift_target(app, m.position);
            }
        }
        break;
    }
    case CC_PLATE_TARGET_ID: {
        cc_plate_target_t m;
        if ((ok = cc_plate_target_decode(f->data, f->len, &m)) && (linked = l->open)) {
            l->plate_target = m.angle;
            l->plate_targeted = true;
            app_plate_target(app, m.angle);
        }
        break;
    }
    case CC_VACUUM_SET_ID: {
        cc_vacuum_set_t m;
        if ((ok = cc_vacuum_set_decode(f->data, f->len, &m)) && (linked = l->open)) {
            on_vacuum_set(app, &m);
        }
        break;
    }
    default:
        return; /* not addressed to this board by the Pi */
    }
    l->rx_frames++;
    if (!ok || !linked) {
        l->rx_refused++;
    }
}

/* Every millisecond --------------------------------------------------------------- */

void app_link_tick(app_t *app)
{
    app_link_t *l = &app->link;
    const uint32_t now = app->now_ms;
    if (l->open && now - l->last_pi_ms > app->cfg.link_timeout_ms) {
        /* The Pi went silent: nothing moves without it, nothing is dropped. */
        l->open = false;
        app_hold_all(app);
        echo_hold(app);
        app_out(app, "pi link lost: everything holds, pumps off\r\n");
    }
    if (now % LIFT_STATE_PERIOD_MS == 0) {
        send_lift_state(app);
    }
    if (now % PLATE_STATE_PERIOD_MS == 0) {
        send_plate_state(app);
    }
    if (now % VACUUM_STATE_PERIOD_MS == 0) {
        send_vacuum_state(app);
    }
    if (now % HEARTBEAT_PERIOD_MS == 0) {
        send_heartbeat(app);
    }
    if (now % HEALTH_PERIOD_MS == 0) {
        send_health(app);
    }
    if (now % IDENTITY_PERIOD_MS == 0) {
        send_identity(app);
    }
    if (app->io.sys_bus != NULL) {
        (void)can_queue_flush(&l->tx, app->io.sys_bus);
    }
}
