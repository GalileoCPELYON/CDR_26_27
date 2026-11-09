/*
 * The Pi protocol of the motor board, as the CAN catalogue describes it
 * (galileo_can_catalog/config/catalog.yaml, ADR-048). The Pi side is
 * galileo_hal_can; its fake board (test/fake_board.py) follows the same
 * descriptions.
 *
 *  - link_open forgets every motion and declaration, and opens the link only
 *    to a Pi built from the same catalogue (fingerprint);
 *  - a motion needs its caps (same txn) and an open link; a repeated txn is
 *    answered again, never run twice. Accepted, it runs only under a valid
 *    drive_grant: the motion machine starts at the first grant, and a motion
 *    that never gets one ends stopped after FIRST_GRANT_MS;
 *  - the grant is a duration counted from its reception, held by the same
 *    lease as the console's motions; allowed=false stops at once;
 *  - a declaration needs its bounds (same req) and a robot at rest. It lands
 *    whole in map -> odom, sets the envelope to exactly the bounds and
 *    increments the revision, whose correction leaves before the estimates
 *    that carry it;
 *  - a docking (ADR-053) is a motion like the others, backed into the edge
 *    with the rear face (ADR-065); a contact it believes lands in
 *    map -> odom too and increments the revision, before its dock_result and
 *    its status. Measured by both rear switches, it sets the envelope to
 *    what they measure across the edge and on the heading; inferred from a
 *    stall, it widens the envelope by the shift;
 *  - an approach (ADR-066) is a forward translation the gripper's ToF
 *    sensors stop; a stack face it measures lands one axis in map -> odom,
 *    that bound at most the landmark's tolerance, before its approach_result
 *    and its status.
 */
#include <math.h>
#include <string.h>

#include "app_internal.h"

#define PI_F 3.14159265358979f

/* An accepted motion that receives no grant within this ends stopped. */
#define FIRST_GRANT_MS 500u
#define ESTIMATE_PERIOD_MS 20u
#define STATUS_PERIOD_MS 100u
#define HEARTBEAT_PERIOD_MS 100u
#define CORRECTION_PERIOD_MS 500u
#define HEALTH_PERIOD_MS 500u
#define IDENTITY_PERIOD_MS 1000u

static float saturate(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Queue an encoded frame; a value the codec refused (not finite, out of
 * range) is counted and its frame not sent. */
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

/* Frames to the Pi ------------------------------------------------------------ */

static void send_status(app_t *app)
{
    app_link_t *l = &app->link;
    const cc_motion_status_t m = {
        .txn = l->txn,
        .state = l->state,
        .phase = l->phase,
        .distance_remaining = l->distance_remaining,
        .angle_remaining = l->angle_remaining,
        .cause = l->cause,
    };
    uint8_t data[CC_MOTION_STATUS_SIZE];
    queue(app, cc_motion_status_encode(&m, data), CC_MOTION_STATUS_ID, CC_MOTION_STATUS_SIZE, data);
    l->sent = m;
}

/* A refusal of a motion while another one runs: answered, nothing changes. */
static void send_busy(app_t *app, uint8_t txn)
{
    const cc_motion_status_t m = {
        .txn = txn,
        .state = CC_MOTION_STATE_REJECTED,
        .phase = CC_MOTION_PHASE_NONE,
        .cause = CC_MOTION_CAUSE_BUSY,
    };
    uint8_t data[CC_MOTION_STATUS_SIZE];
    queue(app, cc_motion_status_encode(&m, data), CC_MOTION_STATUS_ID, CC_MOTION_STATUS_SIZE, data);
}

/* Sent on every change of what the status says, not of its distances. */
static void status_changed(app_t *app)
{
    const app_link_t *l = &app->link;
    if (l->sent.txn != l->txn || l->sent.state != l->state || l->sent.phase != l->phase ||
        l->sent.cause != l->cause) {
        send_status(app);
    }
}

static void send_correction(app_t *app)
{
    const cc_correction_t m = {
        .revision = app->link.revision,
        .x = app->map_from_odom.x,
        .y = app->map_from_odom.y,
        .theta = app->map_from_odom.theta,
    };
    uint8_t data[CC_CORRECTION_SIZE];
    queue(app, cc_correction_encode(&m, data), CC_CORRECTION_ID, CC_CORRECTION_SIZE, data);
}

static void send_identity(app_t *app)
{
    const cc_motors_identity_t m = {
        .fingerprint = CC_FINGERPRINT,
        .firmware_build = app->cfg.firmware_build,
    };
    uint8_t data[CC_MOTORS_IDENTITY_SIZE];
    queue(app, cc_motors_identity_encode(&m, data), CC_MOTORS_IDENTITY_ID, CC_MOTORS_IDENTITY_SIZE, data);
}

static void send_docking(app_t *app)
{
    const cc_motors_docking_t m = {.max_approach = app->cfg.dock.max_approach};
    uint8_t data[CC_MOTORS_DOCKING_SIZE];
    queue(app, cc_motors_docking_encode(&m, data), CC_MOTORS_DOCKING_ID, CC_MOTORS_DOCKING_SIZE, data);
}

static void send_stall(app_t *app)
{
    const cc_motors_stall_t m = {.window = (float)app->cfg.motion.stall_window_ms * 1e-3f};
    uint8_t data[CC_MOTORS_STALL_SIZE];
    queue(app, cc_motors_stall_encode(&m, data), CC_MOTORS_STALL_ID, CC_MOTORS_STALL_SIZE, data);
}

static void send_approach_result(app_t *app)
{
    uint8_t data[CC_APPROACH_RESULT_SIZE];
    queue(app, cc_approach_result_encode(&app->link.approach_result, data), CC_APPROACH_RESULT_ID,
          CC_APPROACH_RESULT_SIZE, data);
}

/* What the sensors see ahead of the plate face, for the diagnostics. */
static void send_gripper_ranges(app_t *app)
{
    cc_gripper_ranges_t m;
    memset(&m, 0, sizeof m);
    float face[TOF_ROWS] = {0.0f, 0.0f, 0.0f};
    bool seen[TOF_ROWS] = {false, false, false};
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        float range = 0.0f;
        if (tof_range(&app->tof, row, app->now_ms, &range)) {
            face[row] = approach_face_distance(&app->cfg.approach, range);
            /* Beyond its field, or behind the face: no bit, never a wrong value. */
            seen[row] = face[row] >= CC_GRIPPER_RANGES_LOW_MIN && face[row] <= CC_GRIPPER_RANGES_LOW_MAX;
        }
    }
    m.low = seen[0] ? face[0] : 0.0f;
    m.middle = seen[1] ? face[1] : 0.0f;
    m.high = seen[2] ? face[2] : 0.0f;
    m.seen.low = seen[0];
    m.seen.middle = seen[1];
    m.seen.high = seen[2];
    uint8_t data[CC_GRIPPER_RANGES_SIZE];
    queue(app, cc_gripper_ranges_encode(&m, data), CC_GRIPPER_RANGES_ID, CC_GRIPPER_RANGES_SIZE, data);
}

static void send_dock_result(app_t *app)
{
    uint8_t data[CC_DOCK_RESULT_SIZE];
    queue(app, cc_dock_result_encode(&app->link.result, data), CC_DOCK_RESULT_ID, CC_DOCK_RESULT_SIZE, data);
}

static void send_profile(app_t *app)
{
    const motion_config_t *p = &app->cfg.motion;
    const cc_motors_profile_t m = {
        .linear_speed = p->v_max,
        .angular_speed = p->w_max,
        .linear_acceleration = p->linear_accel_max,
        .angular_acceleration = p->angular_accel_max,
        .distance_tolerance = p->dist_tolerance,
        .angle_tolerance = p->angle_tolerance,
    };
    uint8_t data[CC_MOTORS_PROFILE_SIZE];
    queue(app, cc_motors_profile_encode(&m, data), CC_MOTORS_PROFILE_ID, CC_MOTORS_PROFILE_SIZE, data);
}

static void send_heartbeat(app_t *app)
{
    const cc_motors_heartbeat_t m = {
        .boot_id = app->link.boot_id,
        .uptime_ms = app->now_ms,
        .status =
            {
                .link_open = app->link.open,
                .left_motor_online = app->mks.motor[0].link == MKS_LINK_ONLINE,
                .right_motor_online = app->mks.motor[1].link == MKS_LINK_ONLINE,
                .imu_ok = app->imu_ok,
                .driving = app->lease.active && motion_active(&app->motion),
                .diverged = app->odo.divergence,
                .rear_left_switch = app->dock_switch[0].pressed,
                .rear_right_switch = app->dock_switch[1].pressed,
            },
    };
    uint8_t data[CC_MOTORS_HEARTBEAT_SIZE];
    queue(app, cc_motors_heartbeat_encode(&m, data), CC_MOTORS_HEARTBEAT_ID, CC_MOTORS_HEARTBEAT_SIZE, data);
}

/* The catalogue lists the self-test items in the board's order, by name. */
#define SELFTEST_BITS(bits, v, verdict)                         \
    do {                                                        \
        (bits).clock = (v)[ST_CLOCK_HSE] == (verdict);          \
        (bits).vdda = (v)[ST_VDDA] == (verdict);                \
        (bits).battery = (v)[ST_VBAT] == (verdict);             \
        (bits).imu_id = (v)[ST_IMU_ID] == (verdict);            \
        (bits).imu_data = (v)[ST_IMU_DATA] == (verdict);        \
        (bits).imu_gyro_bias = (v)[ST_IMU_GYRO_BIAS] == (verdict); \
        (bits).left_encoder = (v)[ST_ENC_LEFT] == (verdict);    \
        (bits).right_encoder = (v)[ST_ENC_RIGHT] == (verdict);  \
        (bits).motors_bus = (v)[ST_CAN_MOT_LOOP] == (verdict);  \
        (bits).robot_bus = (v)[ST_CAN_SYS_LOOP] == (verdict);   \
        (bits).left_motor = (v)[ST_MKS_LEFT] == (verdict);      \
        (bits).right_motor = (v)[ST_MKS_RIGHT] == (verdict);    \
        (bits).dock_switches = (v)[ST_DOCK_SWITCHES] == (verdict); \
        (bits).tof_sensors = (v)[ST_TOF] == (verdict);          \
    } while (0)

static void send_health(app_t *app)
{
    cc_motors_health_t m;
    memset(&m, 0, sizeof m);
    SELFTEST_BITS(m.failures, app->selftest.verdict, ST_FAIL);
    SELFTEST_BITS(m.warnings, app->selftest.verdict, ST_WARN);
    /* Diagnostics only: a supply or a temperature beyond its field reads as its end. */
    m.battery = saturate(app->vbat_v, CC_MOTORS_HEALTH_BATTERY_MIN, CC_MOTORS_HEALTH_BATTERY_MAX);
    m.imu_temperature =
        saturate(app->imu_sample.temp_c, CC_MOTORS_HEALTH_IMU_TEMPERATURE_MIN, CC_MOTORS_HEALTH_IMU_TEMPERATURE_MAX);
    uint8_t data[CC_MOTORS_HEALTH_SIZE];
    queue(app, cc_motors_health_encode(&m, data), CC_MOTORS_HEALTH_ID, CC_MOTORS_HEALTH_SIZE, data);
}

/* The four frames of one estimate, all stamped with this millisecond. */
static void send_estimate(app_t *app)
{
    app_link_t *l = &app->link;
    const odometry_t *o = &app->odo;
    const pose2d_t odom = {odometry_x(o), odometry_y(o), odometry_theta(o)};
    envelope_advance(&l->envelope, odom.x - l->envelope_odom.x, odom.y - l->envelope_odom.y,
                     odometry_wrap_angle(odom.theta - l->envelope_odom.theta), (float)ESTIMATE_PERIOD_MS * 1e-3f);
    l->envelope_odom = odom;

    const uint16_t stamp = (uint16_t)(app->now_ms & 0xFFFFu);
    const cc_estimate_pose_t pose = {
        .stamp_ms = stamp,
        .x = odom.x,
        .y = odom.y,
        .theta = odom.theta,
    };
    const cc_estimate_twist_t twist = {
        .stamp_ms = stamp,
        .linear = app->v_meas,
        .angular = app->w_meas,
        .revision = l->revision,
    };
    /* A bound beyond the field saturates: it still says "anywhere". Every
     * other value out of its field is refused by the codec and its frame not
     * sent, so the Pi sees a missing estimate, never a clipped one. */
    const cc_estimate_bounds_t bounds = {
        .stamp_ms = stamp,
        .x = fminf(l->envelope.x, CC_ESTIMATE_BOUNDS_X_MAX),
        .y = fminf(l->envelope.y, CC_ESTIMATE_BOUNDS_Y_MAX),
        .theta = fminf(l->envelope.theta, CC_ESTIMATE_BOUNDS_THETA_MAX),
    };
    const cc_estimate_sigma_t sigma = {
        .stamp_ms = stamp,
        .x = sqrtf(fmaxf(0.0f, o->P[ODO_X][ODO_X])),
        .y = sqrtf(fmaxf(0.0f, o->P[ODO_Y][ODO_Y])),
        .theta = sqrtf(fmaxf(0.0f, o->P[ODO_TH][ODO_TH])),
    };
    uint8_t data[8];
    queue(app, cc_estimate_pose_encode(&pose, data), CC_ESTIMATE_POSE_ID, CC_ESTIMATE_POSE_SIZE, data);
    queue(app, cc_estimate_twist_encode(&twist, data), CC_ESTIMATE_TWIST_ID, CC_ESTIMATE_TWIST_SIZE, data);
    queue(app, cc_estimate_bounds_encode(&bounds, data), CC_ESTIMATE_BOUNDS_ID, CC_ESTIMATE_BOUNDS_SIZE, data);
    queue(app, cc_estimate_sigma_encode(&sigma, data), CC_ESTIMATE_SIGMA_ID, CC_ESTIMATE_SIGMA_SIZE, data);
}

/* Link -------------------------------------------------------------------------- */

static void forget(app_link_t *l)
{
    l->caps_valid = false;
    l->txn = 0;
    l->state = CC_MOTION_STATE_IDLE;
    l->phase = CC_MOTION_PHASE_NONE;
    l->cause = CC_MOTION_CAUSE_NONE;
    l->distance_remaining = 0.0f;
    l->angle_remaining = 0.0f;
    l->kind = MOTION_KIND_NONE;
    l->dock = false;
    l->approach = false;
    l->started = false;
    l->bounds_valid = false;
    l->declared_req = 0;
}

void app_link_init(app_t *app)
{
    app_link_t *l = &app->link;
    memset(l, 0, sizeof *l);
    l->boot_id = app->io.boot_id != 0 ? app->io.boot_id : 1u;
    forget(l);
    l->sent.state = CC_MOTION_STATE_UNKNOWN; /* nothing sent yet */
    envelope_unknown(&l->envelope, &app->cfg.envelope);
    can_queue_init(&l->tx);
}

bool app_link_drives(const app_t *app)
{
    return app->link.state == CC_MOTION_STATE_RUNNING;
}

static void on_link_open(app_t *app, const cc_link_open_t *m)
{
    app_link_t *l = &app->link;
    /* A starting Pi: whatever ran before is stopped and forgotten. */
    if (motion_active(&app->motion)) {
        app_end_motion(app, 0);
    }
    lease_revoke(&app->lease);
    forget(l);
    l->open = m->fingerprint == CC_FINGERPRINT;
    const cc_link_ack_t ack = {
        .nonce = m->nonce,
        .boot_id = l->boot_id,
        .verdict = l->open ? CC_LINK_VERDICT_OPEN : CC_LINK_VERDICT_CATALOG_MISMATCH,
    };
    uint8_t data[CC_LINK_ACK_SIZE];
    queue(app, cc_link_ack_encode(&ack, data), CC_LINK_ACK_ID, CC_LINK_ACK_SIZE, data);
    if (l->open) {
        send_identity(app);
        send_profile(app);
        send_docking(app);
        send_stall(app);
        app_out(app, "pi link open\r\n");
    } else {
        app_out(app, "pi link refused: catalogue %08lX, board %08lX\r\n", (unsigned long)m->fingerprint,
                (unsigned long)CC_FINGERPRINT);
    }
}

/* Motions ----------------------------------------------------------------------- */

static bool caps_valid(const cc_motion_caps_t *c)
{
    return c->linear_speed > 0.0f && c->angular_speed > 0.0f && c->linear_acceleration > 0.0f &&
           c->angular_acceleration > 0.0f;
}

/* contact is NULL, except for a docking; target, except for an approach. */
static void begin(app_t *app, uint8_t txn, motion_kind_t kind, const float arg[3], const dock_contact_t *contact,
                  const approach_target_t *target)
{
    app_link_t *l = &app->link;
    if (txn == l->txn) {
        send_status(app); /* answered again, never run twice */
        return;
    }
    cc_motion_cause_t refusal = CC_MOTION_CAUSE_NONE;
    if (!l->open) {
        refusal = CC_MOTION_CAUSE_LINK_CLOSED;
    } else if (!l->caps_valid || l->caps.txn != txn) {
        refusal = CC_MOTION_CAUSE_INCOMPLETE;
    } else if (l->state == CC_MOTION_STATE_RUNNING || motion_active(&app->motion)) {
        send_busy(app, txn);
        return;
    } else if (!caps_valid(&l->caps)) {
        refusal = CC_MOTION_CAUSE_INVALID;
    } else if (!app_motors_online(app)) {
        refusal = CC_MOTION_CAUSE_MOTORS_OFFLINE;
    } else if (target != NULL && !(arg[0] > 0.0f)) {
        refusal = CC_MOTION_CAUSE_INVALID;
    } else if (contact != NULL && !(contact->span_min <= contact->span_max)) {
        refusal = CC_MOTION_CAUSE_INVALID;
    } else if (contact != NULL &&
               dock_remaining_approach(contact, app_table_pose(app)) > app->cfg.dock.max_approach) {
        /* A long blind push crosses ground the robot cannot see: the Pi
         * navigates near the edge first. */
        refusal = CC_MOTION_CAUSE_OUT_OF_REACH;
    }
    l->txn = txn;
    l->kind = kind;
    l->dock = contact != NULL;
    l->approach = target != NULL;
    if (target != NULL) {
        l->target = *target;
    }
    l->started = false;
    l->begun_ms = app->now_ms;
    l->distance_remaining = 0.0f;
    l->angle_remaining = 0.0f;
    l->phase = CC_MOTION_PHASE_NONE;
    if (refusal != CC_MOTION_CAUSE_NONE) {
        l->state = CC_MOTION_STATE_REJECTED;
        l->cause = refusal;
        send_status(app);
        return;
    }
    memcpy(l->arg, arg, sizeof l->arg);
    const pose2d_t pose = app_table_pose(app);
    if (kind == MOTION_KIND_GOTO) {
        const float dx = arg[0] - pose.x;
        const float dy = arg[1] - pose.y;
        l->phase = CC_MOTION_PHASE_ROTATE_INITIAL;
        l->distance_remaining = hypotf(dx, dy);
        l->angle_remaining = odometry_wrap_angle(atan2f(dy, dx) - pose.theta);
    } else if (contact != NULL) {
        l->contact = *contact;
        l->phase = CC_MOTION_PHASE_FACE_WALL;
        l->distance_remaining = dock_remaining_approach(contact, pose);
        l->angle_remaining = odometry_wrap_angle(contact->heading - pose.theta);
    } else if (kind == MOTION_KIND_ROTATE) {
        l->angle_remaining = arg[0];
    } else {
        l->distance_remaining = arg[0];
    }
    l->state = CC_MOTION_STATE_RUNNING;
    l->cause = CC_MOTION_CAUSE_NONE;
    send_status(app); /* the first running status of a txn is its acceptance */
}

static void on_drive_grant(app_t *app, const cc_drive_grant_t *g)
{
    app_link_t *l = &app->link;
    if (!g->allowed) {
        /* Stops whatever the Pi drives, whatever its txn. */
        if (l->state == CC_MOTION_STATE_RUNNING) {
            app_end_motion(app, 0);
            lease_revoke(&app->lease);
            app_link_motion_ended(app, CC_MOTION_STATE_STOPPED, CC_MOTION_CAUSE_REVOKED);
        }
        return;
    }
    if (g->txn != l->txn || l->state != CC_MOTION_STATE_RUNNING) {
        return; /* a grant for another txn renews nothing */
    }
    const uint32_t duration_ms = (uint32_t)lroundf(g->duration * 1000.0f);
    if (!l->started) {
        if (duration_ms == 0) {
            return;
        }
        if (!app_motors_online(app)) {
            app_link_motion_ended(app, CC_MOTION_STATE_FAILED, CC_MOTION_CAUSE_MOTORS_OFFLINE);
            return;
        }
        const motion_config_t cfg = motion_config_capped(&app->cfg.motion, l->caps.linear_speed, l->caps.angular_speed,
                                                         l->caps.linear_acceleration, l->caps.angular_acceleration);
        if (l->dock) {
            app_start_dock(app, &cfg, &l->contact);
        } else if (l->approach) {
            app_start_approach(app, &cfg, l->arg[0], &l->target);
        } else {
            app_start_motion(app, &cfg, l->kind, l->arg);
        }
        l->started = true;
    }
    lease_grant(&app->lease, app->now_ms, duration_ms);
}

void app_link_motion_step(app_t *app, const motion_step_t *s)
{
    app_link_t *l = &app->link;
    l->distance_remaining = s->distance_remaining;
    l->angle_remaining = s->angle_remaining;
    if (l->dock) {
        l->phase = app->dock.phase == APP_DOCK_FACE ? CC_MOTION_PHASE_FACE_WALL : CC_MOTION_PHASE_APPROACH;
    } else if (l->kind == MOTION_KIND_GOTO) {
        static const cc_motion_phase_t phases[] = {
            [MOTION_ROTATE_INIT] = CC_MOTION_PHASE_ROTATE_INITIAL,
            [MOTION_TRANSLATE] = CC_MOTION_PHASE_TRANSLATE,
            [MOTION_ROTATE_FINAL] = CC_MOTION_PHASE_ROTATE_FINAL,
        };
        l->phase = phases[s->phase];
    }
}

void app_link_motion_ended(app_t *app, cc_motion_state_t state, cc_motion_cause_t cause)
{
    app_link_t *l = &app->link;
    if (l->state != CC_MOTION_STATE_RUNNING) {
        return;
    }
    l->state = state;
    l->cause = cause;
    l->started = false;
    send_status(app);
}

void app_link_dock_concluded(app_t *app, const dock_contact_t *contact, dock_verdict_t verdict, pose2d_t at)
{
    app_link_t *l = &app->link;
    if (l->state != CC_MOTION_STATE_RUNNING || !l->dock) {
        return;
    }
    const dock_config_t *d = &app->cfg.dock;
    if (verdict == DOCK_INFERRED || verdict == DOCK_CONFIRMED) {
        const pose2d_t corrected = dock_corrected(d, contact, at, verdict);
        app_declare_pose(app, corrected);
        if (verdict == DOCK_CONFIRMED) {
            /* Both switches measured where the edge is and which way it runs. */
            envelope_measured(&l->envelope, contact->axis == DOCK_AXIS_X, dock_confirmed_across_bound(d),
                              dock_confirmed_heading_bound(d));
        } else {
            /* A stall is not an independent observation: recentring the
             * pose keeps every position admitted before (ADR-022). */
            envelope_recenter(&l->envelope, corrected.x - at.x, corrected.y - at.y,
                              odometry_wrap_angle(corrected.theta - at.theta));
        }
        l->revision++;
        send_correction(app); /* before the result and any estimate that carry it */
    }
    static const cc_dock_verdict_t verdicts[] = {
        [DOCK_INFERRED] = CC_DOCK_VERDICT_INFERRED,
        [DOCK_UNCONFIRMED] = CC_DOCK_VERDICT_UNCONFIRMED,
        [DOCK_NO_CONTACT] = CC_DOCK_VERDICT_NO_CONTACT,
        [DOCK_CONFIRMED] = CC_DOCK_VERDICT_CONFIRMED,
    };
    /* Diagnostics: a residual beyond its field reads as its end. */
    l->result = (cc_dock_result_t){
        .txn = l->txn,
        .verdict = verdicts[verdict],
        .revision = l->revision,
        .normal_residual = saturate(dock_across(contact, at) - dock_contact_coordinate(d, contact, verdict),
                                    CC_DOCK_RESULT_NORMAL_RESIDUAL_MIN, CC_DOCK_RESULT_NORMAL_RESIDUAL_MAX),
        .heading_residual = odometry_wrap_angle(at.theta - contact->heading),
    };
    send_dock_result(app);
    l->state = CC_MOTION_STATE_CONCLUDED;
    l->cause = CC_MOTION_CAUSE_NONE;
    l->distance_remaining = 0.0f;
    l->angle_remaining = 0.0f;
    l->started = false;
    send_status(app);
}

void app_link_approach_concluded(app_t *app, const approach_target_t *target, approach_verdict_t verdict,
                                 pose2d_t at, float across, float residual, uint8_t rows)
{
    app_link_t *l = &app->link;
    if (l->state != CC_MOTION_STATE_RUNNING || !l->approach) {
        return;
    }
    if (verdict == APPROACH_MEASURED) {
        /* One axis measured, the other and the heading kept; its bound no
         * looser than it was. */
        const bool across_x = target->axis == DOCK_AXIS_X;
        pose2d_t corrected = at;
        if (across_x) {
            corrected.x = across;
        } else {
            corrected.y = across;
        }
        app_declare_pose(app, corrected);
        const float bound = fminf(across_x ? l->envelope.x : l->envelope.y, target->tolerance);
        envelope_measured(&l->envelope, across_x, bound, l->envelope.theta);
        l->revision++;
        send_correction(app); /* before the result and any estimate that carry it */
    }
    static const cc_approach_verdict_t verdicts[] = {
        [APPROACH_MEASURED] = CC_APPROACH_VERDICT_MEASURED,
        [APPROACH_STOPPED] = CC_APPROACH_VERDICT_STOPPED,
        [APPROACH_STALLED] = CC_APPROACH_VERDICT_STALLED,
        [APPROACH_TRAVELLED] = CC_APPROACH_VERDICT_TRAVELLED,
    };
    l->approach_result = (cc_approach_result_t){
        .txn = l->txn,
        .verdict = verdicts[verdict],
        .revision = l->revision,
        .residual = saturate(residual, CC_APPROACH_RESULT_RESIDUAL_MIN, CC_APPROACH_RESULT_RESIDUAL_MAX),
        .rows = {.low = (rows & 1u) != 0u, .middle = (rows & 2u) != 0u, .high = (rows & 4u) != 0u},
    };
    send_approach_result(app);
    l->state = CC_MOTION_STATE_CONCLUDED;
    l->cause = CC_MOTION_CAUSE_NONE;
    l->distance_remaining = 0.0f;
    l->angle_remaining = 0.0f;
    l->started = false;
    send_status(app);
}

/* Declarations -------------------------------------------------------------------- */

static void on_pose_declare(app_t *app, const cc_pose_declare_t *d)
{
    app_link_t *l = &app->link;
    if (l->declared_req == 0 || d->req != l->declared_req) {
        cc_declare_verdict_t verdict = CC_DECLARE_VERDICT_ACCEPTED;
        if (!l->open) {
            verdict = CC_DECLARE_VERDICT_LINK_CLOSED;
        } else if (!l->bounds_valid || l->bounds.req != d->req) {
            verdict = CC_DECLARE_VERDICT_INCOMPLETE;
        } else if (l->state == CC_MOTION_STATE_RUNNING || motion_active(&app->motion)) {
            verdict = CC_DECLARE_VERDICT_MOVING;
        }
        if (verdict == CC_DECLARE_VERDICT_ACCEPTED) {
            const pose2d_t table = {d->x, d->y, odometry_wrap_angle(d->theta)};
            app_declare_pose(app, table);
            envelope_set(&l->envelope, &app->cfg.envelope, l->bounds.x, l->bounds.y, l->bounds.theta);
            l->revision++;
            send_correction(app); /* before any estimate of the new revision */
        }
        l->declared_req = d->req;
        l->declared_verdict = verdict;
        l->declared_revision = l->revision;
    }
    /* A repeated req is answered again, never applied twice. */
    const cc_pose_declared_t m = {
        .req = l->declared_req,
        .verdict = l->declared_verdict,
        .revision = l->declared_revision,
    };
    uint8_t data[CC_POSE_DECLARED_SIZE];
    queue(app, cc_pose_declared_encode(&m, data), CC_POSE_DECLARED_ID, CC_POSE_DECLARED_SIZE, data);
}

void app_link_console_declared(app_t *app)
{
    app_link_t *l = &app->link;
    envelope_unknown(&l->envelope, &app->cfg.envelope);
    l->revision++;
    send_correction(app);
}

/* Reception --------------------------------------------------------------------- */

void app_link_on_frame(app_t *app, const can_frame_t *f)
{
    app_link_t *l = &app->link;
    if (CC_NODE_OF(f->id) != CC_NODE_MOTORS) {
        return;
    }
    l->rx_frames++;
    bool ok = true;
    switch (f->id) {
    case CC_DRIVE_GRANT_ID: {
        cc_drive_grant_t m;
        if ((ok = cc_drive_grant_decode(f->data, f->len, &m))) {
            on_drive_grant(app, &m);
        }
        break;
    }
    case CC_LINK_OPEN_ID: {
        cc_link_open_t m;
        if ((ok = cc_link_open_decode(f->data, f->len, &m))) {
            on_link_open(app, &m);
        }
        break;
    }
    case CC_MOTION_CAPS_ID: {
        cc_motion_caps_t m;
        if ((ok = cc_motion_caps_decode(f->data, f->len, &m))) {
            l->caps = m;
            l->caps_valid = true;
        }
        break;
    }
    case CC_MOTION_GOTO_ID: {
        cc_motion_goto_t m;
        if ((ok = cc_motion_goto_decode(f->data, f->len, &m))) {
            const float arg[3] = {m.x, m.y, m.theta};
            begin(app, m.txn, MOTION_KIND_GOTO, arg, NULL, NULL);
        }
        break;
    }
    case CC_MOTION_ROTATE_ID: {
        cc_motion_rotate_t m;
        if ((ok = cc_motion_rotate_decode(f->data, f->len, &m))) {
            const float arg[3] = {m.angle, 0.0f, 0.0f};
            begin(app, m.txn, MOTION_KIND_ROTATE, arg, NULL, NULL);
        }
        break;
    }
    case CC_MOTION_TRANSLATE_ID: {
        cc_motion_translate_t m;
        if ((ok = cc_motion_translate_decode(f->data, f->len, &m))) {
            const float arg[3] = {m.distance, 0.0f, 0.0f};
            begin(app, m.txn, MOTION_KIND_TRANSLATE, arg, NULL, NULL);
        }
        break;
    }
    case CC_MOTION_DOCK_ID: {
        cc_motion_dock_t m;
        if ((ok = cc_motion_dock_decode(f->data, f->len, &m))) {
            /* The way the robot pushes, its rear first: its heading at
             * contact is the opposite one (ADR-065). */
            const bool along_x = m.direction == CC_DOCK_DIRECTION_X_NEGATIVE || m.direction == CC_DOCK_DIRECTION_X_POSITIVE;
            static const float headings[] = {
                [CC_DOCK_DIRECTION_X_NEGATIVE] = 0.0f,
                [CC_DOCK_DIRECTION_X_POSITIVE] = PI_F,
                [CC_DOCK_DIRECTION_Y_NEGATIVE] = PI_F / 2.0f,
                [CC_DOCK_DIRECTION_Y_POSITIVE] = -PI_F / 2.0f,
            };
            const dock_contact_t contact = {
                .axis = along_x ? DOCK_AXIS_X : DOCK_AXIS_Y,
                .coordinate = m.coordinate,
                .heading = headings[m.direction],
                .span_min = m.span_min,
                .span_max = m.span_max,
            };
            const float none[3] = {0.0f, 0.0f, 0.0f};
            begin(app, m.txn, MOTION_KIND_ROTATE, none, &contact, NULL);
        }
        break;
    }
    case CC_MOTION_APPROACH_ID: {
        cc_motion_approach_t m;
        if ((ok = cc_motion_approach_decode(f->data, f->len, &m))) {
            /* The way the robot drives, front first: its heading. */
            static const float headings[] = {
                [CC_DOCK_DIRECTION_X_NEGATIVE] = PI_F,
                [CC_DOCK_DIRECTION_X_POSITIVE] = 0.0f,
                [CC_DOCK_DIRECTION_Y_NEGATIVE] = -PI_F / 2.0f,
                [CC_DOCK_DIRECTION_Y_POSITIVE] = PI_F / 2.0f,
            };
            const bool along_x = m.direction == CC_DOCK_DIRECTION_X_NEGATIVE || m.direction == CC_DOCK_DIRECTION_X_POSITIVE;
            const approach_target_t target = {
                .axis = along_x ? DOCK_AXIS_X : DOCK_AXIS_Y,
                .heading = headings[m.direction],
                .landmark = m.landmark,
                .coordinate = m.coordinate,
                .tolerance = m.tolerance,
            };
            const float arg[3] = {m.distance, 0.0f, 0.0f};
            begin(app, m.txn, MOTION_KIND_TRANSLATE, arg, NULL, &target);
        }
        break;
    }
    case CC_POSE_BOUNDS_ID: {
        cc_pose_bounds_t m;
        if ((ok = cc_pose_bounds_decode(f->data, f->len, &m))) {
            l->bounds = m;
            l->bounds_valid = true;
        }
        break;
    }
    case CC_POSE_DECLARE_ID: {
        cc_pose_declare_t m;
        if ((ok = cc_pose_declare_decode(f->data, f->len, &m))) {
            on_pose_declare(app, &m);
        }
        break;
    }
    default:
        l->rx_frames--; /* not addressed to this board by the Pi */
        return;
    }
    if (!ok) {
        l->rx_refused++;
    }
}

/* Every millisecond --------------------------------------------------------------- */

void app_link_tick(app_t *app)
{
    app_link_t *l = &app->link;
    const uint32_t now = app->now_ms;
    if (l->state == CC_MOTION_STATE_RUNNING && !l->started && now - l->begun_ms >= FIRST_GRANT_MS) {
        app_link_motion_ended(app, CC_MOTION_STATE_STOPPED, CC_MOTION_CAUSE_EXPIRED);
    }
    status_changed(app);
    if (now % CORRECTION_PERIOD_MS == 0) {
        send_correction(app);
    }
    if (now % ESTIMATE_PERIOD_MS == 0) {
        send_estimate(app);
    }
    if (now % STATUS_PERIOD_MS == 0) {
        /* A terminal result lost on the bus is read again, its verdict first. */
        if (l->state == CC_MOTION_STATE_CONCLUDED) {
            if (l->approach) {
                send_approach_result(app);
            } else {
                send_dock_result(app);
            }
        }
        send_status(app);
    }
    if (now % HEARTBEAT_PERIOD_MS == 0) {
        send_heartbeat(app);
        send_gripper_ranges(app);
    }
    if (now % HEALTH_PERIOD_MS == 0) {
        send_health(app);
    }
    if (now % IDENTITY_PERIOD_MS == 0) {
        send_identity(app);
        send_profile(app);
        send_docking(app);
        send_stall(app);
    }
    if (app->io.sys_bus != NULL) {
        (void)can_queue_flush(&l->tx, app->io.sys_bus);
    }
}
