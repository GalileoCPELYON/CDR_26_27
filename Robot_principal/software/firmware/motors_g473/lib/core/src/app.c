#include "core/app.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "app_internal.h"
#include "robot_params.h"
#include "core/vbat.h"

#define DEG2RAD 0.017453292519943f
#define IMU_PERIOD_MS 2u
#define IMU_MAX_ERRORS 50u
#define LIVE_CHECK_PERIOD_MS 100u
#define MKS_VERDICT_DELAY_MS 500u
#define VDDA_NOMINAL_V 3.3f
#define VDDA_TOLERANCE 0.05f
/* A pressed switch still counts this long after it reads released: a lever
 * bounces, and a pivot may lift it a hair (ADR-065). */
#define DOCK_SWITCH_HOLD_MS 100u

void app_out(app_t *app, const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0 || app->io.uart_write == NULL) {
        return;
    }
    size_t len = (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1u;
    app->io.uart_write(app->io.ctx, buf, len);
}

app_config_t app_default_config(void)
{
    app_config_t c = {
        .wheel_diameter_m = ROBOT_ODOM_WHEEL_DIAMETER_M,
        .wheel_separation_m = ROBOT_ODOM_WHEEL_SEPARATION_M,
        .ticks_per_rev = ROBOT_ODOM_TICKS_PER_REV,
        .left_encoder = 1,
        .left_encoder_sign = 1,
        .right_encoder_sign = 1,
        .gyro_sign = 1.0f,
        .mks_address = {1, 2},
        .mks_inverted = {false, true},
        .stop_acc = 200,
        .drive_acc = 240, /* 1 rpm per 0.8 ms: smooths the 20 ms steps, never limits the profile */
        .default_lease_ms = 2000,
        .vbat_low_v = 20.0f,
        .vbat_high_v = 26.5f, /* the input TVS conducts from 26.7 V, the MKS take 24 V */
    };
    c.motion = motion_default_config();
    c.dock = dock_default_config();
    c.approach = approach_default_config();
    c.envelope = envelope_default_config();
    c.drive = drive_default_config(ROBOT_DRIVE_WHEEL_RADIUS_M, ROBOT_DRIVE_WHEEL_SEPARATION_M);
    return c;
}

void app_init(app_t *app, const app_config_t *cfg, const app_io_t *io)
{
    memset(app, 0, sizeof *app);
    app->cfg = *cfg;
    app->io = *io;
    app->led_mode = LED_BOOT;
    app->lease_ms = cfg->default_lease_ms;
    selftest_init(&app->selftest);
    odometry_config_t oc =
        odometry_config_from_geometry(cfg->wheel_diameter_m, cfg->wheel_separation_m, cfg->ticks_per_rev);
    oc.gyro_sign = cfg->gyro_sign;
    odometry_init(&app->odo, &oc);
    motion_init(&app->motion, &cfg->motion);
    drive_init(&app->drive, &cfg->drive);
    mks_client_init(&app->mks, io->mot_bus, cfg->mks_address, cfg->mks_inverted);
    lease_init(&app->lease);
    if (io->imu_bus != NULL) {
        mpu6050_bind(&app->imu, io->imu_bus, MPU6050_ADDR_AD0_LOW);
    }
    app_link_init(app);
}

static void print_report(app_t *app)
{
    char buf[ST_COUNT * 48];
    size_t n = selftest_format(&app->selftest, buf, sizeof buf);
    if (app->io.uart_write != NULL) {
        app->io.uart_write(app->io.ctx, buf, n);
    }
}

static void check_supply(app_t *app)
{
    const app_board_checks_t *ck = &app->io.checks;
    float vdda = 0.0f, vbat = 0.0f;
    if (ck->read_vdda_vbat == NULL || !ck->read_vdda_vbat(ck->ctx, &vdda, &vbat)) {
        selftest_set(&app->selftest, ST_VDDA, ck->read_vdda_vbat ? ST_FAIL : ST_SKIP, "adc");
        selftest_set(&app->selftest, ST_VBAT, ck->read_vdda_vbat ? ST_FAIL : ST_SKIP, "adc");
        return;
    }
    app->vdda_v = vdda;
    app->vbat_v = vbat;
    const bool vdda_ok = fabsf(vdda - VDDA_NOMINAL_V) <= VDDA_NOMINAL_V * VDDA_TOLERANCE;
    selftest_set(&app->selftest, ST_VDDA, vdda_ok ? ST_PASS : ST_FAIL, "%.3f V", (double)vdda);
    switch (vbat_classify(vbat, app->cfg.vbat_low_v, app->cfg.vbat_high_v)) {
    case VBAT_ABSENT:
        selftest_set(&app->selftest, ST_VBAT, ST_SKIP, "absent (USB) %.1f V", (double)vbat);
        break;
    case VBAT_LOW:
        selftest_set(&app->selftest, ST_VBAT, ST_WARN, "low %.1f V", (double)vbat);
        break;
    case VBAT_HIGH:
        selftest_set(&app->selftest, ST_VBAT, ST_FAIL, "high %.1f V", (double)vbat);
        break;
    case VBAT_NOMINAL:
        selftest_set(&app->selftest, ST_VBAT, ST_PASS, "%.1f V", (double)vbat);
        break;
    }
}

static void check_imu(app_t *app)
{
    if (app->io.imu_bus == NULL) {
        selftest_set(&app->selftest, ST_IMU_ID, ST_SKIP, "no bus");
        selftest_set(&app->selftest, ST_IMU_DATA, ST_SKIP, "");
        selftest_set(&app->selftest, ST_IMU_GYRO_BIAS, ST_SKIP, "");
        return;
    }
    mpu6050_status_t st = mpu6050_init(&app->imu);
    if (st == MPU6050_ERR_BUS) {
        selftest_set(&app->selftest, ST_IMU_ID, ST_FAIL, "no answer at 0x%02X", app->imu.addr);
    } else if (st == MPU6050_ERR_WHO_AM_I) {
        selftest_set(&app->selftest, ST_IMU_ID, ST_FAIL, "who=0x%02X", app->imu.who_am_i);
    } else {
        selftest_set(&app->selftest, ST_IMU_ID, ST_PASS, "who=0x%02X", app->imu.who_am_i);
    }
    if (st != MPU6050_OK) {
        selftest_set(&app->selftest, ST_IMU_DATA, ST_SKIP, "");
        selftest_set(&app->selftest, ST_IMU_GYRO_BIAS, ST_SKIP, "");
        app->imu_ok = false;
        return;
    }
    mpu6050_sample_t s;
    if (mpu6050_read(&app->imu, &s) != MPU6050_OK) {
        selftest_set(&app->selftest, ST_IMU_DATA, ST_FAIL, "read");
        app->imu_ok = false;
        return;
    }
    const float g = sqrtf(s.accel_g[0] * s.accel_g[0] + s.accel_g[1] * s.accel_g[1] +
                          s.accel_g[2] * s.accel_g[2]);
    /* The yaw is the chip's z rate times gyro_sign: a module standing up, or
     * face down for that sign, would give a silent or inverted heading. */
    const float up = app->cfg.gyro_sign * s.accel_g[2];
    const bool plausible = up > 0.85f && g < 1.15f && s.temp_c > -20.0f && s.temp_c < 85.0f;
    selftest_set(&app->selftest, ST_IMU_DATA, plausible ? ST_PASS : ST_FAIL, "|a|=%.2fg z=%.2fg %.0fC",
                 (double)g, (double)s.accel_g[2], (double)s.temp_c);
    st = mpu6050_calibrate_gyro(&app->imu, 200, 2, 1.0f);
    if (st == MPU6050_OK) {
        selftest_set(&app->selftest, ST_IMU_GYRO_BIAS, ST_PASS, "z=%.2f dps",
                     (double)app->imu.gyro_bias_dps[2]);
    } else {
        selftest_set(&app->selftest, ST_IMU_GYRO_BIAS, ST_WARN,
                     st == MPU6050_ERR_MOVING ? "moving, retry cal" : "read error");
    }
    app->imu_ok = plausible;
}

/* A switch pressed at rest is a robot against something, or a cut wire. */
static void check_dock_switches(app_t *app)
{
    if (app->io.dock_switch == NULL) {
        selftest_set(&app->selftest, ST_DOCK_SWITCHES, ST_SKIP, "none");
        return;
    }
    const bool left = app->io.dock_switch(app->io.ctx, 0);
    const bool right = app->io.dock_switch(app->io.ctx, 1);
    if (left || right) {
        selftest_set(&app->selftest, ST_DOCK_SWITCHES, ST_WARN, "pressed:%s%s", left ? " L" : "", right ? " R" : "");
    } else {
        selftest_set(&app->selftest, ST_DOCK_SWITCHES, ST_PASS, "released");
    }
}

/* Without its sensors an approach still stops on a stall: a warning. */
static void check_tofs(app_t *app)
{
    if (app->io.tof_bus == NULL || app->io.tof_enable == NULL) {
        selftest_set(&app->selftest, ST_TOF, ST_SKIP, "none");
        return;
    }
    const uint8_t up = tof_init(&app->tof, app->io.tof_bus, app->io.tof_enable, app->io.ctx);
    if (up == (1u << TOF_ROWS) - 1u) {
        selftest_set(&app->selftest, ST_TOF, ST_PASS, "3 up");
    } else {
        selftest_set(&app->selftest, ST_TOF, ST_WARN, "down:%s%s%s", (up & 1u) ? "" : " low",
                     (up & 2u) ? "" : " middle", (up & 4u) ? "" : " high");
    }
}

uint32_t app_selftest(app_t *app, uint32_t now_ms)
{
    const app_board_checks_t *ck = &app->io.checks;
    app->led_mode = LED_BOOT;
    if (app->io.set_led != NULL) {
        app->io.set_led(app->io.ctx, true);
    }
    if (ck->hse_ok != NULL) {
        const bool ok = ck->hse_ok(ck->ctx);
        selftest_set(&app->selftest, ST_CLOCK_HSE, ok ? ST_PASS : ST_FAIL,
                     ok ? "8 MHz, 170 MHz" : "HSE dead, HSI fallback");
    } else {
        selftest_set(&app->selftest, ST_CLOCK_HSE, ST_SKIP, "");
    }
    check_supply(app);
    check_imu(app);
    static const struct {
        selftest_item_t item;
        unsigned bus;
    } loops[] = {{ST_CAN_MOT_LOOP, 2}, {ST_CAN_SYS_LOOP, 3}};
    for (size_t i = 0; i < 2; i++) {
        if (ck->can_loopback == NULL) {
            selftest_set(&app->selftest, loops[i].item, ST_SKIP, "");
        } else {
            const bool ok = ck->can_loopback(ck->ctx, loops[i].bus);
            selftest_set(&app->selftest, loops[i].item, ok ? ST_PASS : ST_FAIL, "FDCAN%u", loops[i].bus);
        }
    }
    selftest_set(&app->selftest, ST_ENC_LEFT, ST_WARN, "turn wheel for index");
    selftest_set(&app->selftest, ST_ENC_RIGHT, ST_WARN, "turn wheel for index");
    selftest_set(&app->selftest, ST_MKS_LEFT, ST_NOT_RUN, "waiting");
    selftest_set(&app->selftest, ST_MKS_RIGHT, ST_NOT_RUN, "waiting");
    check_dock_switches(app);
    check_tofs(app);
    app->now_ms = now_ms;
    app_out(app, "\r\n--- self-test ---\r\n");
    print_report(app);
    return selftest_fail_mask(&app->selftest);
}

static unsigned side_channel(const app_t *app, unsigned side)
{
    /* side 0 = left, 1 = right; returns the encoder index 0 (ENC1) or 1 (ENC2) */
    const unsigned left = app->cfg.left_encoder == 2 ? 1u : 0u;
    return side == 0 ? left : 1u - left;
}

static void set_dock_switches(app_t *app, selftest_verdict_t verdict, const char *detail)
{
    if (app->selftest.verdict[ST_DOCK_SWITCHES] == verdict &&
        strcmp(app->selftest.detail[ST_DOCK_SWITCHES], detail) == 0) {
        return;
    }
    selftest_set(&app->selftest, ST_DOCK_SWITCHES, verdict, "%s", detail);
    app_out(app, "%-14s %s  %s\r\n", selftest_item_name(ST_DOCK_SWITCHES), selftest_verdict_name(verdict), detail);
}

static void update_live_checks(app_t *app)
{
    static const selftest_item_t enc_item[2] = {ST_ENC_LEFT, ST_ENC_RIGHT};
    static const selftest_item_t mks_item[2] = {ST_MKS_LEFT, ST_MKS_RIGHT};
    for (unsigned side = 0; side < 2; side++) {
        const encoder_t *e = &app->enc[side_channel(app, side)];
        selftest_verdict_t before = app->selftest.verdict[enc_item[side]];
        if (e->index_errors > 0) {
            selftest_set(&app->selftest, enc_item[side], ST_FAIL, "%lu bad turns (%ld)",
                         (unsigned long)e->index_errors, (long)e->last_index_error);
        } else if (e->index_count >= 2) {
            selftest_set(&app->selftest, enc_item[side], ST_PASS, "%lu index ok",
                         (unsigned long)e->index_count);
        }
        if (app->selftest.verdict[enc_item[side]] != before) {
            app_out(app, "%-14s %s  %s\r\n", selftest_item_name(enc_item[side]),
                selftest_verdict_name(app->selftest.verdict[enc_item[side]]),
                app->selftest.detail[enc_item[side]]);
        }

        const mks_motor_t *m = &app->mks.motor[side];
        before = app->selftest.verdict[mks_item[side]];
        if (m->link == MKS_LINK_ONLINE) {
            selftest_set(&app->selftest, mks_item[side], ST_PASS, "addr %u", m->address);
        } else if (app->now_ms >= MKS_VERDICT_DELAY_MS) {
            const bool unpowered = app->selftest.verdict[ST_VBAT] == ST_SKIP;
            selftest_set(&app->selftest, mks_item[side], unpowered ? ST_SKIP : ST_FAIL,
                         unpowered ? "no +BATT" : "addr %u silent", m->address);
        }
        if (app->selftest.verdict[mks_item[side]] != before) {
            app_out(app, "%-14s %s  %s\r\n", selftest_item_name(mks_item[side]),
                selftest_verdict_name(app->selftest.verdict[mks_item[side]]),
                app->selftest.detail[mks_item[side]]);
        }
    }
    /* Pressed at boot, then both released: the wiring holds. */
    if (app->selftest.verdict[ST_DOCK_SWITCHES] == ST_WARN && strncmp(app->selftest.detail[ST_DOCK_SWITCHES], "pressed", 7) == 0 &&
        !app->dock_switch[0].pressed && !app->dock_switch[1].pressed) {
        set_dock_switches(app, ST_PASS, "released");
    }
}

pose2d_t app_table_pose(const app_t *app)
{
    const pose2d_t odom = {odometry_x(&app->odo), odometry_y(&app->odo), odometry_theta(&app->odo)};
    return pose2d_compose(app->map_from_odom, odom);
}

void app_declare_pose(app_t *app, pose2d_t table)
{
    /* The whole correction lands in map -> odom; the continuous odometry
     * is never rewritten (ADR-012). */
    const pose2d_t odom = {odometry_x(&app->odo), odometry_y(&app->odo), odometry_theta(&app->odo)};
    app->map_from_odom = pose2d_compose(table, pose2d_inverse(odom));
}

void app_end_motion(app_t *app, uint8_t acc)
{
    motion_cancel(&app->motion);
    app->dock.active = false;
    app->approach.active = false;
    drive_reset(&app->drive);
    mks_client_stop_all(&app->mks, acc);
}

bool app_motors_online(const app_t *app)
{
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        if (app->mks.motor[i].link != MKS_LINK_ONLINE) {
            return false;
        }
    }
    return true;
}

static bool switch_touching(const app_t *app, unsigned side)
{
    const app_switch_t *sw = &app->dock_switch[side];
    return sw->hit && app->now_ms - sw->pressed_ms <= DOCK_SWITCH_HOLD_MS;
}

/* End the docking at the current pose, and say so. */
static void dock_conclude(app_t *app, dock_end_t end)
{
    const bool pi = app_link_drives(app);
    const dock_contact_t contact = app->dock.contact;
    const pose2d_t at = app_table_pose(app);
    app_end_motion(app, 0);
    lease_revoke(&app->lease);
    const dock_verdict_t verdict = dock_judge(&app->cfg.dock, &contact, at, end);
    static const char *const verdicts[] = {
        [DOCK_INFERRED] = "contact inferred",
        [DOCK_UNCONFIRMED] = "contact unconfirmed",
        [DOCK_NO_CONTACT] = "no contact",
        [DOCK_CONFIRMED] = "contact confirmed",
    };
    app_out(app, "dock: %s at x=%.3f y=%.3f th=%.2fdeg\r\n", verdicts[verdict], (double)at.x, (double)at.y,
            (double)(at.theta / DEG2RAD));
    if (app->io.dock_switch != NULL) {
        if (verdict == DOCK_CONFIRMED) {
            set_dock_switches(app, ST_PASS, "contact confirmed");
        } else if (verdict == DOCK_INFERRED && !app->dock_switch[0].pressed && !app->dock_switch[1].pressed) {
            /* The edge stopped the robot and neither switch felt it. */
            set_dock_switches(app, ST_WARN, "silent at contact");
        }
    }
    if (pi) {
        app_link_dock_concluded(app, &contact, verdict, at);
    }
}

/* The rear switches, every millisecond: both pressed during the approach or
 * the pivot is the contact; one alone during the approach starts the pivot
 * on it, the wheels stopped at once (ADR-065). */
static void watch_dock_switches(app_t *app, uint32_t now_ms)
{
    for (unsigned side = 0; side < 2; side++) {
        app_switch_t *sw = &app->dock_switch[side];
        sw->pressed = app->io.dock_switch != NULL && app->io.dock_switch(app->io.ctx, side);
        if (!sw->pressed) {
            sw->armed = true;
        } else if (sw->armed) {
            sw->hit = true;
            sw->pressed_ms = now_ms;
        }
    }
    if (!app->dock.active || app->dock.phase == APP_DOCK_FACE) {
        return;
    }
    const bool left = switch_touching(app, 0);
    const bool right = switch_touching(app, 1);
    if (left && right) {
        dock_conclude(app, DOCK_END_SWITCHES);
        return;
    }
    if (app->dock.phase == APP_DOCK_APPROACH && (left || right)) {
        /* Turn about the pressed switch, its point held on the edge, the
         * free side backing towards the edge; within twice the heading
         * window, or the pivot ends without a contact. */
        const dock_config_t *d = &app->cfg.dock;
        const float pivot_y = left ? d->switch_y : -d->switch_y;
        mks_client_stop_all(&app->mks, 0);
        drive_reset(&app->drive);
        app->dock.phase = APP_DOCK_PIVOT;
        app->motion.cfg = dock_pivot_config(&app->dock.approach, d);
        motion_start_pivot(&app->motion, app_table_pose(app), (left ? -2.0f : 2.0f) * d->max_heading_error, pivot_y,
                           now_ms);
    }
}

/* What the sensors see now: the face distance of each row with a fresh reading. */
static approach_reading_t approach_reading(const app_t *app)
{
    approach_reading_t r;
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        float range = 0.0f;
        r.seen[row] = tof_range(&app->tof, row, app->now_ms, &range);
        r.face_m[row] = r.seen[row] ? approach_face_distance(&app->cfg.approach, range) : 0.0f;
    }
    return r;
}

/* End the approach at the current pose, and say so: stopped by the sensors,
 * or else as the translation ended. */
static void approach_conclude(app_t *app, bool by_sensors, motion_state_t ended)
{
    const bool pi = app_link_drives(app);
    const approach_target_t target = app->approach.target;
    const approach_reading_t raw = approach_reading(app);
    const approach_reading_t reading = approach_sighted(&app->approach.rows, &raw);
    const pose2d_t at = app_table_pose(app);
    app_end_motion(app, 0);
    lease_revoke(&app->lease);
    float across = 0.0f, residual = 0.0f;
    approach_verdict_t verdict = ended == MOTION_BLOCKED ? APPROACH_STALLED : APPROACH_TRAVELLED;
    if (by_sensors) {
        const float bound = target.axis == DOCK_AXIS_X ? app->link.envelope.x : app->link.envelope.y;
        verdict = approach_judge(&app->cfg.approach, &target, at, &reading, bound, &across, &residual);
    }
    uint8_t rows = 0;
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        rows |= reading.seen[row] ? (uint8_t)(1u << row) : 0u;
    }
    static const char *const verdicts[] = {
        [APPROACH_MEASURED] = "stack measured",
        [APPROACH_STOPPED] = "stopped at the stack",
        [APPROACH_STALLED] = "stalled, nothing seen",
        [APPROACH_TRAVELLED] = "travelled, nothing seen",
    };
    app_out(app, "approach: %s at x=%.3f y=%.3f residual=%.4f\r\n", verdicts[verdict], (double)at.x, (double)at.y,
            (double)residual);
    if (pi) {
        app_link_approach_concluded(app, &target, verdict, at, across, residual, rows);
    }
}

/* Every millisecond during an approach: stop as soon as a row sees the face
 * at the stop distance, without waiting for the control period. */
static void watch_approach(app_t *app)
{
    if (!app->approach.active) {
        return;
    }
    const approach_reading_t raw = approach_reading(app);
    approach_note_rows(&app->cfg.approach, &app->approach.rows, &raw);
    const approach_reading_t r = approach_sighted(&app->approach.rows, &raw);
    if (approach_reached(&app->cfg.approach, &r)) {
        approach_conclude(app, true, MOTION_RUNNING);
    }
}

/* Motion machine and velocity loop, every APP_CONTROL_PERIOD_MS. */
static void control(app_t *app, uint32_t now_ms)
{
    const float dt = (float)APP_CONTROL_PERIOD_MS * 1e-3f;
    app->v_meas = (app->odo.distance_m - app->ctl_last_distance) / dt;
    app->w_meas = odometry_wrap_angle(odometry_theta(&app->odo) - app->ctl_last_theta) / dt;
    app->ctl_last_distance = app->odo.distance_m;
    app->ctl_last_theta = odometry_theta(&app->odo);
    if (!motion_active(&app->motion)) {
        return;
    }
    if (app->motion.last_command_ms == now_ms) {
        /* Started this very millisecond, a pivot on a switch: its first
         * command, still zero, would turn the immediate stop into a ramp. */
        return;
    }
    const bool pi = app_link_drives(app);
    if (!app_motors_online(app)) {
        app_end_motion(app, 0);
        lease_revoke(&app->lease);
        app_out(app, "motion aborted: motor offline\r\n");
        if (pi) {
            app_link_motion_ended(app, CC_MOTION_STATE_FAILED, CC_MOTION_CAUSE_MOTORS_OFFLINE);
        }
        return;
    }
    const motion_step_t s = motion_step(&app->motion, app_table_pose(app), now_ms);
    app->last_step = s;
    if (pi) {
        app_link_motion_step(app, &s);
    }
    if (s.state == MOTION_RUNNING) {
        const drive_output_t d = drive_step(&app->drive, s.linear, s.angular, app->v_meas, app->w_meas, dt);
        mks_client_set_speed(&app->mks, 0, d.left_rpm, app->cfg.drive_acc);
        mks_client_set_speed(&app->mks, 1, d.right_rpm, app->cfg.drive_acc);
        return;
    }
    if (app->dock.active && app->dock.phase == APP_DOCK_FACE && s.state == MOTION_SUCCEEDED) {
        /* The rear face to the edge: back towards it, for the believed
         * distance and the margin, under the approach profile. A switch
         * already pressed counts only once it has been seen released. */
        const pose2d_t pose = app_table_pose(app);
        app->dock.phase = APP_DOCK_APPROACH;
        for (unsigned side = 0; side < 2; side++) {
            app_switch_t *sw = &app->dock_switch[side];
            sw->armed = !sw->pressed;
            sw->hit = false;
        }
        drive_reset(&app->drive);
        app->motion.cfg = app->dock.approach;
        motion_start_translate(&app->motion, pose, -dock_budget(&app->cfg.dock, &app->dock.contact, pose), now_ms);
        return;
    }
    if (app->approach.active) {
        approach_conclude(app, false, s.state);
        return;
    }
    if (app->dock.active && app->dock.phase != APP_DOCK_FACE) {
        /* The approach ran out: a stall is the contact, if anything; a pivot
         * that ended never pressed the other switch. */
        dock_end_t end = DOCK_END_ONE_SWITCH;
        if (app->dock.phase == APP_DOCK_APPROACH) {
            end = s.state == MOTION_BLOCKED ? DOCK_END_STALL : DOCK_END_BUDGET;
        }
        dock_conclude(app, end);
        return;
    }
    app_end_motion(app, 0);
    lease_revoke(&app->lease);
    if (s.state == MOTION_SUCCEEDED) {
        app_out(app, "motion done\r\n");
    } else {
        app_out(app, "motion blocked: %.3f m, %.1f deg left\r\n", (double)s.distance_remaining,
            (double)(s.angle_remaining / DEG2RAD));
    }
    if (pi) {
        app_link_motion_ended(app, s.state == MOTION_SUCCEEDED ? CC_MOTION_STATE_SUCCEEDED : CC_MOTION_STATE_BLOCKED,
                              CC_MOTION_CAUSE_NONE);
    }
}

void app_start_motion(app_t *app, const motion_config_t *cfg, motion_kind_t kind, const float arg[3])
{
    const pose2d_t pose = app_table_pose(app);
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        mks_client_set_enable(&app->mks, i, true);
    }
    drive_reset(&app->drive);
    app->motion.cfg = *cfg;
    memset(&app->last_step, 0, sizeof app->last_step);
    if (kind == MOTION_KIND_GOTO) {
        const pose2d_t target = {arg[0], arg[1], odometry_wrap_angle(arg[2])};
        motion_start_goto(&app->motion, pose, target, app->now_ms);
    } else if (kind == MOTION_KIND_ROTATE) {
        motion_start_rotate(&app->motion, pose, arg[0], app->now_ms);
    } else {
        motion_start_translate(&app->motion, pose, arg[0], app->now_ms);
    }
}

void app_start_approach(app_t *app, const motion_config_t *cfg, float distance, const approach_target_t *target)
{
    const float arg[3] = {distance, 0.0f, 0.0f};
    app_start_motion(app, cfg, MOTION_KIND_TRANSLATE, arg);
    app->approach.active = true;
    app->approach.target = *target;
    app->approach.rows = (approach_rows_t){0};
}

void app_start_dock(app_t *app, const motion_config_t *cfg, const dock_contact_t *contact)
{
    const pose2d_t pose = app_table_pose(app);
    const float face[3] = {odometry_wrap_angle(contact->heading - pose.theta), 0.0f, 0.0f};
    app_start_motion(app, cfg, MOTION_KIND_ROTATE, face);
    app->dock.active = true;
    app->dock.phase = APP_DOCK_FACE;
    app->dock.contact = *contact;
    app->dock.approach = dock_approach_config(cfg, &app->cfg.dock);
}

static void start_console_motion(app_t *app, const cli_command_t *c)
{
    if (!app_motors_online(app)) {
        app_out(app, "error: motors offline\r\n");
        return;
    }
    float arg[3] = {c->arg[0], c->arg[1], c->arg[2] * DEG2RAD};
    motion_kind_t kind = MOTION_KIND_GOTO;
    if (c->kind == CLI_ROTATE) {
        kind = MOTION_KIND_ROTATE;
        arg[0] = c->arg[0] * DEG2RAD;
    } else if (c->kind == CLI_TRANSLATE) {
        kind = MOTION_KIND_TRANSLATE;
    }
    app_start_motion(app, &app->cfg.motion, kind, arg);
    lease_grant(&app->lease, app->now_ms, app->lease_ms);
    app_out(app, "ok, lease %lu ms\r\n", (unsigned long)app->lease_ms);
}

void app_tick(app_t *app, uint32_t now_ms, uint32_t enc1_raw, uint32_t enc2_raw)
{
    const uint32_t raw[2] = {enc1_raw, enc2_raw};
    app->now_ms = now_ms;
    if (!app->enc_started) {
        encoder_init(&app->enc[0], 32, raw[0], app->cfg.ticks_per_rev, 2);
        encoder_init(&app->enc[1], 16, raw[1], app->cfg.ticks_per_rev, 2);
        app->enc_started = true;
    }
    int32_t d[2];
    for (unsigned i = 0; i < 2; i++) {
        d[i] = encoder_update(&app->enc[i], raw[i]);
    }
    const int32_t dl = app->cfg.left_encoder_sign * d[side_channel(app, 0)];
    const int32_t dr = app->cfg.right_encoder_sign * d[side_channel(app, 1)];

    if (app->imu_ok && now_ms % IMU_PERIOD_MS == 0) {
        if (mpu6050_read(&app->imu, &app->imu_sample) == MPU6050_OK) {
            app->imu_errors = 0;
        } else if (++app->imu_errors >= IMU_MAX_ERRORS) {
            app->imu_ok = false;
            selftest_set(&app->selftest, ST_IMU_DATA, ST_FAIL, "lost after %u errors", IMU_MAX_ERRORS);
            app_out(app, "IMU lost, heading falls back to the encoders\r\n");
        }
    }
    /* The estimator runs at the IMU rate: the encoder counts of both
     * milliseconds go into one step with the fresh gyro sample. Without the
     * IMU the encoders carry the heading (ADR-005 fallback). */
    app->odo_dl += dl;
    app->odo_dr += dr;
    if (now_ms % IMU_PERIOD_MS == 0) {
        const float gyro_rad_s = app->imu_sample.gyro_dps[2] * DEG2RAD;
        odometry_step(&app->odo, app->odo_dl, app->odo_dr, gyro_rad_s, app->imu_ok,
                      (float)IMU_PERIOD_MS * 1e-3f, IMU_PERIOD_MS);
        app->odo_dl = 0;
        app->odo_dr = 0;
    }

    if (!lease_check(&app->lease, now_ms)) {
        if (motion_active(&app->motion)) {
            const bool pi = app_link_drives(app);
            app_end_motion(app, 0);
            app_out(app, "lease expired: motion cancelled\r\n");
            if (pi) {
                app_link_motion_ended(app, CC_MOTION_STATE_STOPPED, CC_MOTION_CAUSE_EXPIRED);
            }
        }
        for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
            if (app->mks.motor[i].want_rpm != 0) {
                mks_client_stop_all(&app->mks, app->cfg.stop_acc);
                app_out(app, "lease expired: motors stopped\r\n");
                break;
            }
        }
    }
    watch_dock_switches(app, now_ms);
    if (app->io.tof_bus != NULL) {
        tof_tick(&app->tof, now_ms);
    }
    watch_approach(app);
    if (now_ms % APP_CONTROL_PERIOD_MS == 0) {
        control(app, now_ms);
    }
    if (app->io.mot_bus != NULL) {
        mks_client_tick(&app->mks, now_ms);
    }

    if (now_ms % LIVE_CHECK_PERIOD_MS == 0) {
        update_live_checks(app);
    }
    if (selftest_fail_mask(&app->selftest) != 0) {
        app->led_mode = LED_FAULT;
    } else if (app->lease.active) {
        app->led_mode = LED_DRIVING;
    } else {
        app->led_mode = LED_IDLE;
    }
    if (app->io.set_led != NULL) {
        app->io.set_led(app->io.ctx,
                        status_led_on(app->led_mode, selftest_first_failure(&app->selftest), now_ms));
    }
    app_link_tick(app);
}

void app_on_index(app_t *app, unsigned enc_channel, uint32_t captured_raw)
{
    if (app->enc_started && (enc_channel == 1 || enc_channel == 2)) {
        encoder_on_index(&app->enc[enc_channel - 1u], captured_raw);
    }
}

void app_on_mot_frame(app_t *app, const can_frame_t *f)
{
    mks_client_on_frame(&app->mks, f, app->now_ms);
}

void app_on_sys_frame(app_t *app, const can_frame_t *f)
{
    app_link_on_frame(app, f);
}

static void print_status(app_t *app)
{
    const odometry_t *o = &app->odo;
    const pose2d_t t = app_table_pose(app);
    app_out(app, "table x=%.3f y=%.3f th=%.2fdeg motion=%s\r\n", (double)t.x, (double)t.y,
        (double)(t.theta / DEG2RAD), motion_active(&app->motion) ? "running" : "idle");
    app_out(app, "odom x=%.3f y=%.3f th=%.2fdeg (enc %.2fdeg) dist=%.3fm%s\r\n", (double)odometry_x(o),
        (double)odometry_y(o), (double)(odometry_theta(o) / DEG2RAD), (double)(o->theta_enc_rad / DEG2RAD),
        (double)o->distance_m, o->divergence ? " DIVERGENCE" : "");
    app_out(app, "sigma x=%.1fmm y=%.1fmm th=%.2fdeg gyro scale=%+.2f%% fused=%lu rejected=%lu\r\n",
        (double)(sqrtf(o->P[ODO_X][ODO_X]) * 1e3f), (double)(sqrtf(o->P[ODO_Y][ODO_Y]) * 1e3f),
        (double)(sqrtf(o->P[ODO_TH][ODO_TH]) / DEG2RAD), (double)(odometry_scale(o) * 100.0f),
        (unsigned long)o->updates, (unsigned long)o->rejections);
    app_out(app, "vbat=%.2fV vdda=%.3fV imu=%s gz=%.2fdps bias=%.3fdps T=%.1fC\r\n", (double)app->vbat_v,
        (double)app->vdda_v, app->imu_ok ? "ok" : "off", (double)app->imu_sample.gyro_dps[2],
        (double)(odometry_bias(o) / DEG2RAD), (double)app->imu_sample.temp_c);
    for (unsigned ch = 0; ch < 2; ch++) {
        const encoder_t *e = &app->enc[ch];
        app_out(app, "enc%u pos=%ld index=%lu bad=%lu\r\n", ch + 1u, (long)e->position,
            (unsigned long)e->index_count, (unsigned long)e->index_errors);
    }
    static const char *const links[] = {"unknown", "online", "offline"};
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        const mks_motor_t *m = &app->mks.motor[i];
        app_out(app, "mks%c addr=%u %s en=%d want=%ldrpm meas=%drpm enc=%ld txerr=%lu rej=%lu\r\n",
            i == 0 ? 'L' : 'R', m->address, links[m->link], m->acked_enable ? 1 : 0, (long)m->want_rpm,
            m->speed_rpm, (long)m->encoder_addition, (unsigned long)m->tx_errors,
            (unsigned long)m->rx_rejected);
    }
    app_out(app, "rear switches L=%s R=%s\r\n", app->dock_switch[0].pressed ? "pressed" : "released",
            app->dock_switch[1].pressed ? "pressed" : "released");
    app_out(app, "lease %s, %lu ms, %lu expirations\r\n", app->lease.active ? "active" : "off",
        (unsigned long)app->lease_ms, (unsigned long)app->lease.expirations);
    const app_link_t *l = &app->link;
    app_out(app, "pi link %s boot=%04X txn=%u state=%d rev=%u bounds x=%.3fm y=%.3fm th=%.2fdeg\r\n",
        l->open ? "open" : "closed", l->boot_id, l->txn, (int)l->state, l->revision, (double)l->envelope.x,
        (double)l->envelope.y, (double)(l->envelope.theta / DEG2RAD));
    app_out(app, "pi frames rx=%lu refused=%lu tx dropped=%lu unencodable=%lu\r\n", (unsigned long)l->rx_frames,
        (unsigned long)l->rx_refused, (unsigned long)l->tx.dropped, (unsigned long)l->tx_refused);
}

/* With the Pi link open the Pi alone drives and declares (one authority);
 * the console keeps stop, status and the self-test. */
static bool console_may_drive(app_t *app)
{
    if (!app->link.open) {
        return true;
    }
    app_out(app, "error: the Pi link is open, the Pi drives\r\n");
    return false;
}

void app_execute(app_t *app, const char *line)
{
    const cli_command_t c = cli_parse(line);
    switch (c.kind) {
    case CLI_NONE:
        return;
    case CLI_ERROR:
        app_out(app, "error: %s\r\n", c.error);
        return;
    case CLI_HELP:
        app_out(app, "%s", cli_help_text);
        return;
    case CLI_STATUS:
        print_status(app);
        return;
    case CLI_SELFTEST:
        app_selftest(app, app->now_ms);
        return;
    case CLI_ENABLE:
        if (!console_may_drive(app)) {
            return;
        }
        for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
            if (c.motors & (1u << i)) {
                mks_client_set_enable(&app->mks, i, c.value != 0);
            }
        }
        app_out(app, "ok\r\n");
        return;
    case CLI_SPEED:
        if (!console_may_drive(app)) {
            return;
        }
        if (motion_active(&app->motion)) {
            app_end_motion(app, 0);
            app_out(app, "motion cancelled\r\n");
        }
        for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
            if (c.motors & (1u << i)) {
                mks_client_set_speed(&app->mks, i, c.value, c.acc);
            }
        }
        lease_grant(&app->lease, app->now_ms, app->lease_ms);
        app_out(app, "ok, for %lu ms\r\n", (unsigned long)app->lease_ms);
        return;
    case CLI_STOP:
        if (motion_active(&app->motion)) {
            app_end_motion(app, 0); /* no ramp on a moving robot */
        } else {
            mks_client_stop_all(&app->mks, app->cfg.stop_acc);
        }
        app_link_motion_ended(app, CC_MOTION_STATE_STOPPED, CC_MOTION_CAUSE_REVOKED);
        lease_revoke(&app->lease);
        app_out(app, "ok\r\n");
        return;
    case CLI_LEASE:
        app->lease_ms = (uint32_t)c.value;
        app_out(app, "ok\r\n");
        return;
    case CLI_ZERO:
    case CLI_POSE: {
        if (!console_may_drive(app)) {
            return;
        }
        if (motion_active(&app->motion)) {
            app_out(app, "error: motion in progress\r\n");
            return;
        }
        const pose2d_t p = {c.arg[0], c.arg[1], odometry_wrap_angle(c.arg[2] * DEG2RAD)};
        app_declare_pose(app, p); /* zero: arguments are all 0 */
        app_link_console_declared(app);
        app_out(app, "ok\r\n");
        return;
    }
    case CLI_ALIVE:
        /* Silent on purpose: a tool sends it every second. Never starts
         * anything, only extends what is already running. */
        if (app->lease.active && !app->link.open) {
            lease_grant(&app->lease, app->now_ms, app->lease_ms);
        }
        return;
    case CLI_GOTO:
    case CLI_ROTATE:
    case CLI_TRANSLATE:
        if (console_may_drive(app)) {
            start_console_motion(app, &c);
        }
        return;
    case CLI_CALIBRATE: {
        if (!app->imu_ok) {
            app_out(app, "error: IMU not available\r\n");
            return;
        }
        /* A steady rotation has no spread and would pass as bias: the
         * encoders must confirm the robot is at rest. */
        if (app->odo.still_ms < app->odo.cfg.still_time_ms) {
            app_out(app, "error: robot moving\r\n");
            return;
        }
        mpu6050_status_t st = mpu6050_calibrate_gyro(&app->imu, 200, 2, 1.0f);
        if (st == MPU6050_OK) {
            odometry_restart_bias(&app->odo);
            selftest_set(&app->selftest, ST_IMU_GYRO_BIAS, ST_PASS, "z=%.2f dps",
                         (double)app->imu.gyro_bias_dps[2]);
            app_out(app, "ok, bias z=%.3f dps\r\n", (double)app->imu.gyro_bias_dps[2]);
        } else {
            app_out(app, "error: %s\r\n", st == MPU6050_ERR_MOVING ? "robot moving" : "IMU read");
        }
        return;
    }
    }
}

void app_on_uart_char(app_t *app, char c)
{
    const char *line = cli_feed(&app->cli, c);
    if (line != NULL) {
        app_execute(app, line);
    }
}
