/*
 * The actuator board: mechanisms, supplies, self-test and console. The Pi
 * protocol is in app_link.c.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "app_internal.h"
#include "core/board_config.h"
#include "robot_params.h"

#define SUPPLY_PERIOD_MS 100u
#define LINK_TIMEOUT_MS 500u
#define VDDA_NOMINAL_V 3.3f
#define VDDA_TOLERANCE 0.05f

app_config_t app_default_config(void)
{
    const app_config_t c = {
        .lift = lift_default_config(),
        .plate_speed = (uint16_t)(ROBOT_PLATE_SPEED / AX12_RAD_S_PER_SPEED_UNIT + 0.5f),
        .link_timeout_ms = LINK_TIMEOUT_MS,
        .firmware_build = 0,
    };
    return c;
}

int32_t app_lift_steps(float metres)
{
    return (int32_t)lroundf(metres * LIFT_STEPS_PER_M);
}

float app_lift_metres(int32_t steps)
{
    return (float)steps / LIFT_STEPS_PER_M;
}

uint16_t app_plate_ticks(float radians)
{
    const float a = radians < ROBOT_PLATE_MIN ? ROBOT_PLATE_MIN : (radians > ROBOT_PLATE_MAX ? ROBOT_PLATE_MAX : radians);
    const long t = AX12_ZERO_TICKS + AX12_DIRECTION * lroundf(a / AX12_RAD_PER_TICK);
    return (uint16_t)(t < 0 ? 0 : (t > 1023 ? 1023 : t));
}

float app_plate_radians(uint16_t ticks)
{
    return (float)(AX12_DIRECTION * ((int32_t)ticks - AX12_ZERO_TICKS)) * AX12_RAD_PER_TICK;
}

void app_out(app_t *app, const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0 && app->io.uart_write != NULL) {
        app->io.uart_write(app->io.ctx, buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1u);
    }
}

void app_init(app_t *app, const app_config_t *cfg, const app_io_t *io, uint32_t now_ms)
{
    memset(app, 0, sizeof *app);
    app->cfg = *cfg;
    app->io = *io;
    app->now_ms = now_ms;
    selftest_init(&app->selftest);
    lift_init(&app->lift, &cfg->lift);
    tmc2209_init(&app->tmc, io->tmc_uart);
    ax12_init(&app->ax12, io->ax12_uart, AX12_ID, cfg->plate_speed);
    vacuum_init(&app->vacuum, now_ms);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        /* Outputs written at the first tick. */
        app->pump_out[i] = !app->vacuum.pump[i];
        app->valve_out[i] = !app->vacuum.valve[i];
    }
    app->enabled_out = true;
    app_link_init(app);
}

void app_selftest(app_t *app)
{
    const app_board_checks_t *c = &app->io.checks;
    if (c->hse_ok != NULL) {
        selftest_set(&app->selftest, ST_CLOCK_HSE, c->hse_ok(c->ctx) ? ST_PASS : ST_FAIL);
    }
    if (c->can_loopback != NULL) {
        selftest_set(&app->selftest, ST_CAN_SYS_LOOP, c->can_loopback(c->ctx) ? ST_PASS : ST_FAIL);
    }
}

/* Commands ------------------------------------------------------------------------ */

void app_lift_target(app_t *app, float metres)
{
    const int32_t position = app->io.stepper_position(app->io.ctx);
    if (!lift_set_target(&app->lift, app_lift_steps(metres), position, app->io.bottom_switch(app->io.ctx))) {
        app_out(app, "lift: the TMC2209 is not configured, nothing moves\r\n");
    }
}

void app_lift_home(app_t *app, float metres)
{
    lift_forget(&app->lift);
    app_lift_target(app, metres);
}

void app_plate_target(app_t *app, float radians)
{
    ax12_set_goal(&app->ax12, app_plate_ticks(radians));
}

void app_circuit(app_t *app, unsigned circuit, vacuum_mode_t mode)
{
    vacuum_set(&app->vacuum, circuit, mode, app->now_ms);
}

void app_hold_all(app_t *app)
{
    lift_hold(&app->lift, app->io.stepper_position(app->io.ctx));
    ax12_hold(&app->ax12);
    vacuum_hold_all(&app->vacuum, app->now_ms);
}

/* Every millisecond --------------------------------------------------------------- */

static void outputs(app_t *app)
{
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        if (app->pump_out[i] != app->vacuum.pump[i]) {
            app->pump_out[i] = app->vacuum.pump[i];
            app->io.pump(app->io.ctx, i, app->pump_out[i]);
        }
        if (app->valve_out[i] != app->vacuum.valve[i]) {
            app->valve_out[i] = app->vacuum.valve[i];
            app->io.valve(app->io.ctx, i, app->valve_out[i]);
        }
    }
}

static selftest_verdict_t within(float v, float lo, float hi)
{
    return v >= lo && v <= hi ? ST_PASS : ST_WARN;
}

static void supplies(app_t *app)
{
    supply_raw_t raw;
    if (app->io.read_supply == NULL || !app->io.read_supply(app->io.ctx, &raw)) {
        return;
    }
    app->vdda_v = supply_vdda(raw.vrefint, raw.vrefint_cal);
    if (app->vdda_v <= 0.0f) {
        selftest_set(&app->selftest, ST_VDDA, ST_FAIL);
        return;
    }
    app->vbat_v = supply_divided(raw.vbat, app->vdda_v, VBAT_DIVIDER);
    app->v12_v = supply_divided(raw.v12, app->vdda_v, V12_DIVIDER);
    selftest_set(&app->selftest, ST_VDDA,
                 within(app->vdda_v, VDDA_NOMINAL_V * (1.0f - VDDA_TOLERANCE), VDDA_NOMINAL_V * (1.0f + VDDA_TOLERANCE)));
    if (app->vbat_v < VBAT_ABSENT_V) {
        /* On the probe's 3.3 V alone: nothing to drive. */
        selftest_set(&app->selftest, ST_VBAT, ST_SKIP);
        selftest_set(&app->selftest, ST_V12, ST_SKIP);
        return;
    }
    selftest_set(&app->selftest, ST_VBAT, within(app->vbat_v, VBAT_MIN_V, VBAT_MAX_V));
    selftest_set(&app->selftest, ST_V12, app->v12_v >= V12_MIN_V && app->v12_v <= V12_MAX_V ? ST_PASS : ST_FAIL);
}

static void verdicts(app_t *app)
{
    if (app->tmc.online) {
        selftest_set(&app->selftest, ST_LIFT_DRIVER, ST_PASS);
    } else if (app->tmc.failures > 0) {
        selftest_set(&app->selftest, ST_LIFT_DRIVER, ST_FAIL);
    }
    if (app->lift.state == LIFT_FAULT) {
        selftest_set(&app->selftest, ST_LIFT_SWITCH, ST_FAIL);
    } else if (lift_homed(&app->lift)) {
        selftest_set(&app->selftest, ST_LIFT_SWITCH, ST_PASS);
    }
    if (app->ax12.online) {
        const uint8_t alarms = AX12_ERR_VOLTAGE | AX12_ERR_OVERHEATING | AX12_ERR_OVERLOAD;
        selftest_set(&app->selftest, ST_PLATE_SERVO, (app->ax12.error & alarms) != 0 ? ST_WARN : ST_PASS);
    } else if (app->ax12.failures >= 3) {
        selftest_set(&app->selftest, ST_PLATE_SERVO, ST_FAIL);
    }
}

static void leds(app_t *app)
{
    if (app->io.set_led == NULL) {
        return;
    }
    const bool fault = selftest_mask(&app->selftest, ST_FAIL) != 0;
    const uint32_t half = fault ? 125u : 500u;
    if (app->now_ms % half == 0) {
        app->io.set_led(app->io.ctx, APP_LED_STATUS, (app->now_ms / half) % 2u == 0);
        app->io.set_led(app->io.ctx, APP_LED_CAN, app->link.open);
    }
}

void app_tick(app_t *app, uint32_t now_ms)
{
    app->now_ms = now_ms;
    tmc2209_tick(&app->tmc, now_ms);
    app->lift.driver_ok = app->tmc.online && !app->tmc.drv_err;
    /* Enabled, the stepper holds the lift and what it carries. */
    if (app->enabled_out != app->lift.driver_ok) {
        app->enabled_out = app->lift.driver_ok;
        app->io.stepper_enable(app->io.ctx, app->enabled_out);
    }
    const lift_state_t before = app->lift.state;
    const int32_t position = app->io.stepper_position(app->io.ctx);
    const bool pressed = app->io.bottom_switch(app->io.ctx);
    const lift_command_t c = lift_step(&app->lift, position, pressed);
    if (c.set_zero) {
        app->io.stepper_zero(app->io.ctx);
    }
    app->io.stepper_run(app->io.ctx, c.rate, c.limit);
    if (app->lift.state != before) {
        if (app->lift.state == LIFT_READY) {
            app_out(app, "lift homed\r\n");
        } else if (app->lift.state == LIFT_FAULT) {
            app_out(app, "lift: homing failed, the bottom switch %s\r\n",
                    before == LIFT_BACKING_OFF ? "never released (cut wire?)" : "never pressed");
        } else if (app->lift.state == LIFT_UNHOMED && before == LIFT_READY) {
            app_out(app, "lift: switch pressed above zero, steps lost; homes again at the next set-point\r\n");
        }
    }
    ax12_tick(&app->ax12, now_ms);
    vacuum_tick(&app->vacuum, now_ms);
    outputs(app);
    if (now_ms % SUPPLY_PERIOD_MS == 0) {
        supplies(app);
    }
    verdicts(app);
    app_link_tick(app);
    leds(app);
}

void app_on_tmc_byte(app_t *app, uint8_t byte)
{
    tmc2209_on_byte(&app->tmc, byte);
}

void app_on_ax12_byte(app_t *app, uint8_t byte)
{
    ax12_on_byte(&app->ax12, byte);
}

void app_on_sys_frame(app_t *app, const can_frame_t *f)
{
    app_link_on_frame(app, f);
}

/* Console ---------------------------------------------------------------------------- */

static void status(app_t *app)
{
    static const char *const lift_states[] = {"not homed", "backing off", "homing", "ready", "FAULT"};
    const int32_t position = app->io.stepper_position(app->io.ctx);
    app_out(app, "link %s, boot 0x%04X, up %lu ms\r\n", app->link.open ? "open" : "closed",
            (unsigned)app->link.boot_id, (unsigned long)app->now_ms);
    app_out(app, "lift %s, %.1f mm -> %.1f mm, switch %s, driver %s\r\n", lift_states[app->lift.state],
            (double)(app_lift_metres(position) * 1000.0f), (double)(app_lift_metres(app->lift.target) * 1000.0f),
            app->io.bottom_switch(app->io.ctx) ? "pressed" : "released", app->tmc.online ? "online" : "OFFLINE");
    app_out(app, "plate %s, %.1f deg -> %.1f deg, torque %s, alarms 0x%02X\r\n",
            app->ax12.online ? "online" : "OFFLINE", (double)(app_plate_radians(app->ax12.position) * 57.29578f),
            (double)(app_plate_radians(app->ax12.goal) * 57.29578f), app->ax12.torque ? "on" : "off",
            (unsigned)app->ax12.error);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        app_out(app, "V%u %s pump %s valve %s\r\n", i + 1u, vacuum_mode_name(app->vacuum.mode[i]),
                app->vacuum.pump[i] ? "on" : "off", app->vacuum.valve[i] ? "open" : "shut");
    }
    app_out(app, "battery %.2f V, 12 V %.2f V, VDDA %.3f V\r\n", (double)app->vbat_v, (double)app->v12_v,
            (double)app->vdda_v);
    app_out(app, "can rx %lu (refused %lu), tx refused %lu, dropped %lu\r\n", (unsigned long)app->link.rx_frames,
            (unsigned long)app->link.rx_refused, (unsigned long)app->link.tx_refused,
            (unsigned long)app->link.tx.dropped);
}

void app_execute(app_t *app, const char *line)
{
    const cli_command_t c = cli_parse(line);
    if (c.kind == CLI_NONE) {
        return;
    }
    if (c.kind == CLI_ERROR) {
        app_out(app, "error: %s\r\n", c.error);
        return;
    }
    if (c.kind == CLI_HELP) {
        app_out(app, "%s", cli_help_text);
        return;
    }
    if (c.kind == CLI_STATUS) {
        status(app);
        return;
    }
    if (c.kind == CLI_SELFTEST) {
        char buf[320];
        const size_t n = selftest_format(&app->selftest, buf, sizeof buf);
        app->io.uart_write(app->io.ctx, buf, n);
        return;
    }
    if (app->link.open) {
        app_out(app, "the Pi link is open: the Pi drives\r\n");
        return;
    }
    switch (c.kind) {
    case CLI_HOME:
        app_lift_home(app, 0.0f);
        break;
    case CLI_LIFT:
        app_lift_target(app, c.value / 1000.0f);
        break;
    case CLI_PLATE:
        app_plate_target(app, c.value / 57.29578f);
        break;
    case CLI_VACUUM:
        for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
            if (c.circuit == CLI_ALL_CIRCUITS || c.circuit == i) {
                app_circuit(app, i, c.mode);
            }
        }
        break;
    case CLI_STOP:
        app_hold_all(app);
        break;
    default:
        break;
    }
}

void app_on_uart_char(app_t *app, char c)
{
    const char *line = cli_feed(&app->cli, c);
    if (line != NULL) {
        if (line[0] == '\0') {
            app_out(app, "error: line too long\r\n");
        } else {
            app_execute(app, line);
        }
    }
}
