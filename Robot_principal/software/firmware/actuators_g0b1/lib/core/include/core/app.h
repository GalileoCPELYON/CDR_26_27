/*
 * The actuator board's application, without hardware: the lift (stepper on
 * a TMC2209, bottom end switch), the plate's AX-12A, the six suction
 * circuits, the Pi protocol of the CAN catalogue (ADR-048, ADR-069) and the
 * bench console. app/main.c wires it to the STM32G0B1, host/ to a PC.
 */
#ifndef CORE_APP_H
#define CORE_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_catalog.h"
#include "common/can_frame.h"
#include "common/can_queue.h"
#include "core/ax12.h"
#include "core/byte_port.h"
#include "core/cli.h"
#include "core/lift.h"
#include "core/selftest.h"
#include "core/supply.h"
#include "core/tmc2209.h"
#include "core/vacuum.h"

#define APP_LED_STATUS 0u
#define APP_LED_CAN 1u

typedef struct {
    lift_config_t lift;
    uint16_t plate_speed;      /* AX-12 moving speed units */
    uint32_t link_timeout_ms;  /* without vacuum_set, the link closes */
    uint32_t firmware_build;   /* sent in actuators_identity, zero when unknown */
} app_config_t;

/* Hardware checks only the board can run; any pointer may be NULL. */
typedef struct {
    bool (*hse_ok)(void *ctx);
    bool (*can_loopback)(void *ctx);
    void *ctx;
} app_board_checks_t;

typedef struct {
    const can_port_t *sys_bus;          /* FDCAN1, robot bus; NULL if it did not start */
    const byte_port_t *tmc_uart;        /* USART2, PDN_UART of the TMC2209 */
    const byte_port_t *ax12_uart;       /* USART1, half duplex */
    uint16_t boot_id;                   /* drawn at every boot; zero is replaced */
    void (*uart_write)(void *ctx, const char *s, size_t len);
    void (*set_led)(void *ctx, unsigned led, bool on);
    /* The step generator: run at rate steps/s (signed, positive up), never
     * past limit; its position in steps, which zero makes 0. */
    void (*stepper_run)(void *ctx, int32_t rate, int32_t limit);
    int32_t (*stepper_position)(void *ctx);
    void (*stepper_zero)(void *ctx);
    void (*stepper_enable)(void *ctx, bool on);
    /* The bottom end switch, its NC wiring read: a cut wire reads pressed. */
    bool (*bottom_switch)(void *ctx);
    void (*pump)(void *ctx, unsigned circuit, bool on);
    void (*valve)(void *ctx, unsigned circuit, bool on);
    /* ADC readings; NULL or false: unknown. */
    bool (*read_supply)(void *ctx, supply_raw_t *raw);
    void *ctx;
    app_board_checks_t checks;
} app_io_t;

typedef struct {
    uint16_t boot_id;
    bool open;
    uint32_t last_pi_ms;         /* last vacuum_set or link_open */
    /* The set-points as the Pi sent them, echoed in the state frames. */
    float lift_target;
    uint8_t lift_home;           /* the Pi's homing count of the last lift_target */
    float plate_target;
    bool plate_targeted;
    can_queue_t tx;
    uint32_t rx_frames;
    uint32_t rx_refused;         /* frames the codec refused, or commands with the link closed */
    uint32_t tx_refused;
} app_link_t;

typedef struct {
    app_config_t cfg;
    app_io_t io;
    selftest_t selftest;
    lift_t lift;
    bool lift_switch_seen;       /* released at some point since boot */
    tmc2209_t tmc;
    ax12_t ax12;
    vacuum_t vacuum;
    bool pump_out[VACUUM_CIRCUITS];
    bool valve_out[VACUUM_CIRCUITS];
    bool enabled_out;
    cli_line_t cli;
    float vdda_v;
    float vbat_v;
    float v12_v;
    uint32_t now_ms;
    app_link_t link;
} app_t;

app_config_t app_default_config(void);
void app_init(app_t *app, const app_config_t *cfg, const app_io_t *io, uint32_t now_ms);
/* The boot checks: clock and robot bus loopback. */
void app_selftest(app_t *app);
/* One millisecond. */
void app_tick(app_t *app, uint32_t now_ms);
/* A frame from the robot bus: the Pi protocol (ADR-069). */
void app_on_sys_frame(app_t *app, const can_frame_t *f);
void app_on_tmc_byte(app_t *app, uint8_t byte);
void app_on_ax12_byte(app_t *app, uint8_t byte);
void app_on_uart_char(app_t *app, char c);
void app_execute(app_t *app, const char *line);

/* Conversions between the catalogue's units and the mechanisms'. */
int32_t app_lift_steps(float metres);
float app_lift_metres(int32_t steps);
uint16_t app_plate_ticks(float radians);
float app_plate_radians(uint16_t ticks);

#endif
