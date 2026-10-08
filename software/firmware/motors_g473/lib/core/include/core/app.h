/*
 * The board application without any hardware: the firmware's main() wires it
 * to the STM32 peripherals, the host tests wire it to simulated ones (motors,
 * IMU, encoders, buses) and run whole scenarios on a PC.
 *
 * Time base: app_tick() is called once per millisecond. The motion machine
 * and the velocity loop run every CONTROL_PERIOD_MS.
 */
#ifndef CORE_APP_H
#define CORE_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core/can_frame.h"
#include "core/cli.h"
#include "core/drive.h"
#include "core/encoder.h"
#include "core/i2c_bus.h"
#include "core/lease.h"
#include "core/mks_client.h"
#include "core/motion.h"
#include "core/mpu6050.h"
#include "core/odometry.h"
#include "core/selftest.h"
#include "core/status_led.h"

#define APP_CONTROL_PERIOD_MS 20u

typedef struct {
    float wheel_diameter_m;
    float wheel_separation_m;
    int32_t ticks_per_rev;
    uint8_t left_encoder;      /* 1 = ENC1/TIM2/J20, 2 = ENC2/TIM4/J21 */
    int8_t left_encoder_sign;  /* +1 or -1 so that forward motion counts up */
    int8_t right_encoder_sign;
    float gyro_sign;
    uint8_t mks_address[MKS_CLIENT_MOTORS]; /* left, right */
    bool mks_inverted[MKS_CLIENT_MOTORS];
    uint8_t stop_acc;          /* deceleration ramp when a spd lease ends */
    uint8_t drive_acc;         /* SERVO42D ramp between two control periods */
    motion_config_t motion;
    drive_config_t drive;
    uint32_t default_lease_ms;
    float vbat_low_v;
    float vbat_high_v;
} app_config_t;

/* Hardware checks only the board can run; any pointer may be NULL (the
 * corresponding self-test item is then reported SKIP). */
typedef struct {
    bool (*hse_ok)(void *ctx);
    bool (*can_loopback)(void *ctx, unsigned bus); /* 2 = FDCAN2, 3 = FDCAN3 */
    bool (*read_vdda_vbat)(void *ctx, float *vdda_v, float *vbat_v);
    void *ctx;
} app_board_checks_t;

typedef struct {
    const can_port_t *mot_bus;   /* FDCAN2, private MKS bus */
    const can_port_t *sys_bus;   /* FDCAN3, robot bus */
    const i2c_bus_t *imu_bus;    /* I2C3 */
    void (*uart_write)(void *ctx, const char *s, size_t len);
    void (*set_led)(void *ctx, bool on);
    void *ctx;
    app_board_checks_t checks;
} app_io_t;

typedef struct {
    app_config_t cfg;
    app_io_t io;

    selftest_t selftest;
    led_mode_t led_mode;
    mpu6050_t imu;
    bool imu_ok;
    mpu6050_sample_t imu_sample;
    uint32_t imu_errors;
    encoder_t enc[2];          /* [0] ENC1, [1] ENC2 */
    bool enc_started;
    odometry_t odo;
    int32_t odo_dl, odo_dr;    /* encoder counts since the last estimator step */
    pose2d_t map_from_odom;    /* table correction: declarations (ADR-012) */
    motion_t motion;
    drive_t drive;
    motion_step_t last_step;
    float ctl_last_distance;   /* odometry at the previous control period */
    float ctl_last_theta;
    mks_client_t mks;
    lease_t lease;
    uint32_t lease_ms;
    cli_line_t cli;
    float vbat_v;
    float vdda_v;
    uint8_t diag_counter;
    uint32_t now_ms;
    uint32_t sys_rx_frames;
} app_t;

app_config_t app_default_config(void);

void app_init(app_t *app, const app_config_t *cfg, const app_io_t *io);

/* Run every self-test item (blocking, about 1 s for the gyro bias) and
 * print the report. Returns the fail mask. */
uint32_t app_selftest(app_t *app, uint32_t now_ms);

/* Raw hardware counters of ENC1 and ENC2. */
void app_tick(app_t *app, uint32_t now_ms, uint32_t enc1_raw, uint32_t enc2_raw);

void app_on_index(app_t *app, unsigned enc_channel, uint32_t captured_raw);
void app_on_mot_frame(app_t *app, const can_frame_t *f);
void app_on_sys_frame(app_t *app, const can_frame_t *f);
void app_on_uart_char(app_t *app, char c);

/* Current pose on the table: the declaration composed with the odometry. */
pose2d_t app_table_pose(const app_t *app);

/* Execute one console line (also used by tests). */
void app_execute(app_t *app, const char *line);

#endif
