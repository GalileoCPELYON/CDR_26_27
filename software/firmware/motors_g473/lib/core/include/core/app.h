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

#include "can_catalog.h"
#include "core/approach.h"
#include "common/can_frame.h"
#include "common/can_queue.h"
#include "core/cli.h"
#include "core/dock.h"
#include "core/drive.h"
#include "core/encoder.h"
#include "core/envelope.h"
#include "core/i2c_bus.h"
#include "core/lease.h"
#include "core/mks_client.h"
#include "core/motion.h"
#include "core/mpu6050.h"
#include "core/odometry.h"
#include "core/selftest.h"
#include "core/status_led.h"
#include "core/tof.h"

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
    motion_config_t motion;    /* the board's profile: the Pi may only lower it */
    dock_config_t dock;        /* the board's docking profile (ADR-018) */
    approach_config_t approach; /* the gripper's ToF approach (ADR-066) */
    drive_config_t drive;
    envelope_config_t envelope;
    uint32_t firmware_build;   /* sent in motors_identity, zero when unknown */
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
    uint16_t boot_id;            /* drawn at every boot (hardware RNG); zero is replaced */
    void (*uart_write)(void *ctx, const char *s, size_t len);
    void (*set_led)(void *ctx, bool on);
    /* Whether the rear limit switch of side (0 left, 1 right) is pressed, its
     * NC wiring read; a cut wire reads pressed (ADR-065). NULL: no switches,
     * every docking is sensorless. */
    bool (*dock_switch)(void *ctx, unsigned side);
    /* The gripper's ToF sensors (ADR-066): their bus (I2C4) and their XSHUT,
     * row 0 the lowest. NULL: none, every approach stops on a stall. */
    const i2c_bus_t *tof_bus;
    void (*tof_enable)(void *ctx, unsigned row, bool on);
    void *ctx;
    app_board_checks_t checks;
} app_io_t;

/* The Pi link over the CAN catalogue (ADR-048): the motion it asked for, its
 * declarations and the frames waiting for the robot bus. */
typedef struct {
    uint16_t boot_id;
    bool open;
    /* The last motion of the link, accepted or refused. */
    bool caps_valid;
    cc_motion_caps_t caps;
    uint8_t txn;                 /* zero before the first motion of the link */
    cc_motion_state_t state;
    cc_motion_phase_t phase;
    cc_motion_cause_t cause;
    float distance_remaining;
    float angle_remaining;
    motion_kind_t kind;          /* what starts at the first grant */
    float arg[3];                /* goto x, y, theta; rotate angle; translate distance */
    bool dock;                   /* the motion is a docking against contact */
    dock_contact_t contact;
    cc_dock_result_t result;     /* verdict of the last docking, once concluded */
    bool approach;               /* the motion is an approach on the ToF sensors */
    approach_target_t target;
    cc_approach_result_t approach_result; /* verdict of the last approach, once concluded */
    bool started;                /* the motion machine runs from the first grant on */
    uint32_t begun_ms;
    cc_motion_status_t sent;     /* last status sent: a change goes out at once */
    /* Declarations. */
    bool bounds_valid;
    cc_pose_bounds_t bounds;
    uint8_t declared_req;        /* zero before the first declaration of the link */
    cc_declare_verdict_t declared_verdict;
    uint16_t declared_revision;
    /* Estimate. */
    uint16_t revision;           /* of map_from_odom, carried by every estimate */
    envelope_t envelope;
    pose2d_t envelope_odom;      /* odometry where the envelope last advanced */
    can_queue_t tx;
    uint32_t rx_frames;
    uint32_t rx_refused;         /* frames from the Pi the codec refused */
    uint32_t tx_refused;         /* frames the codec refused to encode (not sent) */
} app_link_t;

/* A rear limit switch, read every millisecond. Only a press the docking saw
 * coming counts: released at some point, then pressed. */
typedef struct {
    bool pressed;
    bool armed;                  /* seen released since the approach began */
    bool hit;                    /* pressed since it was armed */
    uint32_t pressed_ms;         /* last millisecond it was, once hit */
} app_switch_t;

typedef enum {
    APP_DOCK_FACE = 0,           /* turning the rear face to the edge */
    APP_DOCK_APPROACH,           /* backing towards it */
    APP_DOCK_PIVOT,              /* pivoting on the one switch pressed */
} app_dock_phase_t;

/* A docking in progress (ADR-053, ADR-065). */
typedef struct {
    bool active;
    app_dock_phase_t phase;
    dock_contact_t contact;
    motion_config_t approach;    /* the approach profile, under the motion's caps */
} app_dock_t;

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
    app_dock_t dock;
    app_switch_t dock_switch[2]; /* left, right */
    tof_t tof;
    struct {
        bool active;             /* an approach runs: the sensors may stop it */
        approach_target_t target;
        approach_rows_t rows;    /* rows a held stone blinds (ADR-072) */
    } approach;
    drive_t drive;
    motion_step_t last_step;
    float ctl_last_distance;   /* odometry at the previous control period */
    float ctl_last_theta;
    float v_meas, w_meas;      /* body velocities measured over the last control period */
    mks_client_t mks;
    lease_t lease;
    uint32_t lease_ms;
    cli_line_t cli;
    float vbat_v;
    float vdda_v;
    uint32_t now_ms;
    app_link_t link;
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
/* A frame from the robot bus: the Pi protocol (ADR-048). */
void app_on_sys_frame(app_t *app, const can_frame_t *f);
void app_on_uart_char(app_t *app, char c);

/* Current pose on the table: the declaration composed with the odometry. */
pose2d_t app_table_pose(const app_t *app);

/* Execute one console line (also used by tests). */
void app_execute(app_t *app, const char *line);

#endif
