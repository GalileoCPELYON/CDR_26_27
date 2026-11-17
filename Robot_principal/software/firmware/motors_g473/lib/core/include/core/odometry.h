/*
 * Pose estimation on the two odometry casters and the gyro (ADR-005,
 * ADR-015): an extended Kalman filter on the state
 *
 *     X = [x, y, theta, b, s, k, d, w]
 *
 *   b  gyro z bias (rad/s); true yaw rate = (g - b) / (1 + s), g the gyro reading
 *   s  gyro scale error
 *   k  caster scale error: true distance = measured * (1 + k)
 *   d  left/right caster mismatch: it adds d * distance / separation to the
 *      encoder heading
 *   w  caster separation error: true separation = robot.yaml's * (1 + w)
 *
 * The casters give the travelled distance; the gyro is the primary heading.
 * The encoder heading only informs the error states, never theta directly:
 *
 *  - at standstill (zero-velocity update) the gyro output is pure bias;
 *  - while moving, every window the gyro and encoder heading increments are
 *    compared; their gap observes b, s - w and d (see compare_window).
 *    A gap inconsistent with the covariance (caster slip, robot lifted) is
 *    rejected by a chi-square gate and counted, never fused.
 *
 * The caster calibration errors k, d, w are constant, not noise: carrying
 * them as states keeps the covariance honest (white noise would average
 * them away and make the filter overconfident), and lets the gyro scale be
 * learned only as well as the casters allow. Estimating s is what makes the
 * MPU6050 sensitivity tolerance (+/-3 %) harmless: a few turns bring it
 * down to the caster separation accuracy.
 *
 * The pose is in the continuous odometry frame; declarations and wall
 * contacts belong to the frame above (ADR-012), not here.
 */
#ifndef CORE_ODOMETRY_H
#define CORE_ODOMETRY_H

#include <stdbool.h>
#include <stdint.h>

#define ODO_N 8 /* state size */

enum { ODO_X = 0, ODO_Y, ODO_TH, ODO_B, ODO_S, ODO_K, ODO_D, ODO_W };

typedef struct {
    float meters_per_tick_left;
    float meters_per_tick_right;
    float wheel_separation_m;
    float gyro_sign;              /* +1 or -1: board mounting of the IMU z axis */
    uint32_t still_time_ms;       /* standstill time before zero-velocity updates */
    float divergence_limit_rad;   /* gyro vs raw encoder heading gap that raises a flag */
    uint32_t window_ms;           /* gyro vs encoder comparison window while moving */
    float nis_gate;               /* chi-square gate (1 dof) on that comparison */

    /* Noise model, one sigma. Provisional values, to be measured on the robot. */
    float slip_sigma_rel;         /* random caster slip, fraction of each caster's travel */
    float lateral_sigma_rel;      /* sideways slip, fraction of the distance */
    float gyro_white_rad_s;       /* white noise of one gyro sample */
    float gyro_arw;               /* angle random walk, rad/sqrt(s) */
    float bias_rw;                /* bias random walk, rad/s/sqrt(s) */
    float scale_rw;               /* scale random walk, 1/sqrt(s) */
    /* Initial uncertainty of the error states. */
    float bias0_sigma;            /* bias left after the start-up calibration */
    float scale0_sigma;           /* gyro sensitivity tolerance */
    float distance_scale_sigma;   /* k: caster diameter calibration */
    float diff_scale_sigma;       /* d: left/right caster mismatch */
    float separation_sigma;       /* w: caster separation calibration */
} odometry_config_t;

typedef struct {
    odometry_config_t cfg;
    float x[ODO_N];
    float P[ODO_N][ODO_N];
    float theta_enc_rad;      /* raw encoder heading, for the divergence check */
    float distance_m;         /* total signed path length */
    uint32_t still_ms;
    bool divergence;          /* sticky until odometry_reset */
    /* comparison window */
    uint32_t win_ms;
    float win_gyro_rad;       /* integral of the measured rate (sign applied) */
    float win_enc_rad;
    float win_dist_m;         /* path length of each caster, summed */
    float win_ds_m;           /* signed distance */
    /* statistics */
    uint32_t updates;         /* encoder comparisons fused */
    uint32_t rejections;      /* encoder comparisons refused by the gate */
    float last_nis;
} odometry_t;

/* Build a configuration from the geometry of robot.yaml. */
odometry_config_t odometry_config_from_geometry(float wheel_diameter_m, float wheel_separation_m,
                                                int32_t ticks_per_rev);

void odometry_init(odometry_t *odo, const odometry_config_t *cfg);

/* Restart the odometry frame at a pose with zero pose uncertainty. Clears
 * the divergence flag; keeps what was learned about the gyro. */
void odometry_reset(odometry_t *odo, float x_m, float y_m, float theta_rad);

/* One step: tick deltas since the last step, gyro z rate (rad/s, raw from
 * the IMU) and the step duration. gyro_valid = false (IMU lost) makes the
 * encoders the heading source, with their own uncertainty. */
void odometry_step(odometry_t *odo, int32_t d_left, int32_t d_right, float gyro_z_rad_s,
                   bool gyro_valid, float dt_s, uint32_t dt_ms);

/* Forget the learned bias (after a new hardware calibration of the gyro). */
void odometry_restart_bias(odometry_t *odo);

static inline float odometry_x(const odometry_t *o) { return o->x[ODO_X]; }
static inline float odometry_y(const odometry_t *o) { return o->x[ODO_Y]; }
static inline float odometry_theta(const odometry_t *o) { return o->x[ODO_TH]; }
static inline float odometry_bias(const odometry_t *o) { return o->x[ODO_B]; }
static inline float odometry_scale(const odometry_t *o) { return o->x[ODO_S]; }

/* Corrected yaw rate for a raw gyro sample (sign applied, b and s removed). */
float odometry_rate(const odometry_t *odo, float gyro_z_rad_s);

float odometry_wrap_angle(float a);

#endif
