/*
 * Dead reckoning on the two odometry casters (ADR-005): the encoders give the
 * travelled distance, the gyro gives the heading. The encoder heading is kept
 * alongside as the redundant estimate that the future EKF will cross-check.
 *
 * The gyro bias drifts with temperature; it is re-estimated whenever both
 * wheels have stood still long enough (zero-velocity update), so a match that
 * starts with a stale bias corrects itself at the first stop.
 */
#ifndef CORE_ODOMETRY_H
#define CORE_ODOMETRY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float meters_per_tick_left;
    float meters_per_tick_right;
    float wheel_separation_m;
    float gyro_sign;              /* +1 or -1: board mounting of the IMU z axis */
    uint32_t still_time_ms;       /* standstill time before a bias update */
    float bias_alpha;             /* low-pass gain of the bias estimate per sample */
    float divergence_limit_rad;   /* gyro vs encoder heading gap that raises a flag */
} odometry_config_t;

typedef struct {
    odometry_config_t cfg;
    float x_m;
    float y_m;
    float theta_rad;          /* gyro heading, primary */
    float theta_enc_rad;      /* encoder heading, redundant */
    float gyro_bias_rad_s;
    float distance_m;         /* total signed path length */
    uint32_t still_ms;
    bool divergence;          /* sticky until odometry_reset */
} odometry_t;

/* Build a configuration from the geometry of robot.yaml. */
odometry_config_t odometry_config_from_geometry(float wheel_diameter_m, float wheel_separation_m,
                                                int32_t ticks_per_rev);

void odometry_init(odometry_t *odo, const odometry_config_t *cfg);

/* Declare a pose (start sequence, wall recalibration). Clears the
 * divergence flag; keeps the gyro bias. */
void odometry_reset(odometry_t *odo, float x_m, float y_m, float theta_rad);

/* One step: tick deltas since the last step, gyro z rate (rad/s, raw from
 * the IMU, bias not removed) and the step duration. */
void odometry_step(odometry_t *odo, int32_t d_left, int32_t d_right, float gyro_z_rad_s,
                   float dt_s, uint32_t dt_ms);

float odometry_wrap_angle(float a);

#endif
