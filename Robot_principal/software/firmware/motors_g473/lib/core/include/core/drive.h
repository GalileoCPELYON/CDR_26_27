/*
 * Body velocity loop: turns the (v, w) the motion machine commands into the
 * shaft speeds of the two SERVO42D.
 *
 * The SERVO42D close their own position loop on the motor encoder, so the
 * kinematic feedforward does most of the work. What it cannot see is the
 * contact with the table: drive wheel radius error, wheel slip, a
 * separation that differs from robot.yaml. A PI on v (measured by the
 * casters) and on w (measured by the gyro) removes that steady-state error.
 * The integrators only run while the output is not saturated
 * (conditional integration), and are bounded.
 */
#ifndef CORE_DRIVE_H
#define CORE_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float wheel_radius_m;        /* drive wheels, robot.yaml drive */
    float wheel_separation_m;
    float kp_v, ki_v;            /* 1, 1/s */
    float kp_w, ki_w;
    float i_limit_v;             /* m/s */
    float i_limit_w;             /* rad/s */
    int32_t max_rpm;             /* per wheel */
} drive_config_t;

typedef struct {
    int32_t left_rpm;            /* wheel speed, positive = robot forward */
    int32_t right_rpm;
    float v_ref;                 /* corrected body command sent */
    float w_ref;
    int saturated;
} drive_output_t;

typedef struct {
    drive_config_t cfg;
    float i_v;
    float i_w;
    float last_v;                /* command of the period just measured */
    float last_w;
    bool answered;               /* false from a reset to the first command */
} drive_t;

drive_config_t drive_default_config(float wheel_radius_m, float wheel_separation_m);
void drive_init(drive_t *d, const drive_config_t *cfg);
void drive_reset(drive_t *d);

/* One period: commanded and measured body velocities, period in seconds. */
drive_output_t drive_step(drive_t *d, float v_cmd, float w_cmd, float v_meas, float w_meas, float dt_s);

/* Pure kinematics, exposed for the tests: wheel speeds in rpm (not rounded). */
void drive_kinematics(const drive_config_t *cfg, float v, float w, float *left_rpm, float *right_rpm);

#endif
