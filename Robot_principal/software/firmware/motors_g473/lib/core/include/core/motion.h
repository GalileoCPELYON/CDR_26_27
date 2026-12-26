/*
 * The three-phase motion machine (ADR-004, ADR-015, ADR-027): rotate towards
 * the target, translate with the heading continuously corrected towards it,
 * rotate to the final heading. Also the single rotation and the straight
 * translation that keeps its initial heading.
 *
 * Proportional speed bounded by v_max / w_max and by the braking speed that
 * stops on the target itself, one control period at a time, a minimum speed,
 * variations bounded by the acceleration limits, and BLOCKED when the
 * remaining distance or angle has not shrunk by a minimum progress within a
 * window. A terminal step always commands zero: safety never depends on a
 * ramp.
 *
 * The tolerances only judge the arrival (ADR-052): a phase that starts within
 * its tolerance does nothing; one that moves aims at the target and stops
 * when one more period would leave more error than stopping now, or once past
 * the target. Stopped by the stall window within its tolerance, it has
 * arrived too. The last stretch of a goto, within the distance tolerance,
 * runs straight along the heading.
 *
 * The minimum speed also bounds the braking speed. The SERVO42D take whole
 * rpm; below about 1 rpm the wheels stop and the stall window would end the
 * motion short of its target.
 *
 * Pure: poses in, body velocity commands out.
 */
#ifndef CORE_MOTION_H
#define CORE_MOTION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float x;
    float y;
    float theta;
} pose2d_t;

/* a then b: b expressed in a's frame, returned in a's parent frame. */
pose2d_t pose2d_compose(pose2d_t a, pose2d_t b);
pose2d_t pose2d_inverse(pose2d_t p);

/* Values match GoToPose.Feedback phase constants. */
typedef enum {
    MOTION_ROTATE_INIT = 0,
    MOTION_TRANSLATE = 1,
    MOTION_ROTATE_FINAL = 2,
} motion_phase_t;

typedef enum {
    MOTION_IDLE = 0,
    MOTION_RUNNING,
    MOTION_SUCCEEDED,
    MOTION_BLOCKED,
} motion_state_t;

typedef enum {
    MOTION_KIND_NONE = 0,
    MOTION_KIND_ROTATE,
    MOTION_KIND_TRANSLATE,
    MOTION_KIND_GOTO,
} motion_kind_t;

typedef struct {
    float v_max, w_max;          /* m/s, rad/s */
    float v_min, w_min;
    float k_lin, k_ang;          /* 1/s */
    float linear_accel_max;      /* m/s^2 */
    float angular_accel_max;     /* rad/s^2 */
    float translation_heading_w_max;
    float dist_tolerance;        /* m */
    float angle_tolerance;       /* rad */
    uint32_t stall_window_ms;
    float min_linear_progress;   /* m within the window */
    float min_angular_progress;  /* rad within the window */
} motion_config_t;

typedef struct {
    motion_state_t state;
    motion_phase_t phase;
    float linear;                /* commanded body velocity */
    float angular;
    float distance_remaining;    /* signed */
    float angle_remaining;
} motion_step_t;

typedef struct {
    motion_config_t cfg;
    motion_kind_t kind;
    motion_phase_t phase;
    pose2d_t target;
    float rotation_target;
    float rotation_sign;         /* side the rotation started from: past the target, it flips */
    bool engaged;                /* the phase started beyond its tolerance and moves */
    bool locked;                 /* goto: the last stretch, straight along the heading */
    pose2d_t translation_start;
    float translation_distance;
    float pivot_y;               /* rotations turn about this body y, not the centre */
    uint32_t progress_anchor_ms;
    float progress_anchor_remaining;
    float last_linear, last_angular;
    uint32_t last_command_ms;
} motion_t;

/* The profile of robot.yaml (robot.motion, ADR-057), compiled into
 * robot_params.h; provisional until measured on the robot (ADR-027). */
motion_config_t motion_default_config(void);

/* The profile lowered to a motion's pace caps, braking included: each limit
 * is the lower of the two, a cap never raises the profile. */
motion_config_t motion_config_capped(const motion_config_t *profile, float v_max, float w_max,
                                     float linear_accel_max, float angular_accel_max);

void motion_init(motion_t *m, const motion_config_t *cfg);

void motion_start_rotate(motion_t *m, pose2d_t pose, float relative_angle, uint32_t now_ms);
void motion_start_translate(motion_t *m, pose2d_t pose, float distance, uint32_t now_ms);
void motion_start_goto(motion_t *m, pose2d_t pose, pose2d_t target, uint32_t now_ms);
/* A rotation about the point of the rear face at body y pivot_y: the base
 * backs as it turns so that point stays where it is across, sliding along
 * (ADR-065). */
void motion_start_pivot(motion_t *m, pose2d_t pose, float relative_angle, float pivot_y, uint32_t now_ms);

/* Forget the active motion (cancel, lease lost, fault). */
void motion_cancel(motion_t *m);

bool motion_active(const motion_t *m);

/* One controller iteration. A terminal state ends the motion. */
motion_step_t motion_step(motion_t *m, pose2d_t pose, uint32_t now_ms);

#endif
