/*
 * Docking against a table edge (ADR-018, ADR-020, ADR-022, ADR-053): the
 * board's own profile and the pure judgement of a contact. Same semantics as
 * the simulated HAL (galileo_hal_sim recalibration.py).
 *
 * The robot faces the edge, then pushes towards it at the approach speed for
 * the distance it believes separates it from the edge plus a margin: that
 * belief is exactly what drifted. No contact sensor: a stall (no progress
 * within the contact window) is the contact, and it is believed only within
 * the free span along the edge, near the contact coordinate and heading. A
 * believed contact pins the coordinate across the edge and the heading, never
 * the tangential coordinate.
 *
 * Pure: poses in, verdicts and poses out.
 */
#ifndef CORE_DOCK_H
#define CORE_DOCK_H

#include <stdbool.h>
#include <stdint.h>

#include "core/motion.h"

typedef struct {
    float approach_speed;      /* m/s */
    uint32_t contact_window_ms; /* a stall this long is the contact */
    float contact_progress;    /* m to travel within the window not to stall */
    float contact_margin;      /* m pushed beyond the believed distance */
    float max_approach;        /* m: longest believed distance a docking starts from */
    float max_contact_error;   /* m: plausibility only, never a reduced uncertainty */
    float max_heading_error;   /* rad */
} dock_config_t;

typedef enum {
    DOCK_AXIS_X = 0,
    DOCK_AXIS_Y = 1,
} dock_axis_t;

/* What a flush contact against one edge pins down, and where it may happen. */
typedef struct {
    dock_axis_t axis;          /* the table axis across the edge */
    float coordinate;          /* of the reference point, in contact */
    float heading;             /* of the robot pushing the edge */
    float span_min, span_max;  /* free span along the edge */
} dock_contact_t;

typedef enum {
    DOCK_INFERRED = 0,
    DOCK_UNCONFIRMED,
    DOCK_NO_CONTACT,
} dock_verdict_t;

/* Provisional, the simulation's (hal_sim.yaml); to be measured on the robot. */
dock_config_t dock_default_config(void);

/* The coordinate across the edge, and the one along it. */
float dock_across(const dock_contact_t *c, pose2d_t pose);
float dock_along(const dock_contact_t *c, pose2d_t pose);

/* Forward travel the pose still owes before touching; zero at or beyond it:
 * a robot that believes it arrived must push, not reverse. */
float dock_remaining_approach(const dock_contact_t *c, pose2d_t pose);

/* The travel to command towards the edge. */
float dock_budget(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose);

/* The motion profile of the approach: slower, and a short stall window that
 * recognizes a contact, never the coarse one meant for an obstacle. */
motion_config_t dock_approach_config(const motion_config_t *base, const dock_config_t *d);

/* The verdict on how the approach ended. */
dock_verdict_t dock_judge(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, bool stalled);

/* The pose a believed contact makes: across and heading pinned, along kept. */
pose2d_t dock_corrected(const dock_contact_t *c, pose2d_t pose);

#endif
