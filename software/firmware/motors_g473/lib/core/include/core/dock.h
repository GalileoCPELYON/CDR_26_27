/*
 * Docking against a table edge (ADR-018, ADR-020, ADR-022, ADR-053, ADR-065):
 * the board's own profile and the pure judgement of a contact.
 *
 * The robot docks with its rear face: it turns its back to the edge, then
 * backs towards it at the approach speed for the distance it believes
 * separates it from the edge plus a margin: that belief is exactly what
 * drifted. Two limit switches at the ends of the rear face measure the
 * contact: both pressed is the contact, one alone makes the robot pivot on it
 * until the other is. They trigger a little before the face meets the edge
 * (trigger_reach). Switches silent at a stall fall back on the sensorless
 * rule: the stall (no progress within the contact window) is the contact.
 * Either is believed only within the free span along the edge, near the
 * contact coordinate and heading, and pins the coordinate across the edge and
 * the heading, never the tangential coordinate.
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
    float switch_y;            /* m: each rear switch this far from the axis, left (+y) and right */
    float trigger_reach;       /* m: the rear face's distance to the edge when a switch triggers */
    float switch_tolerance;    /* m: error of the position both switches measure */
} dock_config_t;

typedef enum {
    DOCK_AXIS_X = 0,
    DOCK_AXIS_Y = 1,
} dock_axis_t;

/* What a flush contact against one edge pins down, and where it may happen. */
typedef struct {
    dock_axis_t axis;          /* the table axis across the edge */
    float coordinate;          /* of the reference point, rear face flush */
    float heading;             /* of the robot in contact, its back to the edge */
    float span_min, span_max;  /* free span along the edge */
} dock_contact_t;

typedef enum {
    DOCK_INFERRED = 0,
    DOCK_UNCONFIRMED,
    DOCK_NO_CONTACT,
    DOCK_CONFIRMED,
} dock_verdict_t;

/* How the approach ended. */
typedef enum {
    DOCK_END_BUDGET = 0,       /* the whole budget travelled */
    DOCK_END_STALL,            /* stalled, no switch pressed: the sensorless rule */
    DOCK_END_SWITCHES,         /* both switches pressed */
    DOCK_END_ONE_SWITCH,       /* the pivot on one switch never pressed the other */
} dock_end_t;

/* The profile of robot.yaml (robot.docking, ADR-057), compiled into
 * robot_params.h; provisional until measured on the robot. */
dock_config_t dock_default_config(void);

/* The coordinate across the edge, and the one along it. */
float dock_across(const dock_contact_t *c, pose2d_t pose);
float dock_along(const dock_contact_t *c, pose2d_t pose);

/* Travel, backwards, the pose still owes before the rear face touches; zero
 * at or beyond it: a robot that believes it arrived must push, not leave. */
float dock_remaining_approach(const dock_contact_t *c, pose2d_t pose);

/* The travel to command towards the edge, positive: the board backs it. */
float dock_budget(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose);

/* The motion profile of the approach: slower, and a short stall window that
 * recognizes a contact, never the coarse one meant for an obstacle. */
motion_config_t dock_approach_config(const motion_config_t *base, const dock_config_t *d);

/* The pivot on one pressed switch: slow enough that the other one meets the
 * edge no faster than the approach would. */
motion_config_t dock_pivot_config(const motion_config_t *approach, const dock_config_t *d);

/* Where the reference point stands across the edge for a verdict: the
 * switches trigger trigger_reach before the face is flush. */
float dock_contact_coordinate(const dock_config_t *d, const dock_contact_t *c, dock_verdict_t verdict);

/* The verdict on how the approach ended, at pose. */
dock_verdict_t dock_judge(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, dock_end_t end);

/* The pose a believed contact makes: across and heading pinned, along kept. */
pose2d_t dock_corrected(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, dock_verdict_t verdict);

/* Bounds a confirmed contact leaves: across the edge, and on the heading. */
float dock_confirmed_across_bound(const dock_config_t *d);
float dock_confirmed_heading_bound(const dock_config_t *d);

#endif
