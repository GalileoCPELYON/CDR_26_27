/*
 * Forward approach of a quarry stack on the gripper's ToF sensors (ADR-066):
 * where to stop, and what a stop tells of the pose. Pure: readings and poses
 * in, verdicts out.
 *
 * The robot drives straight at a stack and stops when a sensor sees the face
 * stop_distance from the plate, where the cups seal, without pushing. The
 * referees lay the stacks precisely: a stack face the Pi names (landmark)
 * tells where the robot stands across it, one table axis, when the three
 * sensors agree on one flat face and the heading is square to it. The
 * heading itself is never corrected: the sensors stand one above the other.
 */
#ifndef CORE_APPROACH_H
#define CORE_APPROACH_H

#include <stdbool.h>
#include <stdint.h>

#include "core/dock.h"
#include "core/motion.h"
#include "core/tof.h"

typedef struct {
    float recess;              /* m: the sensors behind the plate face */
    float accuracy;            /* m: one reading's error on a stone */
    float stop_distance;       /* m: face-to-stack distance to stop at */
    float max_heading_error;   /* rad: square to the face, within this */
} approach_config_t;

/* The stack face ahead, as the Pi names it. */
typedef struct {
    dock_axis_t axis;          /* the table axis across the face */
    float heading;             /* the robot's, driving square at it */
    bool landmark;             /* the face is where coordinate says */
    float coordinate;          /* of the reference point, the plate face on the stack */
    float tolerance;           /* m: error of one correction */
} approach_target_t;

typedef enum {
    APPROACH_MEASURED = 0,     /* stopped by the sensors, the axis corrected */
    APPROACH_STOPPED,          /* stopped by the sensors, nothing corrected */
    APPROACH_STALLED,          /* nothing seen, a stall stopped it */
    APPROACH_TRAVELLED,        /* nothing seen, the whole distance driven */
} approach_verdict_t;

/* What a stop measured: the face distances of the rows that saw it. */
typedef struct {
    float face_m[TOF_ROWS];
    bool seen[TOF_ROWS];
} approach_reading_t;

/* The rows an approach has read once, and those its first reading found
 * already at the stop distance: they see a stone the gripper holds, such
 * as a lintel lifted by the top row (ADR-072), not the face ahead. */
typedef struct {
    uint8_t judged;
    uint8_t blind;
} approach_rows_t;

/* The profile of robot.yaml (robot.gripper.tof), compiled into robot_params.h. */
approach_config_t approach_default_config(void);

/* From a sensor's range to the plate face's distance to the target. */
float approach_face_distance(const approach_config_t *c, float range_m);

/* Judge each row on its first reading of the approach: blind if already
 * at the stop distance. */
void approach_note_rows(const approach_config_t *c, approach_rows_t *rows, const approach_reading_t *r);

/* The reading without its blind rows, unless every row is blind: then the
 * face is right there, as when an approach starts against it. */
approach_reading_t approach_sighted(const approach_rows_t *rows, const approach_reading_t *r);

/* Whether a row sees the face at or within the stop distance. */
bool approach_reached(const approach_config_t *c, const approach_reading_t *r);

/* The verdict of a stop by the sensors at pose. across_bound is the envelope
 * bound across the face; across is where the face says the robot stands, and
 * residual the estimate minus it (both set when the target is a landmark). */
approach_verdict_t approach_judge(const approach_config_t *c, const approach_target_t *t, pose2d_t pose,
                                  const approach_reading_t *r, float across_bound, float *across, float *residual);

#endif
