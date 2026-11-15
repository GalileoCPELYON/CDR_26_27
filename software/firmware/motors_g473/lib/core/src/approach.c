#include "core/approach.h"

#include <math.h>

#include "core/odometry.h"
#include "robot_params.h"

approach_config_t approach_default_config(void)
{
    approach_config_t c = {
        .recess = ROBOT_TOF_RECESS,
        .accuracy = ROBOT_TOF_ACCURACY,
        .stop_distance = ROBOT_TOF_STOP_DISTANCE,
        .max_heading_error = ROBOT_DOCKING_MAX_HEADING_ERROR,
    };
    return c;
}

float approach_face_distance(const approach_config_t *c, float range_m)
{
    return range_m - c->recess;
}

void approach_note_rows(const approach_config_t *c, approach_rows_t *rows, const approach_reading_t *r)
{
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        const uint8_t bit = (uint8_t)(1u << row);
        if (!r->seen[row] || (rows->judged & bit) != 0u) {
            continue;
        }
        rows->judged |= bit;
        if (r->face_m[row] <= c->stop_distance) {
            rows->blind |= bit;
        }
    }
}

approach_reading_t approach_sighted(const approach_rows_t *rows, const approach_reading_t *r)
{
    approach_reading_t sighted = *r;
    if (rows->blind == (uint8_t)((1u << TOF_ROWS) - 1u)) {
        return sighted;
    }
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        if ((rows->blind & (1u << row)) != 0u) {
            sighted.seen[row] = false;
            sighted.face_m[row] = 0.0f;
        }
    }
    return sighted;
}

bool approach_reached(const approach_config_t *c, const approach_reading_t *r)
{
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        if (r->seen[row] && r->face_m[row] <= c->stop_distance) {
            return true;
        }
    }
    return false;
}

approach_verdict_t approach_judge(const approach_config_t *c, const approach_target_t *t, pose2d_t pose,
                                  const approach_reading_t *r, float across_bound, float *across, float *residual)
{
    *residual = 0.0f;
    if (!t->landmark) {
        return APPROACH_STOPPED;
    }
    /* One flat face: all three rows on it, within their reading errors. */
    float lowest = INFINITY, highest = -INFINITY, sum = 0.0f;
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        if (!r->seen[row]) {
            return APPROACH_STOPPED;
        }
        lowest = fminf(lowest, r->face_m[row]);
        highest = fmaxf(highest, r->face_m[row]);
        sum += r->face_m[row];
    }
    if (highest - lowest > 2.0f * c->accuracy) {
        return APPROACH_STOPPED;
    }
    if (fabsf(odometry_wrap_angle(pose.theta - t->heading)) > c->max_heading_error) {
        return APPROACH_STOPPED;
    }
    /* The face ahead, the reference point that much further back. */
    const float ahead = t->axis == DOCK_AXIS_X ? cosf(t->heading) : sinf(t->heading);
    const float direction = ahead >= 0.0f ? 1.0f : -1.0f;
    *across = t->coordinate - direction * sum / (float)TOF_ROWS;
    *residual = (t->axis == DOCK_AXIS_X ? pose.x : pose.y) - *across;
    /* A stack an opponent pushed lies outside what the robot may believe. */
    return fabsf(*residual) <= across_bound + t->tolerance ? APPROACH_MEASURED : APPROACH_STOPPED;
}
