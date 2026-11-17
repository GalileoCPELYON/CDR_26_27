#include "core/dock.h"

#include <math.h>

#include "core/odometry.h"
#include "robot_params.h"

dock_config_t dock_default_config(void)
{
    dock_config_t d = {
        .approach_speed = ROBOT_DOCKING_APPROACH_SPEED,
        .contact_window_ms = (uint32_t)(ROBOT_DOCKING_CONTACT_WINDOW * 1000.0f + 0.5f),
        .contact_progress = ROBOT_DOCKING_CONTACT_PROGRESS,
        .contact_margin = ROBOT_DOCKING_CONTACT_MARGIN,
        .max_approach = ROBOT_DOCKING_MAX_APPROACH,
        .max_contact_error = ROBOT_DOCKING_MAX_CONTACT_ERROR,
        .max_heading_error = ROBOT_DOCKING_MAX_HEADING_ERROR,
        .switch_y = ROBOT_DOCKING_SWITCH_Y,
        .trigger_reach = ROBOT_DOCKING_TRIGGER_REACH,
        .switch_tolerance = ROBOT_DOCKING_SWITCH_TOLERANCE,
    };
    return d;
}

float dock_across(const dock_contact_t *c, pose2d_t pose)
{
    return c->axis == DOCK_AXIS_X ? pose.x : pose.y;
}

float dock_along(const dock_contact_t *c, pose2d_t pose)
{
    return c->axis == DOCK_AXIS_X ? pose.y : pose.x;
}

/* The way the robot travels towards the edge along the axis across it: its
 * rear first, opposite its heading in contact. */
static float push_direction(const dock_contact_t *c)
{
    return c->axis == DOCK_AXIS_X ? -cosf(c->heading) : -sinf(c->heading);
}

float dock_remaining_approach(const dock_contact_t *c, pose2d_t pose)
{
    return fmaxf(0.0f, (c->coordinate - dock_across(c, pose)) * push_direction(c));
}

float dock_budget(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose)
{
    return dock_remaining_approach(c, pose) + d->contact_margin;
}

motion_config_t dock_approach_config(const motion_config_t *base, const dock_config_t *d)
{
    motion_config_t c = *base;
    c.v_max = fminf(c.v_max, d->approach_speed);
    c.v_min = fminf(c.v_min, c.v_max);
    c.stall_window_ms = d->contact_window_ms;
    c.min_linear_progress = d->contact_progress;
    return c;
}

motion_config_t dock_pivot_config(const motion_config_t *approach, const dock_config_t *d)
{
    /* The free switch, 2 switch_y from the pivot, moves at the approach speed. */
    motion_config_t c = *approach;
    c.w_max = fminf(c.w_max, d->approach_speed / (2.0f * d->switch_y));
    c.w_min = fminf(c.w_min, c.w_max);
    return c;
}

float dock_contact_coordinate(const dock_config_t *d, const dock_contact_t *c, dock_verdict_t verdict)
{
    /* Triggered switches leave the face trigger_reach off the edge. */
    return verdict == DOCK_CONFIRMED ? c->coordinate - d->trigger_reach * push_direction(c) : c->coordinate;
}

static bool plausible(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, float coordinate)
{
    const float along = dock_along(c, pose);
    return along >= c->span_min && along <= c->span_max &&
           fabsf(dock_across(c, pose) - coordinate) <= d->max_contact_error &&
           fabsf(odometry_wrap_angle(pose.theta - c->heading)) <= d->max_heading_error;
}

dock_verdict_t dock_judge(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, dock_end_t end)
{
    switch (end) {
    case DOCK_END_SWITCHES:
        /* Both switches press something flat: only where the edge may be is
         * it the edge, never an opponent's flank. */
        return plausible(d, c, pose, dock_contact_coordinate(d, c, DOCK_CONFIRMED)) ? DOCK_CONFIRMED
                                                                                    : DOCK_UNCONFIRMED;
    case DOCK_END_STALL:
        /* A stall establishes an obstruction, never its identity. */
        return plausible(d, c, pose, c->coordinate) ? DOCK_INFERRED : DOCK_UNCONFIRMED;
    case DOCK_END_ONE_SWITCH:
        return DOCK_UNCONFIRMED;
    case DOCK_END_BUDGET:
    default:
        return DOCK_NO_CONTACT;
    }
}

pose2d_t dock_corrected(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, dock_verdict_t verdict)
{
    pose2d_t p = pose;
    const float coordinate = dock_contact_coordinate(d, c, verdict);
    if (c->axis == DOCK_AXIS_X) {
        p.x = coordinate;
    } else {
        p.y = coordinate;
    }
    p.theta = odometry_wrap_angle(c->heading);
    return p;
}

float dock_confirmed_across_bound(const dock_config_t *d)
{
    return d->switch_tolerance;
}

float dock_confirmed_heading_bound(const dock_config_t *d)
{
    /* Each switch errs by the tolerance, 2 switch_y apart. */
    return d->switch_tolerance / d->switch_y;
}
