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

float dock_remaining_approach(const dock_contact_t *c, pose2d_t pose)
{
    const float direction = c->axis == DOCK_AXIS_X ? cosf(c->heading) : sinf(c->heading);
    return fmaxf(0.0f, (c->coordinate - dock_across(c, pose)) * direction);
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

dock_verdict_t dock_judge(const dock_config_t *d, const dock_contact_t *c, pose2d_t pose, bool stalled)
{
    /* A whole budget travelled touched nothing. A stall establishes an
     * obstruction, never its identity: only where the edge may be does it
     * count as the edge. */
    if (!stalled) {
        return DOCK_NO_CONTACT;
    }
    const float along = dock_along(c, pose);
    const bool plausible = along >= c->span_min && along <= c->span_max &&
                           fabsf(dock_across(c, pose) - c->coordinate) <= d->max_contact_error &&
                           fabsf(odometry_wrap_angle(pose.theta - c->heading)) <= d->max_heading_error;
    return plausible ? DOCK_INFERRED : DOCK_UNCONFIRMED;
}

pose2d_t dock_corrected(const dock_contact_t *c, pose2d_t pose)
{
    pose2d_t p = pose;
    if (c->axis == DOCK_AXIS_X) {
        p.x = c->coordinate;
    } else {
        p.y = c->coordinate;
    }
    p.theta = odometry_wrap_angle(c->heading);
    return p;
}
