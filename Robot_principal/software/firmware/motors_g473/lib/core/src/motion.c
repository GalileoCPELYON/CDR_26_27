#include "core/motion.h"

#include <math.h>

#include "core/odometry.h"
#include "robot_params.h"

motion_config_t motion_default_config(void)
{
    motion_config_t c = {
        .v_max = ROBOT_MOTION_V_MAX,
        .w_max = ROBOT_MOTION_W_MAX,
        .v_min = ROBOT_MOTION_V_MIN,
        .w_min = ROBOT_MOTION_W_MIN,
        .k_lin = ROBOT_MOTION_K_LIN,
        .k_ang = ROBOT_MOTION_K_ANG,
        .linear_accel_max = ROBOT_MOTION_LINEAR_ACCEL_MAX,
        .angular_accel_max = ROBOT_MOTION_ANGULAR_ACCEL_MAX,
        .translation_heading_w_max = ROBOT_MOTION_TRANSLATION_HEADING_W_MAX,
        .dist_tolerance = ROBOT_MOTION_DIST_TOLERANCE,
        .angle_tolerance = ROBOT_MOTION_ANGLE_TOLERANCE,
        .stall_window_ms = (uint32_t)(ROBOT_MOTION_STALL_WINDOW * 1000.0f + 0.5f),
        .min_linear_progress = ROBOT_MOTION_MIN_LINEAR_PROGRESS,
        .min_angular_progress = ROBOT_MOTION_MIN_ANGULAR_PROGRESS,
    };
    return c;
}

pose2d_t pose2d_compose(pose2d_t a, pose2d_t b)
{
    const float c = cosf(a.theta);
    const float s = sinf(a.theta);
    pose2d_t r = {
        .x = a.x + c * b.x - s * b.y,
        .y = a.y + s * b.x + c * b.y,
        .theta = odometry_wrap_angle(a.theta + b.theta),
    };
    return r;
}

pose2d_t pose2d_inverse(pose2d_t p)
{
    const float c = cosf(p.theta);
    const float s = sinf(p.theta);
    pose2d_t r = {
        .x = -(c * p.x + s * p.y),
        .y = s * p.x - c * p.y,
        .theta = odometry_wrap_angle(-p.theta),
    };
    return r;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

motion_config_t motion_config_capped(const motion_config_t *profile, float v_max, float w_max,
                                     float linear_accel_max, float angular_accel_max)
{
    motion_config_t c = *profile;
    c.v_max = fminf(c.v_max, v_max);
    c.w_max = fminf(c.w_max, w_max);
    c.linear_accel_max = fminf(c.linear_accel_max, linear_accel_max);
    c.angular_accel_max = fminf(c.angular_accel_max, angular_accel_max);
    /* The creep speeds are limits too. */
    c.v_min = fminf(c.v_min, c.v_max);
    c.w_min = fminf(c.w_min, c.w_max);
    c.translation_heading_w_max = fminf(c.translation_heading_w_max, c.w_max);
    return c;
}

void motion_init(motion_t *m, const motion_config_t *cfg)
{
    m->cfg = *cfg;
    motion_cancel(m);
}

void motion_cancel(motion_t *m)
{
    m->kind = MOTION_KIND_NONE;
    m->phase = MOTION_ROTATE_INIT;
    m->last_linear = 0.0f;
    m->last_angular = 0.0f;
}

bool motion_active(const motion_t *m)
{
    return m->kind != MOTION_KIND_NONE;
}

static void reset_command(motion_t *m, uint32_t now_ms)
{
    m->last_linear = 0.0f;
    m->last_angular = 0.0f;
    m->last_command_ms = now_ms;
    m->pivot_y = 0.0f;
}

static void reset_progress(motion_t *m, uint32_t now_ms, float remaining)
{
    m->progress_anchor_ms = now_ms;
    m->progress_anchor_remaining = remaining;
}

/* Every phase starts idle: within its tolerance it has nothing to do. */
static void begin_phase(motion_t *m, motion_phase_t phase, uint32_t now_ms, float remaining)
{
    m->phase = phase;
    m->engaged = false;
    m->locked = false;
    reset_progress(m, now_ms, remaining);
}

static void begin_rotation(motion_t *m, motion_phase_t phase, pose2d_t pose, float target, uint32_t now_ms)
{
    m->rotation_target = target;
    const float error = odometry_wrap_angle(target - pose.theta);
    m->rotation_sign = error > 0.0f ? 1.0f : (error < 0.0f ? -1.0f : 0.0f);
    begin_phase(m, phase, now_ms, fabsf(error));
}

/* Whether the phase is over (ADR-052). judged is what the tolerance judges,
 * remaining what is left to drive. A phase that starts within its tolerance
 * has nothing to do. Once it moved, it aims at the target itself and arrives
 * when stopping now leaves less than one more period would (half of what the
 * last speed covers in one), or when it went past the target. */
static bool arrived(motion_t *m, float judged, float remaining, float tolerance, float speed, float elapsed_s,
                    bool passed)
{
    if (judged > tolerance) {
        m->engaged = true;
        return false;
    }
    return !m->engaged || passed || remaining <= 0.5f * fabsf(speed) * elapsed_s;
}

static bool stalled(motion_t *m, uint32_t now_ms, float remaining, float required)
{
    if (m->progress_anchor_remaining - remaining >= required) {
        reset_progress(m, now_ms, remaining);
        return false;
    }
    return now_ms - m->progress_anchor_ms >= m->cfg.stall_window_ms;
}

/* The fastest speed that still stops on the target, one period at a time:
 * held for a period, then lowered by a dt. v, v - a dt, ... 0 cover
 * v^2 / 2a + v dt / 2. The continuous sqrt(2 a d) forgets the second term: a
 * robot braking at the limit reached its target still rolling. */
static float braking_speed(float accel_max, float remaining, float elapsed_s)
{
    const float half_step = 0.5f * accel_max * elapsed_s;
    return sqrtf(half_step * half_step + 2.0f * accel_max * remaining) - half_step;
}

void motion_start_rotate(motion_t *m, pose2d_t pose, float relative_angle, uint32_t now_ms)
{
    reset_command(m, now_ms);
    m->kind = MOTION_KIND_ROTATE;
    begin_rotation(m, MOTION_ROTATE_FINAL, pose, odometry_wrap_angle(pose.theta + relative_angle), now_ms);
}

void motion_start_pivot(motion_t *m, pose2d_t pose, float relative_angle, float pivot_y, uint32_t now_ms)
{
    motion_start_rotate(m, pose, relative_angle, now_ms);
    m->pivot_y = pivot_y;
}

void motion_start_translate(motion_t *m, pose2d_t pose, float distance, uint32_t now_ms)
{
    reset_command(m, now_ms);
    m->kind = MOTION_KIND_TRANSLATE;
    m->translation_start = pose;
    m->translation_distance = distance;
    begin_phase(m, MOTION_TRANSLATE, now_ms, fabsf(distance));
}

static void begin_final_rotation(motion_t *m, pose2d_t pose, uint32_t now_ms)
{
    begin_rotation(m, MOTION_ROTATE_FINAL, pose, odometry_wrap_angle(m->target.theta), now_ms);
}

void motion_start_goto(motion_t *m, pose2d_t pose, pose2d_t target, uint32_t now_ms)
{
    reset_command(m, now_ms);
    m->kind = MOTION_KIND_GOTO;
    m->target = target;
    const float distance = hypotf(target.x - pose.x, target.y - pose.y);
    if (distance <= m->cfg.dist_tolerance) {
        begin_final_rotation(m, pose, now_ms);
        return;
    }
    begin_rotation(m, MOTION_ROTATE_INIT, pose, atan2f(target.y - pose.y, target.x - pose.x), now_ms);
}

static motion_step_t terminal(motion_t *m, motion_state_t state, float distance_remaining,
                              float angle_remaining)
{
    /* A stop always commands zero; the residuals only say where it happened. */
    motion_step_t s = {
        .state = state,
        .phase = m->phase,
        .distance_remaining = distance_remaining,
        .angle_remaining = angle_remaining,
    };
    return s;
}

static motion_step_t step_translation(motion_t *m, pose2d_t pose, uint32_t now_ms);

static motion_step_t step_rotation(motion_t *m, pose2d_t pose, uint32_t now_ms)
{
    const motion_config_t *c = &m->cfg;
    const float error = odometry_wrap_angle(m->rotation_target - pose.theta);
    const float remaining = fabsf(error);
    const float elapsed = (float)(now_ms - m->last_command_ms) * 1e-3f;
    const bool stall = stalled(m, now_ms, remaining, c->min_angular_progress);
    /* A rotation that can no longer refine within its tolerance has arrived. */
    if (arrived(m, remaining, remaining, c->angle_tolerance, m->last_angular, elapsed,
                error * m->rotation_sign < 0.0f) ||
        (stall && remaining <= c->angle_tolerance)) {
        if (m->kind == MOTION_KIND_GOTO && m->phase == MOTION_ROTATE_INIT) {
            begin_phase(m, MOTION_TRANSLATE, now_ms, hypotf(m->target.x - pose.x, m->target.y - pose.y));
            return step_translation(m, pose, now_ms);
        }
        return terminal(m, MOTION_SUCCEEDED, 0.0f, 0.0f);
    }
    if (stall) {
        return terminal(m, MOTION_BLOCKED, 0.0f, error);
    }
    const float braking = braking_speed(c->angular_accel_max, remaining, elapsed);
    /* The minimum speed also bounds the braking: under it the SERVO42D (1 rpm
     * steps) no longer turn and the stall window would read the last few
     * thousandths of a radian as a blocked robot. */
    const float magnitude = fmaxf(fminf(clampf(c->k_ang * remaining, c->w_min, c->w_max), braking), c->w_min);
    motion_step_t s = {
        .state = MOTION_RUNNING,
        .phase = m->phase,
        .angular = copysignf(magnitude, error),
        .angle_remaining = error,
    };
    return s;
}

/* The last stretch of a goto runs straight along the current heading:
 * aiming at a point a few millimetres away would swing the heading. */
static void lock_on_target(motion_t *m, pose2d_t pose)
{
    m->locked = true;
    m->translation_start = pose;
    /* Already past the target's foot on that line: nothing left to drive. */
    m->translation_distance =
        fmaxf(0.0f, (m->target.x - pose.x) * cosf(pose.theta) + (m->target.y - pose.y) * sinf(pose.theta));
}

static motion_step_t step_translation(motion_t *m, pose2d_t pose, uint32_t now_ms)
{
    const motion_config_t *c = &m->cfg;
    float judged = 0.0f; /* what the tolerance judges: the distance to the target */
    if (m->kind == MOTION_KIND_GOTO) {
        judged = hypotf(m->target.x - pose.x, m->target.y - pose.y);
        if (judged > c->dist_tolerance) {
            m->locked = false; /* pushed off the line: aim again */
        } else if (m->engaged && !m->locked) {
            lock_on_target(m, pose);
        }
    }
    float remaining;
    float desired_heading;
    float direction = 1.0f;
    if (m->kind == MOTION_KIND_GOTO && !m->locked) {
        remaining = judged;
        desired_heading = atan2f(m->target.y - pose.y, m->target.x - pose.x);
    } else {
        const pose2d_t *s0 = &m->translation_start;
        const float projected =
            (pose.x - s0->x) * cosf(s0->theta) + (pose.y - s0->y) * sinf(s0->theta);
        direction = m->translation_distance >= 0.0f ? 1.0f : -1.0f;
        remaining = fmaxf(0.0f, fabsf(m->translation_distance) - direction * projected);
        desired_heading = s0->theta;
        if (m->kind != MOTION_KIND_GOTO) {
            judged = remaining;
        }
    }
    /* A goto reports the distance to its target, a translation what is left. */
    const float reported = m->kind == MOTION_KIND_GOTO ? judged : direction * remaining;

    const float elapsed = (float)(now_ms - m->last_command_ms) * 1e-3f;
    const bool stall = stalled(m, now_ms, remaining, c->min_linear_progress);
    if (arrived(m, judged, remaining, c->dist_tolerance, m->last_linear, elapsed, false) ||
        (stall && judged <= c->dist_tolerance)) {
        if (m->kind == MOTION_KIND_GOTO) {
            begin_final_rotation(m, pose, now_ms);
            return step_rotation(m, pose, now_ms);
        }
        return terminal(m, MOTION_SUCCEEDED, 0.0f, 0.0f);
    }
    const float heading_error = odometry_wrap_angle(desired_heading - pose.theta);
    if (stall) {
        return terminal(m, MOTION_BLOCKED, reported, heading_error);
    }
    const float braking = braking_speed(c->linear_accel_max, remaining, elapsed);
    const float magnitude = fmaxf(fminf(clampf(c->k_lin * remaining, c->v_min, c->v_max), braking), c->v_min);
    motion_step_t s = {
        .state = MOTION_RUNNING,
        .phase = m->phase,
        .linear = direction * magnitude,
        .angular = clampf(c->k_ang * heading_error, -c->translation_heading_w_max, c->translation_heading_w_max),
        .distance_remaining = reported,
        .angle_remaining = heading_error,
    };
    return s;
}

motion_step_t motion_step(motion_t *m, pose2d_t pose, uint32_t now_ms)
{
    if (m->kind == MOTION_KIND_NONE) {
        motion_step_t idle = {.state = MOTION_IDLE, .phase = m->phase};
        return idle;
    }
    motion_step_t s = m->phase == MOTION_TRANSLATE ? step_translation(m, pose, now_ms)
                                                   : step_rotation(m, pose, now_ms);
    if (s.state != MOTION_RUNNING) {
        motion_cancel(m);
        return s;
    }
    const float elapsed = (float)(now_ms - m->last_command_ms) * 1e-3f;
    const float dv = m->cfg.linear_accel_max * elapsed;
    const float dw = m->cfg.angular_accel_max * elapsed;
    s.angular = clampf(s.angular, m->last_angular - dw, m->last_angular + dw);
    if (m->pivot_y != 0.0f && m->phase != MOTION_TRANSLATE) {
        /* The pivot point's velocity across is v - w y: held at zero. */
        s.linear = s.angular * m->pivot_y;
    } else {
        s.linear = clampf(s.linear, m->last_linear - dv, m->last_linear + dv);
    }
    m->last_linear = s.linear;
    m->last_angular = s.angular;
    m->last_command_ms = now_ms;
    return s;
}
