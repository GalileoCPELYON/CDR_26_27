#include "core/lift.h"

#include <math.h>
#include <stddef.h>

#include "core/board_config.h"
#include "robot_params.h"

#define DT 0.001f
/* Below this rate the profile still steps: one step at the end of a move
 * takes at most a few milliseconds. */
#define MIN_RATE 200.0f

lift_config_t lift_default_config(void)
{
    const float k = LIFT_STEPS_PER_M;
    const lift_config_t c = {
        .max_steps = (int32_t)(ROBOT_LIFT_MAX * k),
        .speed = ROBOT_LIFT_SPEED * k,
        .acceleration = LIFT_ACCELERATION * k,
        .homing_speed = LIFT_HOMING_SPEED * k,
        .backoff_steps = (int32_t)(LIFT_BACKOFF * k),
        .backoff_max_steps = (int32_t)(LIFT_BACKOFF_MAX * k),
        .homing_travel = (int32_t)((ROBOT_LIFT_MAX + LIFT_HOMING_MARGIN) * k),
        .lost_steps = (int32_t)(LIFT_LOST_STEPS * k),
    };
    return c;
}

void lift_init(lift_t *l, const lift_config_t *cfg)
{
    l->cfg = *cfg;
    l->state = LIFT_UNHOMED;
    l->driver_ok = false;
    l->has_target = false;
    l->target = 0;
    l->from = 0;
    l->rate = 0.0f;
}

static int32_t clamp_target(const lift_t *l, int32_t steps)
{
    return steps < 0 ? 0 : (steps > l->cfg.max_steps ? l->cfg.max_steps : steps);
}

static void start_homing(lift_t *l, int32_t position, bool pressed)
{
    l->from = position;
    l->rate = 0.0f;
    l->state = pressed ? LIFT_BACKING_OFF : LIFT_HOMING;
}

bool lift_set_target(lift_t *l, int32_t steps, int32_t position, bool pressed)
{
    if (!l->driver_ok) {
        return false;
    }
    l->target = clamp_target(l, steps);
    l->has_target = true;
    if (l->state == LIFT_UNHOMED || l->state == LIFT_FAULT) {
        start_homing(l, position, pressed);
    }
    return true;
}

void lift_forget(lift_t *l)
{
    if (l->state == LIFT_READY || l->state == LIFT_FAULT) {
        l->state = LIFT_UNHOMED;
        l->has_target = false;
        l->rate = 0.0f;
    }
}

void lift_hold(lift_t *l, int32_t position)
{
    l->rate = 0.0f;
    if (l->state == LIFT_READY) {
        l->target = position;
    } else if (l->state == LIFT_BACKING_OFF || l->state == LIFT_HOMING) {
        l->state = LIFT_UNHOMED;
        l->has_target = false;
    }
}

/* The rate toward target under the trapezoidal profile: the speed at which
 * braking at the acceleration stops on it, the cruise speed at most, the
 * rate changed by one acceleration step a millisecond. */
static float profile(lift_t *l, int32_t position, int32_t target)
{
    const float d = (float)(target - position);
    const float a = l->cfg.acceleration;
    float want = 0.0f;
    if (d != 0.0f) {
        float v = sqrtf(2.0f * a * fabsf(d));
        v = v > l->cfg.speed ? l->cfg.speed : v;
        v = v < MIN_RATE ? MIN_RATE : v;
        want = d > 0.0f ? v : -v;
    }
    /* Never reverse while moving: brake to zero first. */
    if ((l->rate > 0.0f && want < 0.0f) || (l->rate < 0.0f && want > 0.0f)) {
        want = 0.0f;
    }
    const float dv = a * DT;
    if (want > l->rate + dv) {
        want = l->rate + dv;
        if (l->rate == 0.0f && want < MIN_RATE) {
            want = MIN_RATE; /* the first step starts at once */
        }
    } else if (want < l->rate - dv) {
        want = l->rate - dv;
        if (l->rate == 0.0f && want > -MIN_RATE) {
            want = -MIN_RATE;
        }
    }
    if (d == 0.0f) {
        want = 0.0f;
    }
    l->rate = want;
    return want;
}

lift_command_t lift_step(lift_t *l, int32_t position, bool pressed)
{
    lift_command_t c = {.rate = 0, .limit = position, .set_zero = false};
    if (!l->driver_ok && l->state != LIFT_UNHOMED && l->state != LIFT_FAULT) {
        /* The driver lost its configuration: the count is no longer sure. */
        l->state = LIFT_UNHOMED;
        l->has_target = false;
        l->rate = 0.0f;
        return c;
    }
    switch (l->state) {
    case LIFT_UNHOMED:
    case LIFT_FAULT:
        l->rate = 0.0f;
        return c;
    case LIFT_BACKING_OFF:
        if (!pressed && position - l->from >= l->cfg.backoff_steps) {
            l->state = LIFT_HOMING;
            l->from = position;
            l->rate = 0.0f;
            return c;
        }
        if (position - l->from >= l->cfg.backoff_max_steps) {
            l->state = LIFT_FAULT; /* the switch never released: cut or stuck */
            l->rate = 0.0f;
            return c;
        }
        c.rate = (int32_t)l->cfg.homing_speed;
        c.limit = l->from + l->cfg.backoff_max_steps;
        return c;
    case LIFT_HOMING:
        if (pressed) {
            l->state = LIFT_READY;
            l->rate = 0.0f;
            c.set_zero = true;
            c.limit = 0;
            return c;
        }
        if (l->from - position >= l->cfg.homing_travel) {
            l->state = LIFT_FAULT; /* travelled the whole stroke and more: no switch */
            l->rate = 0.0f;
            return c;
        }
        c.rate = -(int32_t)l->cfg.homing_speed;
        c.limit = l->from - l->cfg.homing_travel;
        return c;
    case LIFT_READY:
        break;
    }
    if (pressed && position > l->cfg.lost_steps) {
        /* The switch says bottom, the count says otherwise. */
        l->state = LIFT_UNHOMED;
        l->has_target = false;
        l->rate = 0.0f;
        return c;
    }
    const int32_t target = l->has_target ? l->target : position;
    c.rate = (int32_t)profile(l, position, target);
    c.limit = target;
    return c;
}

bool lift_homed(const lift_t *l)
{
    return l->state == LIFT_READY;
}

bool lift_moving(const lift_t *l)
{
    return l->rate != 0.0f || l->state == LIFT_BACKING_OFF || l->state == LIFT_HOMING;
}

bool lift_homing(const lift_t *l)
{
    return l->state == LIFT_BACKING_OFF || l->state == LIFT_HOMING;
}
