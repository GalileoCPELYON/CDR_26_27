#include "core/drive.h"

#include <math.h>

#define TWO_PI_F 6.28318530717959f

drive_config_t drive_default_config(float wheel_radius_m, float wheel_separation_m)
{
    /* Provisional gains: the feedforward carries the command, the PI only
     * trims a few percent. To be tuned on the robot. */
    drive_config_t c = {
        .wheel_radius_m = wheel_radius_m,
        .wheel_separation_m = wheel_separation_m,
        .kp_v = 0.3f,
        .ki_v = 2.0f,
        .kp_w = 0.3f,
        .ki_w = 2.0f,
        .i_limit_v = 0.1f,
        .i_limit_w = 0.5f,
        .max_rpm = 300,
    };
    return c;
}

void drive_init(drive_t *d, const drive_config_t *cfg)
{
    d->cfg = *cfg;
    drive_reset(d);
}

void drive_reset(drive_t *d)
{
    d->i_v = 0.0f;
    d->i_w = 0.0f;
    d->last_v = 0.0f;
    d->last_w = 0.0f;
    d->answered = false;
}

void drive_kinematics(const drive_config_t *cfg, float v, float w, float *left_rpm, float *right_rpm)
{
    const float k = 60.0f / (TWO_PI_F * cfg->wheel_radius_m);
    const float half = 0.5f * cfg->wheel_separation_m;
    *left_rpm = (v - w * half) * k;
    *right_rpm = (v + w * half) * k;
}

static float clampf(float v, float lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}

drive_output_t drive_step(drive_t *d, float v_cmd, float w_cmd, float v_meas, float w_meas, float dt_s)
{
    const drive_config_t *c = &d->cfg;
    drive_output_t out = {0};
    if (v_cmd == 0.0f && w_cmd == 0.0f) {
        /* A zero command is a stop, never a correction. */
        drive_reset(d);
        return out;
    }
    /* The measure covers the period just ended, run on the command of the
     * period before: compared with the new one, a ramp would read as a gain
     * error, wind the integrators up and carry the robot past the profile's
     * speed, and past its caps, when the ramp ends. */
    /* The first measure after a reset answers no command: taken on a robot
     * stopped on the move, it would throw it the other way. */
    const float e_v = d->answered ? d->last_v - v_meas : 0.0f;
    const float e_w = d->answered ? d->last_w - w_meas : 0.0f;
    d->answered = true;
    d->last_v = v_cmd;
    d->last_w = w_cmd;
    out.v_ref = v_cmd + c->kp_v * e_v + d->i_v;
    out.w_ref = w_cmd + c->kp_w * e_w + d->i_w;

    float l, r;
    drive_kinematics(c, out.v_ref, out.w_ref, &l, &r);
    const float peak = fmaxf(fabsf(l), fabsf(r));
    if (peak > (float)c->max_rpm) {
        /* Scale both wheels: the curvature is kept, the speed is not. */
        const float k = (float)c->max_rpm / peak;
        l *= k;
        r *= k;
        out.v_ref *= k;
        out.w_ref *= k;
        out.saturated = 1;
    } else {
        d->i_v = clampf(d->i_v + c->ki_v * e_v * dt_s, c->i_limit_v);
        d->i_w = clampf(d->i_w + c->ki_w * e_w * dt_s, c->i_limit_w);
    }
    out.left_rpm = (int32_t)lroundf(l);
    out.right_rpm = (int32_t)lroundf(r);
    return out;
}
