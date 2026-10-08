#include "core/odometry.h"

#include <math.h>

#define PI_F 3.14159265358979f

float odometry_wrap_angle(float a)
{
    while (a > PI_F) {
        a -= 2.0f * PI_F;
    }
    while (a <= -PI_F) {
        a += 2.0f * PI_F;
    }
    return a;
}

odometry_config_t odometry_config_from_geometry(float wheel_diameter_m, float wheel_separation_m,
                                                int32_t ticks_per_rev)
{
    const float mpt = PI_F * wheel_diameter_m / (float)ticks_per_rev;
    odometry_config_t cfg = {
        .meters_per_tick_left = mpt,
        .meters_per_tick_right = mpt,
        .wheel_separation_m = wheel_separation_m,
        .gyro_sign = 1.0f,
        .still_time_ms = 500u,
        .bias_alpha = 0.002f,
        .divergence_limit_rad = 0.17f, /* about 10 degrees */
    };
    return cfg;
}

void odometry_init(odometry_t *odo, const odometry_config_t *cfg)
{
    odo->cfg = *cfg;
    odo->gyro_bias_rad_s = 0.0f;
    odo->distance_m = 0.0f;
    odometry_reset(odo, 0.0f, 0.0f, 0.0f);
}

void odometry_reset(odometry_t *odo, float x_m, float y_m, float theta_rad)
{
    odo->x_m = x_m;
    odo->y_m = y_m;
    odo->theta_rad = odometry_wrap_angle(theta_rad);
    odo->theta_enc_rad = odo->theta_rad;
    odo->still_ms = 0;
    odo->divergence = false;
}

void odometry_step(odometry_t *odo, int32_t d_left, int32_t d_right, float gyro_z_rad_s,
                   float dt_s, uint32_t dt_ms)
{
    const odometry_config_t *c = &odo->cfg;
    const float rate = c->gyro_sign * gyro_z_rad_s;

    if (d_left == 0 && d_right == 0) {
        odo->still_ms += dt_ms;
        if (odo->still_ms >= c->still_time_ms) {
            odo->gyro_bias_rad_s += c->bias_alpha * (rate - odo->gyro_bias_rad_s);
        }
    } else {
        odo->still_ms = 0;
    }

    const float dl = (float)d_left * c->meters_per_tick_left;
    const float dr = (float)d_right * c->meters_per_tick_right;
    const float ds = 0.5f * (dl + dr);
    const float dtheta_enc = (dr - dl) / c->wheel_separation_m;

    /* At standstill the heading cannot change: the residual gyro rate is
     * bias, already being learned above. */
    float dtheta = 0.0f;
    if (odo->still_ms == 0) {
        dtheta = (rate - odo->gyro_bias_rad_s) * dt_s;
    }

    const float mid = odo->theta_rad + 0.5f * dtheta;
    odo->x_m += ds * cosf(mid);
    odo->y_m += ds * sinf(mid);
    odo->theta_rad = odometry_wrap_angle(odo->theta_rad + dtheta);
    odo->theta_enc_rad = odometry_wrap_angle(odo->theta_enc_rad + dtheta_enc);
    odo->distance_m += ds;

    if (fabsf(odometry_wrap_angle(odo->theta_rad - odo->theta_enc_rad)) > c->divergence_limit_rad) {
        odo->divergence = true;
    }
}
