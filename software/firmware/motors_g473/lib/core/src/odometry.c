#include "core/odometry.h"

#include <math.h>
#include <string.h>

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
        .divergence_limit_rad = 0.17f, /* about 10 degrees */
        .window_ms = 200u,
        .nis_gate = 9.0f,              /* 3 sigma */
        .slip_sigma_rel = 0.001f,
        .lateral_sigma_rel = 0.002f,
        .gyro_white_rad_s = 1.5e-3f,   /* MPU6050 at DLPF 98 Hz, about 0.09 deg/s */
        .gyro_arw = 1e-4f,             /* datasheet 0.005 deg/s/sqrt(Hz), with margin */
        .bias_rw = 2e-5f,
        .scale_rw = 1e-5f,
        .bias0_sigma = 3e-3f,          /* 0.17 deg/s after the start-up calibration */
        .scale0_sigma = 0.03f,         /* MPU6050 sensitivity tolerance */
        .distance_scale_sigma = 0.005f,
        .diff_scale_sigma = 0.003f,
        .separation_sigma = 0.005f,
    };
    return cfg;
}

static void clear_window(odometry_t *odo)
{
    odo->win_ms = 0;
    odo->win_gyro_rad = 0.0f;
    odo->win_enc_rad = 0.0f;
    odo->win_dist_m = 0.0f;
    odo->win_ds_m = 0.0f;
}

void odometry_init(odometry_t *odo, const odometry_config_t *cfg)
{
    memset(odo, 0, sizeof *odo);
    odo->cfg = *cfg;
    odo->P[ODO_B][ODO_B] = cfg->bias0_sigma * cfg->bias0_sigma;
    odo->P[ODO_S][ODO_S] = cfg->scale0_sigma * cfg->scale0_sigma;
    odo->P[ODO_K][ODO_K] = cfg->distance_scale_sigma * cfg->distance_scale_sigma;
    odo->P[ODO_D][ODO_D] = cfg->diff_scale_sigma * cfg->diff_scale_sigma;
    odo->P[ODO_W][ODO_W] = cfg->separation_sigma * cfg->separation_sigma;
    odometry_reset(odo, 0.0f, 0.0f, 0.0f);
}

void odometry_reset(odometry_t *odo, float x_m, float y_m, float theta_rad)
{
    odo->x[ODO_X] = x_m;
    odo->x[ODO_Y] = y_m;
    odo->x[ODO_TH] = odometry_wrap_angle(theta_rad);
    for (unsigned i = 0; i <= ODO_TH; i++) {
        for (unsigned j = 0; j < ODO_N; j++) {
            odo->P[i][j] = 0.0f;
            odo->P[j][i] = 0.0f;
        }
    }
    odo->theta_enc_rad = odo->x[ODO_TH];
    odo->still_ms = 0;
    odo->divergence = false;
    clear_window(odo);
}

void odometry_restart_bias(odometry_t *odo)
{
    odo->x[ODO_B] = 0.0f;
    for (unsigned j = 0; j < ODO_N; j++) {
        odo->P[ODO_B][j] = 0.0f;
        odo->P[j][ODO_B] = 0.0f;
    }
    odo->P[ODO_B][ODO_B] = odo->cfg.bias0_sigma * odo->cfg.bias0_sigma;
}

float odometry_rate(const odometry_t *odo, float gyro_z_rad_s)
{
    const float g = odo->cfg.gyro_sign * gyro_z_rad_s;
    return (g - odo->x[ODO_B]) / (1.0f + odo->x[ODO_S]);
}

/* Rounding makes F P F^T and P - K H P drift from symmetry. */
static void symmetrize(float P[ODO_N][ODO_N])
{
    for (unsigned i = 0; i < ODO_N; i++) {
        for (unsigned j = i + 1u; j < ODO_N; j++) {
            const float m = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = m;
            P[j][i] = m;
        }
    }
}

/* Scalar measurement z = H x + v, var(v) = r, with innovation y. Returns the
 * normalised innovation squared; the state is updated only if it is within
 * the gate (gate <= 0: always). */
static float scalar_update(odometry_t *odo, const float H[ODO_N], float y, float r, float gate)
{
    float PHt[ODO_N];
    float s = r;
    for (unsigned i = 0; i < ODO_N; i++) {
        PHt[i] = 0.0f;
        for (unsigned j = 0; j < ODO_N; j++) {
            PHt[i] += odo->P[i][j] * H[j];
        }
        s += H[i] * PHt[i];
    }
    const float nis = y * y / s;
    if (gate > 0.0f && nis > gate) {
        return nis;
    }
    for (unsigned i = 0; i < ODO_N; i++) {
        odo->x[i] += PHt[i] / s * y;
    }
    for (unsigned i = 0; i < ODO_N; i++) {
        for (unsigned j = 0; j < ODO_N; j++) {
            odo->P[i][j] -= PHt[i] * PHt[j] / s;
        }
    }
    symmetrize(odo->P);
    odo->x[ODO_TH] = odometry_wrap_angle(odo->x[ODO_TH]);
    return nis;
}

/* Propagate over one step. dtheta is the heading increment and G its
 * derivative with respect to the error states; heading_var its white noise. */
static void predict(odometry_t *odo, float ds_meas, float dtheta, const float G[ODO_N], float heading_var,
                    float dt_s)
{
    const odometry_config_t *c = &odo->cfg;
    float *x = odo->x;
    const float ds = ds_meas * (1.0f + x[ODO_K]);
    const float mid = x[ODO_TH] + 0.5f * dtheta;
    const float cm = cosf(mid);
    const float sm = sinf(mid);

    /* F = I + E, E non-zero only on the rows of x, y and theta: P' = F P F^T
     * is computed on those rows and columns only (the M4 runs this every
     * 2 ms; a dense 8 x 8 product would cost three times as much). */
    float E[3][ODO_N] = {{0}};
    E[ODO_X][ODO_TH] = -ds * sm;
    E[ODO_Y][ODO_TH] = ds * cm;
    E[ODO_X][ODO_K] = ds_meas * cm;
    E[ODO_Y][ODO_K] = ds_meas * sm;
    for (unsigned j = ODO_B; j < ODO_N; j++) {
        E[ODO_TH][j] += G[j];
        E[ODO_X][j] += -0.5f * ds * sm * G[j];
        E[ODO_Y][j] += 0.5f * ds * cm * G[j];
    }

    x[ODO_X] += ds * cm;
    x[ODO_Y] += ds * sm;
    x[ODO_TH] = odometry_wrap_angle(x[ODO_TH] + dtheta);

    /* A = F P: only rows 0..2 change. */
    float A[3][ODO_N];
    for (unsigned i = 0; i < 3; i++) {
        for (unsigned j = 0; j < ODO_N; j++) {
            float acc = odo->P[i][j];
            for (unsigned k = 0; k < ODO_N; k++) {
                acc += E[i][k] * odo->P[k][j];
            }
            A[i][j] = acc;
        }
    }
    for (unsigned i = 0; i < 3; i++) {
        for (unsigned j = 0; j < ODO_N; j++) {
            odo->P[i][j] = A[i][j];
        }
    }
    /* P' = A F^T: only columns 0..2 change. */
    for (unsigned i = 0; i < ODO_N; i++) {
        float col[3];
        for (unsigned j = 0; j < 3; j++) {
            float acc = odo->P[i][j];
            for (unsigned k = 0; k < ODO_N; k++) {
                acc += odo->P[i][k] * E[j][k];
            }
            col[j] = acc;
        }
        for (unsigned j = 0; j < 3; j++) {
            odo->P[i][j] = col[j];
        }
    }

    /* Process noise: along and across the path on x, y; white heading noise. */
    const float tick_var = c->meters_per_tick_left * c->meters_per_tick_right / 6.0f;
    const float slip = c->slip_sigma_rel * ds;
    const float var_along = slip * slip + (ds_meas != 0.0f ? tick_var : 0.0f);
    const float var_across = c->lateral_sigma_rel * c->lateral_sigma_rel * ds * ds;
    odo->P[ODO_X][ODO_X] += var_along * cm * cm + var_across * sm * sm;
    odo->P[ODO_Y][ODO_Y] += var_along * sm * sm + var_across * cm * cm;
    const float xy = (var_along - var_across) * cm * sm;
    odo->P[ODO_X][ODO_Y] += xy;
    odo->P[ODO_Y][ODO_X] += xy;
    odo->P[ODO_TH][ODO_TH] += heading_var;
    odo->P[ODO_B][ODO_B] += c->bias_rw * c->bias_rw * dt_s;
    odo->P[ODO_S][ODO_S] += c->scale_rw * c->scale_rw * dt_s;
    symmetrize(odo->P);
}

/* Gyro against encoders over the window. With g and e the gyro and encoder
 * heading increments, s the distance and T the duration:
 *     e = (g - b T) (1 + w) / (1 + s) + d s / W
 * The gap (g - e) / T is the measurement. */
static void compare_window(odometry_t *odo)
{
    const odometry_config_t *c = &odo->cfg;
    const float *x = odo->x;
    const float W = c->wheel_separation_m;
    const float T = (float)odo->win_ms * 1e-3f;
    const float turn = (odo->win_gyro_rad - x[ODO_B] * T) / (1.0f + x[ODO_S]); /* true heading change */
    const float travel = odo->win_ds_m / W;
    const float predicted_enc = turn * (1.0f + x[ODO_W]) + x[ODO_D] * travel;
    float H[ODO_N] = {0};
    H[ODO_B] = T * (1.0f + x[ODO_W]) / (1.0f + x[ODO_S]);
    H[ODO_S] = turn * (1.0f + x[ODO_W]) / (1.0f + x[ODO_S]);
    H[ODO_W] = -turn;
    H[ODO_D] = -travel;
    const float q = c->meters_per_tick_left / W;
    const float slip = c->slip_sigma_rel * odo->win_dist_m / W;
    const float var = q * q * (2.0f / 3.0f) + slip * slip + c->gyro_arw * c->gyro_arw * T;
    const float y = (odo->win_enc_rad - predicted_enc) * -1.0f; /* gap measured minus gap predicted */
    for (unsigned i = 0; i < ODO_N; i++) {
        H[i] /= T;
    }
    odo->last_nis = scalar_update(odo, H, y / T, var / (T * T), c->nis_gate);
    if (odo->last_nis > c->nis_gate) {
        odo->rejections++;
    } else {
        odo->updates++;
    }
    clear_window(odo);
}

void odometry_step(odometry_t *odo, int32_t d_left, int32_t d_right, float gyro_z_rad_s,
                   bool gyro_valid, float dt_s, uint32_t dt_ms)
{
    const odometry_config_t *c = &odo->cfg;
    const float rate = c->gyro_sign * gyro_z_rad_s;
    /* At low speed a caster moves less than one tick per step: only a
     * sustained absence of ticks means the robot stands still. */
    odo->still_ms = (d_left == 0 && d_right == 0) ? odo->still_ms + dt_ms : 0u;
    const bool still = odo->still_ms >= c->still_time_ms;

    const float dl = (float)d_left * c->meters_per_tick_left;
    const float dr = (float)d_right * c->meters_per_tick_right;
    const float ds = 0.5f * (dl + dr);
    const float dtheta_enc = (dr - dl) / c->wheel_separation_m;

    float G[ODO_N] = {0};
    if (gyro_valid) {
        /* At standstill the heading cannot change: the residual gyro rate is
         * bias, learned below. */
        float dtheta = 0.0f;
        float var = 0.0f;
        if (!still) {
            const float k = 1.0f / (1.0f + odo->x[ODO_S]);
            dtheta = (rate - odo->x[ODO_B]) * k * dt_s;
            G[ODO_B] = -k * dt_s;
            G[ODO_S] = -dtheta * k;
            var = c->gyro_arw * c->gyro_arw * dt_s;
        }
        predict(odo, ds, dtheta, G, var, dt_s);
    } else {
        const float travel = ds / c->wheel_separation_m;
        const float k = 1.0f / (1.0f + odo->x[ODO_W]);
        const float dtheta = (dtheta_enc - odo->x[ODO_D] * travel) * k;
        G[ODO_W] = -dtheta * k;
        G[ODO_D] = -travel * k;
        const float slip = c->slip_sigma_rel * (fabsf(dl) + fabsf(dr)) / c->wheel_separation_m;
        predict(odo, ds, dtheta, G, slip * slip, dt_s);
    }
    odo->theta_enc_rad = odometry_wrap_angle(odo->theta_enc_rad + dtheta_enc);
    odo->distance_m += ds;

    if (!gyro_valid) {
        clear_window(odo);
        return;
    }
    if (still) {
        clear_window(odo);
        float H[ODO_N] = {0};
        H[ODO_B] = 1.0f;
        const float y = rate - odo->x[ODO_B];
        (void)scalar_update(odo, H, y, c->gyro_white_rad_s * c->gyro_white_rad_s, 0.0f);
    } else {
        odo->win_ms += dt_ms;
        odo->win_gyro_rad += rate * dt_s;
        odo->win_enc_rad += dtheta_enc;
        odo->win_dist_m += fabsf(dl) + fabsf(dr);
        odo->win_ds_m += ds;
        if (odo->win_ms >= c->window_ms) {
            compare_window(odo);
        }
    }

    if (fabsf(odometry_wrap_angle(odo->x[ODO_TH] - odo->theta_enc_rad)) > c->divergence_limit_rad) {
        odo->divergence = true;
    }
}
