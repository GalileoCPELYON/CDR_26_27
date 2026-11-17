#include "core/envelope.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979f
/* Beyond this heading bound the small-angle expansion is not worth trusting;
 * the path-length bound, valid at any angle, takes over. */
#define SMALL_ANGLE 0.3f

envelope_config_t envelope_default_config(void)
{
    envelope_config_t c = {
        .distance_fraction = 0.01f,   /* casters calibrated to 1 % */
        .heading_rate = 0.0005f,      /* 0.03 deg/s left after the zero-velocity updates */
        .rotation_fraction = 0.005f,  /* learnt by the EKF to the caster separation accuracy (README) */
        .slip_fraction = 0.002f,
    };
    return c;
}

void envelope_set(envelope_t *e, const envelope_config_t *cfg, float x, float y, float theta)
{
    memset(e, 0, sizeof *e);
    e->cfg = *cfg;
    e->x = e->base_x = x;
    e->y = e->base_y = y;
    e->theta = e->base_theta = fminf(PI_F, theta);
}

void envelope_unknown(envelope_t *e, const envelope_config_t *cfg)
{
    envelope_set(e, cfg, ENVELOPE_UNKNOWN_M, ENVELOPE_UNKNOWN_M, PI_F);
}

void envelope_recenter(envelope_t *e, float shift_x, float shift_y, float shift_theta)
{
    const envelope_config_t cfg = e->cfg;
    envelope_set(e, &cfg, e->x + fabsf(shift_x), e->y + fabsf(shift_y), e->theta + fabsf(shift_theta));
}

void envelope_measured(envelope_t *e, bool across_x, float across, float theta)
{
    const envelope_config_t cfg = e->cfg;
    envelope_set(e, &cfg, across_x ? across : e->x, across_x ? e->y : across, theta);
}

void envelope_advance(envelope_t *e, float dx, float dy, float dtheta, float elapsed_s)
{
    const envelope_config_t *c = &e->cfg;
    e->elapsed_s += fmaxf(0.0f, elapsed_s);
    e->turned_rad += fabsf(dtheta);
    /* The gyro measures the rotations it errs on: a true turn is at most
     * (measured + bias drift) / (1 - g), hence the division. */
    const float lost = 1.0f / (1.0f - c->rotation_fraction);
    const float spin = (c->heading_rate * e->elapsed_s + c->rotation_fraction * e->turned_rad) * lost;
    e->theta = fminf(PI_F, e->base_theta + spin);
    const float f = c->distance_fraction;
    const float theta = e->theta;
    const float step = hypotf(dx, dy);
    e->path_m += step;
    e->path_bound += step * (f + fminf(2.0f, theta) * (1.0f + f));
    e->turn_bound += step * c->rotation_fraction * e->turned_rad * lost;
    e->displacement[0] += dx;
    e->displacement[1] += dy;
    e->weighted[0] += e->elapsed_s * dx;
    e->weighted[1] += e->elapsed_s * dy;
    float growth = e->path_bound;
    if (theta <= SMALL_ANGLE) {
        /* D and M are measured by the erring sensors themselves; the last
         * product bounds what that costs. */
        const float per_metre = c->slip_fraction + f * theta + theta * theta / 2.0f +
                                theta * theta * theta / 6.0f + (e->base_theta + f + spin) * (f + theta);
        const float systematic = (e->base_theta + f) * hypotf(e->displacement[0], e->displacement[1]) +
                                 c->heading_rate * lost * hypotf(e->weighted[0], e->weighted[1]) +
                                 e->turn_bound + per_metre * e->path_m;
        growth = fminf(growth, systematic);
    }
    e->x = e->base_x + growth;
    e->y = e->base_y + growth;
}
