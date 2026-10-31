/*
 * Error envelope of the table pose (ADR-022, ADR-028): explicit bounds on
 * |x error|, |y error| and |theta error|, not a covariance. The Pi publishes
 * them as they are; arming a match requires them small, so they must never
 * claim more than the sensors give.
 *
 * The errors it bounds are systematic: a caster scale wrong by a fixed
 * factor f and a gyro bias b constant over a match. Their effect depends on where the robot went
 * more than on how far it drove: since the envelope was last set, with D the
 * displacement, M the displacement weighted by the time it happened and
 * theta0 the heading bound then, the position error grows by at most
 *
 *     (theta0 + f) |D| + b |M| + (higher-order and slip terms) * path,
 *
 * and an out-and-back run largely cancels. The board adds one error the
 * simulation does not have: the gyro scale left after the EKF learned it,
 * g per radian turned. Its heading error follows the rotations, not time,
 * so its position effect is bounded step by step (g * turned so far * step).
 * The bound g assumes the scale learnt: the EKF learns it within a few turns
 * to the caster separation accuracy; before that, the MPU6050 tolerance
 * (3 %) is not covered.
 * The path-length bound, where every error adds up, is always valid too; the
 * tighter of the two is kept.
 *
 * Displacements are taken in the continuous odometry frame: the table frame
 * differs by one rigid correction, which keeps every norm.
 */
#ifndef CORE_ENVELOPE_H
#define CORE_ENVELOPE_H

#include <stdbool.h>

/* "Anywhere": the envelope before any declaration. */
#define ENVELOPE_UNKNOWN_M 1000.0f

typedef struct {
    float distance_fraction;  /* bound on |scale - 1| of the casters' distance */
    float heading_rate;       /* bound on the gyro bias left, rad/s */
    float rotation_fraction;  /* bound on the gyro scale error left, rad per rad turned (< 1) */
    float slip_fraction;      /* non-systematic distance error per metre (caster slip) */
} envelope_config_t;

typedef struct {
    envelope_config_t cfg;
    float x, y, theta;        /* the bounds */
    float base_x, base_y, base_theta;
    float elapsed_s;
    float turned_rad;
    float path_m;
    float path_bound;
    float turn_bound;
    float displacement[2];
    float weighted[2];
} envelope_t;

/* Provisional, to be measured on the robot like the rest of the error model. */
envelope_config_t envelope_default_config(void);

/* Start from bounds set by a declaration: exactly what the Pi vouches for. */
void envelope_set(envelope_t *e, const envelope_config_t *cfg, float x, float y, float theta);

/* Start from nothing known. */
void envelope_unknown(envelope_t *e, const envelope_config_t *cfg);

/* After a sensorless inference moved the pose by shift: every position admitted
 * before stays admitted (ADR-022), so the bounds widen by the shift. */
void envelope_recenter(envelope_t *e, float shift_x, float shift_y, float shift_theta);

/* After a measured contact (ADR-065): the bounds across the edge (x when
 * across_x, y otherwise) and on the heading become what the switches measure;
 * the bound along the edge, which no contact measures, is kept. */
void envelope_measured(envelope_t *e, bool across_x, float across, float theta);

/* Account for one odometry displacement, its rotation and the time it took. */
void envelope_advance(envelope_t *e, float dx, float dy, float dtheta, float elapsed_s);

#endif
