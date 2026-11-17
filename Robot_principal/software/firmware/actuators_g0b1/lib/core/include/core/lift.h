/*
 * The lift: a stepper counted from its bottom end switch (ADR-069).
 *
 * Pure logic in steps. Every millisecond lift_step() reads where the step
 * generator stands and whether the switch is pressed, and returns the signed
 * step rate to run and the position the generator must stop at: the
 * generator never steps past it, so the lift never overshoots its target.
 *
 * The lift knows where it is only once homed: the first target runs it down
 * at the homing speed until the switch presses, which is zero (backing off
 * first if the switch is already pressed). The switch is wired normally
 * closed: a cut wire reads pressed, which the backing off then finds stuck.
 * Pressed well above zero, the lift lost steps: it stops, homes again at the
 * next target. Asked to, it forgets its zero and homes again at the next
 * target too. Targets beyond the stroke drive to its end.
 */
#ifndef CORE_LIFT_H
#define CORE_LIFT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t max_steps;        /* stroke */
    float speed;              /* steps/s */
    float acceleration;       /* steps/s^2 */
    float homing_speed;       /* steps/s */
    int32_t backoff_steps;
    int32_t backoff_max_steps;
    int32_t homing_travel;    /* steps travelled down before giving up */
    int32_t lost_steps;       /* switch pressed above this: steps were lost */
} lift_config_t;

typedef enum {
    LIFT_UNHOMED = 0,
    LIFT_BACKING_OFF,         /* up, off a switch pressed when homing began */
    LIFT_HOMING,              /* down, onto the switch */
    LIFT_READY,
    LIFT_FAULT,               /* switch never pressed, or never released */
} lift_state_t;

typedef struct {
    int32_t rate;             /* steps/s, signed: positive up */
    int32_t limit;            /* the generator stops there */
    bool set_zero;            /* the generator's position becomes zero now */
} lift_command_t;

typedef struct {
    lift_config_t cfg;
    lift_state_t state;
    bool driver_ok;           /* the TMC2209 took its configuration */
    bool has_target;
    int32_t target;           /* steps, once homed */
    int32_t from;             /* where the current homing phase began */
    float rate;               /* steps/s, the profile's */
} lift_t;

lift_config_t lift_default_config(void);
void lift_init(lift_t *l, const lift_config_t *cfg);

/* A new set-point in steps from the switch, clamped to the stroke. Before
 * homing, or after a fault, it starts a homing. Refused (false) while the
 * driver is not configured. */
bool lift_set_target(lift_t *l, int32_t steps, int32_t position, bool pressed);

/* Forget the zero: the next target homes again. A homing under way goes on. */
void lift_forget(lift_t *l);

/* Stop where it is: the target becomes the position; a homing is abandoned. */
void lift_hold(lift_t *l, int32_t position);

/* One millisecond. */
lift_command_t lift_step(lift_t *l, int32_t position, bool pressed);

bool lift_homed(const lift_t *l);
bool lift_moving(const lift_t *l);
bool lift_homing(const lift_t *l);

#endif
