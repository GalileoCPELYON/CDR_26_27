/*
 * The six suction circuits, each a pump and a vent valve on a tee (ADR-068).
 *
 * suction: pump on, valve shut. hold: pump off, valve shut. release: pump
 * off, valve open VENT_MS, then shut again, the cup at atmospheric pressure.
 * Pumps start one at a time, PUMP_STAGGER_MS apart, never together on the
 * 12 V regulator; a pump waiting for its turn is already in suction.
 */
#ifndef CORE_VACUUM_H
#define CORE_VACUUM_H

#include <stdbool.h>
#include <stdint.h>

#define VACUUM_CIRCUITS 6u

typedef enum {
    VACUUM_RELEASE = 0,
    VACUUM_HOLD,
    VACUUM_SUCTION,
} vacuum_mode_t;

typedef struct {
    vacuum_mode_t mode[VACUUM_CIRCUITS];
    bool pump[VACUUM_CIRCUITS];       /* outputs */
    bool valve[VACUUM_CIRCUITS];
    uint32_t vent_until[VACUUM_CIRCUITS];
    uint32_t last_start_ms;
    bool started_once;
} vacuum_t;

/* Every circuit in release, its valve venting from now. */
void vacuum_init(vacuum_t *v, uint32_t now_ms);
void vacuum_set(vacuum_t *v, unsigned circuit, vacuum_mode_t mode, uint32_t now_ms);
/* Pumps off, circuits in suction now hold. */
void vacuum_hold_all(vacuum_t *v, uint32_t now_ms);
/* One millisecond: start the next waiting pump, end vent pulses. */
void vacuum_tick(vacuum_t *v, uint32_t now_ms);

const char *vacuum_mode_name(vacuum_mode_t mode);

#endif
