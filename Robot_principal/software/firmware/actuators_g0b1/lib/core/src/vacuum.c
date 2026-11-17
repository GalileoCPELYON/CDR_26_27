#include "core/vacuum.h"

#include <string.h>

#include "core/board_config.h"

void vacuum_init(vacuum_t *v, uint32_t now_ms)
{
    memset(v, 0, sizeof *v);
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        v->mode[i] = VACUUM_RELEASE;
        v->valve[i] = true;
        v->vent_until[i] = now_ms + VENT_MS;
    }
}

void vacuum_set(vacuum_t *v, unsigned circuit, vacuum_mode_t mode, uint32_t now_ms)
{
    if (circuit >= VACUUM_CIRCUITS) {
        return;
    }
    const bool changed = v->mode[circuit] != mode;
    v->mode[circuit] = mode;
    if (mode != VACUUM_SUCTION) {
        v->pump[circuit] = false;
    }
    if (mode == VACUUM_RELEASE) {
        /* A release repeated by the Pi does not vent again. */
        if (changed) {
            v->valve[circuit] = true;
            v->vent_until[circuit] = now_ms + VENT_MS;
        }
    } else {
        v->valve[circuit] = false;
    }
}

void vacuum_hold_all(vacuum_t *v, uint32_t now_ms)
{
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        if (v->mode[i] == VACUUM_SUCTION) {
            vacuum_set(v, i, VACUUM_HOLD, now_ms);
        }
    }
}

void vacuum_tick(vacuum_t *v, uint32_t now_ms)
{
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        if (v->valve[i] && v->mode[i] == VACUUM_RELEASE && (int32_t)(now_ms - v->vent_until[i]) >= 0) {
            v->valve[i] = false;
        }
    }
    if (v->started_once && now_ms - v->last_start_ms < PUMP_STAGGER_MS) {
        return;
    }
    for (unsigned i = 0; i < VACUUM_CIRCUITS; i++) {
        if (v->mode[i] == VACUUM_SUCTION && !v->pump[i]) {
            v->pump[i] = true;
            v->last_start_ms = now_ms;
            v->started_once = true;
            return;
        }
    }
}

const char *vacuum_mode_name(vacuum_mode_t mode)
{
    static const char *const names[] = {"release", "hold", "suction"};
    return (unsigned)mode < 3u ? names[mode] : "?";
}
