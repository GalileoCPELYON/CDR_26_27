#include "core/tof.h"

#include <string.h>

/* The sensor comes out of its shutdown within 1.2 ms (datasheet). */
#define BOOT_MS 2u
/* One row per slot: a row is read every TOF_SLOTS ms, under its 10 ms budget. */
#define TOF_SLOTS 3u

uint8_t tof_init(tof_t *t, const i2c_bus_t *bus, void (*enable)(void *ctx, unsigned row, bool on), void *ctx)
{
    memset(t, 0, sizeof *t);
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        enable(ctx, row, false);
    }
    bus->delay_ms(bus->ctx, BOOT_MS);
    uint8_t up = 0;
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        enable(ctx, row, true);
        bus->delay_ms(bus->ctx, BOOT_MS);
        vl53l4cd_t *s = &t->sensor[row];
        vl53l4cd_bind(s, bus);
        /* Moved away first: the next one boots at the default address too. */
        if (vl53l4cd_set_address(s, (uint8_t)(TOF_FIRST_ADDR + row)) != VL53L4CD_OK ||
            vl53l4cd_init(s, TOF_BUDGET_MS) != VL53L4CD_OK) {
            enable(ctx, row, false);
            continue;
        }
        t->ok[row] = true;
        up |= (uint8_t)(1u << row);
    }
    return up;
}

void tof_tick(tof_t *t, uint32_t now_ms)
{
    const unsigned row = now_ms % TOF_SLOTS;
    if (row >= TOF_ROWS || !t->ok[row]) {
        return;
    }
    vl53l4cd_result_t r;
    const int got = vl53l4cd_poll(&t->sensor[row], &r);
    if (got < 0) {
        t->valid[row] = false;
        return;
    }
    if (got == 0) {
        return;
    }
    t->valid[row] = r.range_status == VL53L4CD_RANGE_VALID;
    t->range_m[row] = (float)r.distance_mm * 1e-3f;
    t->stamp_ms[row] = now_ms;
}

bool tof_range(const tof_t *t, unsigned row, uint32_t now_ms, float *range_m)
{
    if (row >= TOF_ROWS || !t->ok[row] || !t->valid[row] || now_ms - t->stamp_ms[row] > TOF_FRESH_MS) {
        return false;
    }
    *range_m = t->range_m[row];
    return true;
}
