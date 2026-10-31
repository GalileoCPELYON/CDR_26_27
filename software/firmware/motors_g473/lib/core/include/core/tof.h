/*
 * The gripper's three ToF sensors, one per row of cups (ADR-066): brought up
 * one after the other out of their shutdown, each moved to its own address,
 * then read one per millisecond slot so the bus never waits on all three.
 */
#ifndef CORE_TOF_H
#define CORE_TOF_H

#include <stdbool.h>
#include <stdint.h>

#include "core/i2c_bus.h"
#include "core/vl53l4cd.h"

#define TOF_ROWS 3u
/* Addresses the sensors move to, low row first. */
#define TOF_FIRST_ADDR 0x30u
/* Timing budget of a measurement: the sensors range at about 100 Hz. */
#define TOF_BUDGET_MS 10u
/* A reading older than this is no longer what is in front. */
#define TOF_FRESH_MS 40u

typedef struct {
    vl53l4cd_t sensor[TOF_ROWS];
    bool ok[TOF_ROWS];         /* brought up */
    bool valid[TOF_ROWS];      /* the last reading saw a target */
    float range_m[TOF_ROWS];   /* from the sensor, valid only */
    uint32_t stamp_ms[TOF_ROWS];
} tof_t;

/* Shut every sensor down, then bring them up one at a time at their own
 * address. enable(ctx, row, on) drives a sensor's XSHUT. Blocking (a few
 * seconds at most). Returns the mask of the sensors up, bit row. */
uint8_t tof_init(tof_t *t, const i2c_bus_t *bus, void (*enable)(void *ctx, unsigned row, bool on), void *ctx);

/* Every millisecond: read the sensor of this slot if it has a result. */
void tof_tick(tof_t *t, uint32_t now_ms);

/* The latest valid reading of a row, if fresh. */
bool tof_range(const tof_t *t, unsigned row, uint32_t now_ms, float *range_m);

#endif
