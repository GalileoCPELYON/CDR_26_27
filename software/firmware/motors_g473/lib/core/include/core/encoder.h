/*
 * Quadrature encoder position from a hardware counter of any width (TIM2 is
 * 32-bit, TIM4 16-bit), plus a check of the Z index: between two index pulses
 * crossed in the same direction the count must move by exactly one
 * revolution. A difference means lost or extra edges (noise, a cable fault,
 * a counter read too rarely).
 */
#ifndef CORE_ENCODER_H
#define CORE_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t counter_bits; /* 16 or 32 */
    uint32_t last_raw;
    int64_t position;     /* accumulated ticks since reset */

    /* index check */
    int32_t ticks_per_rev;
    uint32_t index_tolerance;
    bool have_index;
    int64_t last_index_position;
    uint32_t index_count;
    uint32_t index_errors;
    int32_t last_index_error; /* signed count error of the last bad turn */
} encoder_t;

void encoder_init(encoder_t *enc, uint8_t counter_bits, uint32_t first_raw, int32_t ticks_per_rev,
                  uint32_t index_tolerance);

/* Feed the current raw counter value; returns the signed tick delta since
 * the previous call. Must be called at least once per half counter period
 * (32768 ticks for a 16-bit counter). */
int32_t encoder_update(encoder_t *enc, uint32_t raw);

/* Report an index pulse captured with the raw counter value at that edge. */
void encoder_on_index(encoder_t *enc, uint32_t captured_raw);

#endif
