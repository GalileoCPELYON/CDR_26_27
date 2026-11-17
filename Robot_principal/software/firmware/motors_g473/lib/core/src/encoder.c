#include "core/encoder.h"

#include <stdlib.h>

static int32_t wrap_delta(uint8_t bits, uint32_t from, uint32_t to)
{
    if (bits >= 32) {
        return (int32_t)(to - from);
    }
    const uint32_t mask = (1u << bits) - 1u;
    uint32_t d = (to - from) & mask;
    if (d & (1u << (bits - 1))) {
        return (int32_t)d - (int32_t)(1u << bits);
    }
    return (int32_t)d;
}

void encoder_init(encoder_t *enc, uint8_t counter_bits, uint32_t first_raw, int32_t ticks_per_rev,
                  uint32_t index_tolerance)
{
    enc->counter_bits = counter_bits;
    enc->last_raw = first_raw;
    enc->position = 0;
    enc->ticks_per_rev = ticks_per_rev;
    enc->index_tolerance = index_tolerance;
    enc->have_index = false;
    enc->last_index_position = 0;
    enc->index_count = 0;
    enc->index_errors = 0;
    enc->last_index_error = 0;
}

int32_t encoder_update(encoder_t *enc, uint32_t raw)
{
    int32_t d = wrap_delta(enc->counter_bits, enc->last_raw, raw);
    enc->last_raw = raw;
    enc->position += d;
    return d;
}

void encoder_on_index(encoder_t *enc, uint32_t captured_raw)
{
    /* Position at the index edge, relative to the last polled value. */
    int64_t at = enc->position + wrap_delta(enc->counter_bits, enc->last_raw, captured_raw);
    enc->index_count++;
    if (enc->have_index) {
        int64_t moved = at - enc->last_index_position;
        int64_t turns = moved / enc->ticks_per_rev;
        int64_t rest = moved - turns * enc->ticks_per_rev;
        /* Nearest whole number of turns: the wheel may turn back between two
         * index edges, so only the remainder is checked. */
        if (rest > enc->ticks_per_rev / 2) {
            rest -= enc->ticks_per_rev;
        } else if (rest < -enc->ticks_per_rev / 2) {
            rest += enc->ticks_per_rev;
        }
        if ((uint64_t)llabs(rest) > enc->index_tolerance) {
            enc->index_errors++;
            enc->last_index_error = (int32_t)rest;
        }
    }
    enc->have_index = true;
    enc->last_index_position = at;
}
