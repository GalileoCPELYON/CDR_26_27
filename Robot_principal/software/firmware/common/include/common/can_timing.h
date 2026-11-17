/*
 * FDCAN nominal bit timing for a classic CAN bus. Picks the prescaler that
 * gives the most time quanta per bit within the FDCAN limits while hitting
 * the bit rate exactly and the requested sample point as closely as possible.
 */
#ifndef COMMON_CAN_TIMING_H
#define COMMON_CAN_TIMING_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t prescaler; /* 1..512 */
    uint16_t seg1;      /* prop + phase 1, 2..256 */
    uint8_t seg2;       /* 2..128 */
    uint8_t sjw;        /* 1..seg2 */
    uint16_t tq_per_bit;
    uint16_t sample_point_permille;
} can_timing_t;

/* Returns false if no exact setting exists for this kernel clock. */
bool can_timing_compute(uint32_t kernel_hz, uint32_t bitrate, uint16_t sample_point_permille,
                        can_timing_t *out);

#endif
