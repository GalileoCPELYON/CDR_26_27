/*
 * TIMINGR value of the STM32 I2C v2 peripheral (G4, F7, L4...) for fast mode,
 * computed from the kernel clock and the bus rise/fall times instead of a
 * magic number copied from CubeMX. Follows the reference manual equations
 * (RM0440, "I2C timings") with the analog filter on and no digital filter.
 */
#ifndef CORE_I2C_TIMING_H
#define CORE_I2C_TIMING_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t timingr;
    uint32_t scl_hz;      /* resulting SCL frequency (estimate) */
    uint32_t t_low_ns;
    uint32_t t_high_ns;
    uint32_t t_setup_ns;  /* data setup, (SCLDEL + 1) * tPRESC */
    uint32_t t_hold_ns;   /* data hold, SDADEL * tPRESC */
} i2c_timing_t;

/* Fast mode (400 kHz max). rise_ns/fall_ns: measured or estimated bus edges. */
bool i2c_timing_fast_mode(uint32_t kernel_hz, uint32_t target_hz, uint32_t rise_ns, uint32_t fall_ns,
                          i2c_timing_t *out);

#endif
