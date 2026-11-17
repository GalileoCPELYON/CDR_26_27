/*
 * +BATT measurement on PC0 (ADC1_IN6) through R2 = 100 k / R3 = 10 k.
 *
 * VDDA is the AMS1117 output (+/-1.5 %), so a fixed 3.3 V reference costs up
 * to +/-0.8 V at 24 V (simulation, VBAT_SENSE Monte-Carlo). The firmware
 * measures VREFINT and uses the factory calibration VREFINT_CAL, taken at
 * VDDA = 3.0 V, to recover the real VDDA (+/-0.55 V left, mostly from the 1 %
 * resistors).
 */
#ifndef CORE_VBAT_H
#define CORE_VBAT_H

#include <stdint.h>

#define VBAT_DIVIDER_RATIO 11.0f       /* (100 k + 10 k) / 10 k */
#define VREFINT_CAL_VDDA_MV 3000.0f    /* STM32G4 reference manual */
#define ADC_FULL_SCALE 4095.0f

/* VDDA in volts from a VREFINT conversion and the factory calibration. */
float vbat_vdda_from_vrefint(uint16_t vrefint_raw, uint16_t vrefint_cal);

/* Battery voltage in volts from the divider conversion and VDDA. */
float vbat_from_raw(uint16_t vbat_raw, float vdda_v);

typedef enum {
    VBAT_ABSENT = 0,   /* below 3 V: no battery, USB powered */
    VBAT_LOW,
    VBAT_NOMINAL,
    VBAT_HIGH,         /* above the buck converter limit */
} vbat_level_t;

vbat_level_t vbat_classify(float vbat_v, float low_v, float high_v);

#endif
