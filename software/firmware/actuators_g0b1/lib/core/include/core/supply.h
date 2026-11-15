/* Supplies measured by ADC1 against VREFINT (STM32G0: calibrated at 3.0 V). */
#ifndef CORE_SUPPLY_H
#define CORE_SUPPLY_H

#include <stdint.h>

#define VREFINT_CAL_VDDA_V 3.0f
#define ADC_FULL_SCALE 4095.0f

typedef struct {
    uint16_t vrefint;
    uint16_t vrefint_cal;   /* factory value, VREFINT at 3.0 V */
    uint16_t vbat;          /* PA0, ADC1_IN0 */
    uint16_t v12;           /* PA1, ADC1_IN1 */
} supply_raw_t;

/* VDDA in volts; 0 for a reading that cannot be one. */
float supply_vdda(uint16_t vrefint_raw, uint16_t vrefint_cal);
/* The voltage before a divider of ratio, from its ADC reading. */
float supply_divided(uint16_t raw, float vdda, float ratio);

#endif
