#include "core/supply.h"

float supply_vdda(uint16_t vrefint_raw, uint16_t vrefint_cal)
{
    if (vrefint_raw == 0 || vrefint_cal == 0) {
        return 0.0f;
    }
    return VREFINT_CAL_VDDA_V * (float)vrefint_cal / (float)vrefint_raw;
}

float supply_divided(uint16_t raw, float vdda, float ratio)
{
    return (float)raw / ADC_FULL_SCALE * vdda * ratio;
}
