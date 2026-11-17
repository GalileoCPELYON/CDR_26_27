#include "core/vbat.h"

float vbat_vdda_from_vrefint(uint16_t vrefint_raw, uint16_t vrefint_cal)
{
    if (vrefint_raw == 0) {
        return 0.0f;
    }
    return VREFINT_CAL_VDDA_MV * (float)vrefint_cal / (float)vrefint_raw / 1000.0f;
}

float vbat_from_raw(uint16_t vbat_raw, float vdda_v)
{
    return (float)vbat_raw * vdda_v / ADC_FULL_SCALE * VBAT_DIVIDER_RATIO;
}

vbat_level_t vbat_classify(float vbat_v, float low_v, float high_v)
{
    if (vbat_v < 3.0f) {
        return VBAT_ABSENT;
    }
    if (vbat_v < low_v) {
        return VBAT_LOW;
    }
    if (vbat_v > high_v) {
        return VBAT_HIGH;
    }
    return VBAT_NOMINAL;
}
