#include "bsp/board.h"
#include "bsp/bsp.h"
#include "core/vbat.h"
#include "stm32g4xx_ll_adc.h"

#define SAMPLES 16u

static ADC_HandleTypeDef hadc1;

bool bsp_adc_init(void)
{
    __HAL_RCC_ADC12_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = VBAT_PIN;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(VBAT_PORT, &g);

    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4; /* 170 / 4 = 42.5 MHz < 60 MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation = 0;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc1.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        return false;
    }
    return HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) == HAL_OK;
}

static bool convert(uint32_t channel, uint16_t *out)
{
    ADC_ChannelConfTypeDef c = {0};
    c.Channel = channel;
    c.Rank = ADC_REGULAR_RANK_1;
    /* Longest sampling: VBAT_SENSE has a 9.1 k source (C3 helps), VREFINT
     * needs at least 4 us (datasheet tS_vrefint). 640.5 cycles = 15 us. */
    c.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
    c.SingleDiff = ADC_SINGLE_ENDED;
    c.OffsetNumber = ADC_OFFSET_NONE;
    c.Offset = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) {
        return false;
    }
    uint32_t sum = 0;
    for (uint32_t i = 0; i < SAMPLES; i++) {
        if (HAL_ADC_Start(&hadc1) != HAL_OK || HAL_ADC_PollForConversion(&hadc1, 2) != HAL_OK) {
            return false;
        }
        sum += HAL_ADC_GetValue(&hadc1);
    }
    *out = (uint16_t)((sum + SAMPLES / 2u) / SAMPLES);
    return true;
}

bool bsp_adc_read_supply(float *vdda_v, float *vbat_v)
{
    uint16_t vref = 0, vbat = 0;
    if (!convert(ADC_CHANNEL_VREFINT, &vref) || !convert(VBAT_ADC_CHANNEL, &vbat)) {
        return false;
    }
    *vdda_v = vbat_vdda_from_vrefint(vref, *VREFINT_CAL_ADDR);
    *vbat_v = vbat_from_raw(vbat, *vdda_v);
    return true;
}
