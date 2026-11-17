/* ADC1: VREFINT, then VBAT_SENSE and V12_SENSE, one polled sequence. */
#include "bsp/board.h"
#include "bsp/bsp.h"

#define CONVERSIONS 3u
#define POLL_TIMEOUT_MS 2u

static ADC_HandleTypeDef hadc = {.Instance = ADC1};
static bool ready;

bool bsp_adc_init(void)
{
    __HAL_RCC_ADC_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = SENSE_PINS;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(SENSE_PORT, &g);

    ADC_InitTypeDef *i = &hadc.Init;
    i->ClockPrescaler = ADC_CLOCK_ASYNC_DIV4; /* 16 MHz from SYSCLK */
    i->Resolution = ADC_RESOLUTION_12B;
    i->DataAlign = ADC_DATAALIGN_RIGHT;
    i->ScanConvMode = ADC_SCAN_ENABLE;
    i->EOCSelection = ADC_EOC_SINGLE_CONV;
    i->LowPowerAutoWait = DISABLE;
    i->LowPowerAutoPowerOff = DISABLE;
    i->ContinuousConvMode = DISABLE;
    i->NbrOfConversion = CONVERSIONS;
    i->DiscontinuousConvMode = DISABLE;
    i->ExternalTrigConv = ADC_SOFTWARE_START;
    i->ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    i->DMAContinuousRequests = DISABLE;
    i->Overrun = ADC_OVR_DATA_OVERWRITTEN;
    /* 160.5 cycles at 16 MHz: 10 us, above VREFINT's 4 us and slow enough
     * for the 9 k source of the dividers with their 100 nF. */
    i->SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;
    i->SamplingTimeCommon2 = ADC_SAMPLETIME_160CYCLES_5;
    i->OversamplingMode = DISABLE;
    i->TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
    if (HAL_ADC_Init(&hadc) != HAL_OK) {
        return false;
    }
    static const uint32_t channels[CONVERSIONS] = {ADC_CHANNEL_VREFINT, VBAT_ADC_CHANNEL, V12_ADC_CHANNEL};
    static const uint32_t ranks[CONVERSIONS] = {ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3};
    for (unsigned k = 0; k < CONVERSIONS; k++) {
        ADC_ChannelConfTypeDef c = {0};
        c.Channel = channels[k];
        c.Rank = ranks[k];
        c.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
        if (HAL_ADC_ConfigChannel(&hadc, &c) != HAL_OK) {
            return false;
        }
    }
    if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK) {
        return false;
    }
    ready = true;
    return true;
}

bool bsp_adc_read(supply_raw_t *raw)
{
    if (!ready || HAL_ADC_Start(&hadc) != HAL_OK) {
        return false;
    }
    uint16_t v[CONVERSIONS];
    for (unsigned k = 0; k < CONVERSIONS; k++) {
        if (HAL_ADC_PollForConversion(&hadc, POLL_TIMEOUT_MS) != HAL_OK) {
            (void)HAL_ADC_Stop(&hadc);
            return false;
        }
        v[k] = (uint16_t)HAL_ADC_GetValue(&hadc);
    }
    (void)HAL_ADC_Stop(&hadc);
    raw->vrefint = v[0];
    raw->vrefint_cal = *VREFINT_CAL_ADDR;
    raw->vbat = v[1];
    raw->v12 = v[2];
    return true;
}
