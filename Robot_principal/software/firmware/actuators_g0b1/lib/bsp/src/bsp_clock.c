#include "bsp/board.h"
#include "bsp/bsp.h"

static bool hse_ok;

/* 8 MHz / 1 * 16 / 2 = 64 MHz from the crystal, or 16 MHz / 1 * 8 / 2 from HSI16. */
static bool configure_pll(uint32_t source)
{
    RCC_OscInitTypeDef osc = {0};
    if (source == RCC_PLLSOURCE_HSE) {
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
        osc.HSEState = RCC_HSE_ON;
    } else {
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        osc.HSIState = RCC_HSI_ON;
        osc.HSIDiv = RCC_HSI_DIV1;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    }
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = source;
    osc.PLL.PLLM = RCC_PLLM_DIV1;
    osc.PLL.PLLN = source == RCC_PLLSOURCE_HSE ? 16u : 8u;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    return HAL_RCC_OscConfig(&osc) == HAL_OK;
}

void bsp_clock_init(void)
{
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);
    hse_ok = configure_pll(RCC_PLLSOURCE_HSE);
    if (!hse_ok && !configure_pll(RCC_PLLSOURCE_HSI)) {
        for (;;) {
            /* HSI cannot fail; if it does the watchdog is not even running. */
        }
    }
    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        for (;;) {
        }
    }
    RCC_PeriphCLKInitTypeDef per = {0};
    per.PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_USART1 | RCC_PERIPHCLK_USART2 | RCC_PERIPHCLK_ADC;
    per.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    per.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
    per.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
    per.AdcClockSelection = RCC_ADCCLKSOURCE_SYSCLK;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) {
        for (;;) {
        }
    }
}

bool bsp_clock_hse_ok(void)
{
    return hse_ok;
}

uint32_t bsp_millis(void)
{
    return HAL_GetTick();
}
