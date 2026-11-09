#include "bsp/board.h"
#include "bsp/bsp.h"

static bool hse_ok;

static void configure_pll(uint32_t source, uint32_t pllm)
{
    RCC_OscInitTypeDef osc = {0};
    if (source == RCC_PLLSOURCE_HSE) {
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
        osc.HSEState = RCC_HSE_ON;
    } else {
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        osc.HSIState = RCC_HSI_ON;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    }
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = source;
    osc.PLL.PLLM = pllm;
    osc.PLL.PLLN = 85;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        if (source == RCC_PLLSOURCE_HSE) {
            hse_ok = false;
            return;
        }
        for (;;) {
            /* HSI cannot fail; if it does the watchdog is not even running. */
        }
    }
    hse_ok = (source == RCC_PLLSOURCE_HSE);
}

bool bsp_clock_init(void)
{
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    /* 8 MHz / 2 * 85 / 2 = 170 MHz from the crystal, or 16 MHz / 4 from HSI */
    configure_pll(RCC_PLLSOURCE_HSE, RCC_PLLM_DIV2);
    if (!hse_ok) {
        configure_pll(RCC_PLLSOURCE_HSI, RCC_PLLM_DIV4);
    }

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    /* HAL inserts the AHB /2 transition step required above 80 MHz. */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) {
        for (;;) {
        }
    }

    RCC_PeriphCLKInitTypeDef per = {0};
    per.PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_I2C3 | RCC_PERIPHCLK_I2C4 | RCC_PERIPHCLK_USART1 |
                               RCC_PERIPHCLK_ADC12;
    per.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    per.I2c3ClockSelection = RCC_I2C3CLKSOURCE_PCLK1;
    per.I2c4ClockSelection = RCC_I2C4CLKSOURCE_PCLK1;
    per.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
    per.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) {
        for (;;) {
        }
    }
    return hse_ok;
}

bool bsp_clock_hse_ok(void)
{
    return hse_ok;
}

uint32_t bsp_millis(void)
{
    return HAL_GetTick();
}

void bsp_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}
