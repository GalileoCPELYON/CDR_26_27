/* Watchdog, boot identifier, core interrupt handlers and the HAL time base. */
#include "bsp/board.h"
#include "bsp/bsp.h"

static IWDG_HandleTypeDef hiwdg;
static bool reset_by_watchdog;

void bsp_iwdg_init(uint32_t timeout_ms)
{
    reset_by_watchdog = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    /* LSI 32 kHz / 32 = 1 kHz: one count per millisecond. */
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
    hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
    hiwdg.Init.Reload = timeout_ms > 4095u ? 4095u : timeout_ms;
    (void)HAL_IWDG_Init(&hiwdg);
    /* Halt the watchdog while the debugger stops the core. */
    __HAL_DBGMCU_FREEZE_IWDG();
}

void bsp_iwdg_kick(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}

bool bsp_reset_was_watchdog(void)
{
    return reset_by_watchdog;
}

uint16_t bsp_boot_id(void)
{
    /* The unique ID tells boards apart; the noise of the last bits of the
     * ADC and the SysTick phase, which the crystal's start-up time moves,
     * tell boots apart. */
    uint32_t h = 2166136261u;
    const uint32_t *uid = (const uint32_t *)UID_BASE;
    for (unsigned i = 0; i < 3u; i++) {
        h = (h ^ uid[i]) * 16777619u;
    }
    for (unsigned i = 0; i < 16u; i++) {
        supply_raw_t raw;
        if (bsp_adc_read(&raw)) {
            h = (h ^ (uint32_t)(raw.vrefint ^ raw.vbat << 4 ^ raw.v12 << 8)) * 16777619u;
        }
        h = (h ^ SysTick->VAL) * 16777619u;
    }
    const uint16_t id = (uint16_t)(h ^ h >> 16);
    return id != 0 ? id : 1u;
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void NMI_Handler(void)
{
    NVIC_SystemReset();
}

/* A fault stops here, for the debugger; without one the watchdog resets
 * the board, every output back to off. */
void HardFault_Handler(void)
{
    for (;;) {
    }
}
