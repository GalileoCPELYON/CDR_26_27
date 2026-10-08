/* Watchdog, core interrupt handlers and the HAL time base. */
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
    /* Halt the watchdog while the debugger stops the core, and keep the
     * debug port alive while the main loop sleeps in WFI. */
    __HAL_DBGMCU_FREEZE_IWDG();
    HAL_DBGMCU_EnableDBGSleepMode();
}

void bsp_iwdg_kick(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}

bool bsp_reset_was_watchdog(void)
{
    return reset_by_watchdog;
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void NMI_Handler(void)
{
    /* Clock security system or SRAM parity: nothing safe to do but reset. */
    NVIC_SystemReset();
}

/* Faults stop here with the stacked registers reachable from the debugger
 * (fault_frame); without a debugger the watchdog resets the board. */
volatile uint32_t *fault_frame;

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile("tst lr, #4\n"
                   "ite eq\n"
                   "mrseq r0, msp\n"
                   "mrsne r0, psp\n"
                   "ldr r1, =fault_frame\n"
                   "str r0, [r1]\n"
                   "b .\n");
}

void MemManage_Handler(void)
{
    for (;;) {
    }
}

void BusFault_Handler(void)
{
    for (;;) {
    }
}

void UsageFault_Handler(void)
{
    for (;;) {
    }
}
