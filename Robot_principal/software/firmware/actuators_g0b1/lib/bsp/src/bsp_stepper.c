/*
 * The step generator: TIM15 at 1 MHz, CH1 in PWM mode 1 on STEP. A period
 * whose compare value is PULSE_US starts with a step pulse, one whose
 * compare is zero is quiet. The update interrupt, at the start of every
 * period, counts the pulse that begins, then prepares the next period from
 * the latest request: its length from the rate, quiet once the position
 * reaches the limit. The direction changes only after a quiet period, so DIR
 * always settles long before the next pulse. Idle, the timer ticks at 1 kHz.
 */
#include "bsp/board.h"
#include "bsp/bsp.h"
#include "core/board_config.h"

#define TICK_HZ 1000000u
#define PULSE_US 5u
#define IDLE_ARR 999u
#define MIN_ARR 49u     /* 20 kHz at most */
#define MAX_ARR 65535u

static volatile int32_t position;
static volatile int32_t req_rate;
static volatile int32_t req_limit;
static int8_t dir = 1;          /* +1 up */
static bool pulse_now;          /* the period that begins carries a pulse */

void bsp_stepper_init(void)
{
    __HAL_RCC_TIM15_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = STEPPER_STEP_PIN;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = STEPPER_STEP_AF;
    HAL_GPIO_Init(STEPPER_PORT, &g);
    HAL_GPIO_WritePin(STEPPER_PORT, STEPPER_DIR_PIN, LIFT_DIR_UP ? GPIO_PIN_SET : GPIO_PIN_RESET);
    TIM15->CR1 = 0;
    TIM15->PSC = (uint16_t)(HAL_RCC_GetPCLK1Freq() / TICK_HZ - 1u);
    TIM15->ARR = IDLE_ARR;
    TIM15->CCR1 = 0;
    TIM15->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE; /* PWM mode 1, preloaded */
    TIM15->CCER = TIM_CCER_CC1E;
    TIM15->BDTR = TIM_BDTR_MOE;
    TIM15->EGR = TIM_EGR_UG;
    TIM15->SR = 0;
    TIM15->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM15_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM15_IRQn);
    TIM15->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void bsp_stepper_run(int32_t rate, int32_t limit)
{
    __disable_irq();
    req_rate = rate;
    req_limit = limit;
    __enable_irq();
}

int32_t bsp_stepper_position(void)
{
    return position;
}

void bsp_stepper_zero(void)
{
    __disable_irq();
    position = 0;
    __enable_irq();
}

void TIM15_IRQHandler(void)
{
    TIM15->SR = ~TIM_SR_UIF;
    if (pulse_now) {
        position += dir;
    }
    const int32_t rate = req_rate;
    const int32_t limit = req_limit;
    const int8_t want_dir = rate > 0 ? 1 : -1;
    bool pulse = rate != 0 && position != limit && ((want_dir > 0) == (limit > position));
    if (pulse && want_dir != dir) {
        if (pulse_now) {
            pulse = false; /* one quiet period before turning */
        } else {
            dir = want_dir;
            HAL_GPIO_WritePin(STEPPER_PORT, STEPPER_DIR_PIN,
                              (dir > 0) == (LIFT_DIR_UP != 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
    }
    if (pulse) {
        const uint32_t r = (uint32_t)(rate > 0 ? rate : -rate);
        uint32_t arr = TICK_HZ / r - 1u;
        arr = arr < MIN_ARR ? MIN_ARR : (arr > MAX_ARR ? MAX_ARR : arr);
        TIM15->ARR = arr;
        TIM15->CCR1 = PULSE_US;
    } else {
        TIM15->ARR = IDLE_ARR;
        TIM15->CCR1 = 0;
    }
    pulse_now = pulse;
}
