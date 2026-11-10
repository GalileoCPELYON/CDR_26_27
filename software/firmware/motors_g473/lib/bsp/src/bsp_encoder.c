#include "bsp/board.h"
#include "bsp/bsp.h"
#include "common/ring.h"

/* E6B2-CWZ1X, 2000 pulses/rev, x4 quadrature = 8000 ticks. At 1.5 m/s on a
 * 60 mm caster: 8 rev/s, an edge every ~15 us. The input filter (fDTS/4,
 * N = 6, about 140 ns) rejects glitches far below that. */
#define ENC_FILTER 6u

typedef struct {
    uint8_t channel; /* 1 = ENC1/TIM2, 2 = ENC2/TIM4 */
    uint32_t raw;
} index_event_t;

static TIM_HandleTypeDef htim2;
static TIM_HandleTypeDef htim4;
RING_DEFINE(index_ring, index_event_t, 16);

static void encoder_timer(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t period, uint32_t index_channel)
{
    h->Instance = inst;
    h->Init.Prescaler = 0;
    h->Init.CounterMode = TIM_COUNTERMODE_UP;
    h->Init.Period = period;
    h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV4;
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef e = {0};
    e.EncoderMode = TIM_ENCODERMODE_TI12;
    e.IC1Polarity = TIM_ICPOLARITY_RISING;
    e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC1Prescaler = TIM_ICPSC_DIV1;
    e.IC1Filter = ENC_FILTER;
    e.IC2Polarity = TIM_ICPOLARITY_RISING;
    e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    e.IC2Prescaler = TIM_ICPSC_DIV1;
    e.IC2Filter = ENC_FILTER;
    HAL_TIM_Encoder_Init(h, &e);

    /* The free channel captures the counter on the Z index rising edge. */
    TIM_IC_InitTypeDef ic = {0};
    ic.ICPolarity = TIM_ICPOLARITY_RISING;
    ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
    ic.ICPrescaler = TIM_ICPSC_DIV1;
    ic.ICFilter = ENC_FILTER;
    HAL_TIM_IC_ConfigChannel(h, &ic, index_channel);

    HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL);
    HAL_TIM_IC_Start_IT(h, index_channel);
}

void bsp_encoders_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL; /* AM26LV32 outputs are push-pull */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = ENC1_PINS;
    g.Alternate = ENC1_AF;
    HAL_GPIO_Init(ENC1_PORT, &g);
    g.Pin = ENC2_PINS;
    g.Alternate = ENC2_AF;
    HAL_GPIO_Init(ENC2_PORT, &g);

    encoder_timer(&htim2, TIM2, 0xFFFFFFFFu, TIM_CHANNEL_3);
    encoder_timer(&htim4, TIM4, 0xFFFFu, TIM_CHANNEL_4);

    HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(TIM4_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

uint32_t bsp_enc1_raw(void)
{
    return TIM2->CNT;
}

uint32_t bsp_enc2_raw(void)
{
    return TIM4->CNT & 0xFFFFu;
}

bool bsp_enc_pop_index(unsigned *channel, uint32_t *captured_raw)
{
    index_event_t ev;
    if (!ring_pop(&index_ring, &ev)) {
        return false;
    }
    *channel = ev.channel;
    *captured_raw = ev.raw;
    return true;
}

void TIM2_IRQHandler(void)
{
    if (TIM2->SR & TIM_SR_CC3IF) {
        const index_event_t ev = {1, TIM2->CCR3}; /* reading CCR3 clears CC3IF */
        (void)ring_push(&index_ring, &ev);
    }
    TIM2->SR = ~(TIM_SR_CC3IF | TIM_SR_CC3OF);
}

void TIM4_IRQHandler(void)
{
    if (TIM4->SR & TIM_SR_CC4IF) {
        const index_event_t ev = {2, TIM4->CCR4 & 0xFFFFu};
        (void)ring_push(&index_ring, &ev);
    }
    TIM4->SR = ~(TIM_SR_CC4IF | TIM_SR_CC4OF);
}
