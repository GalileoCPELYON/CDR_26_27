#include "bsp/board.h"
#include "bsp/bsp.h"
#include "common/ring.h"

static UART_HandleTypeDef huart1;
RING_DEFINE(rx_ring, char, 128);
RING_DEFINE(tx_ring, char, 2048);

void bsp_uart_init(uint32_t baud)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = UART_PINS;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = UART_AF;
    HAL_GPIO_Init(UART_PORT, &g);

    huart1.Instance = USART1;
    huart1.Init.BaudRate = baud;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        return;
    }
    /* Interrupt-driven both ways, handled below without the HAL state
     * machine: RXNE pushes, TXE pops. */
    SET_BIT(USART1->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void bsp_uart_write(const char *s, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (!ring_push(&tx_ring, &s[i])) {
            break;
        }
    }
    SET_BIT(USART1->CR1, USART_CR1_TXEIE_TXFNFIE);
}

int bsp_uart_getc(void)
{
    char c;
    return ring_pop(&rx_ring, &c) ? (unsigned char)c : -1;
}

void bsp_uart_flush(void)
{
    const uint32_t start = HAL_GetTick();
    while (tx_ring.head != tx_ring.tail && HAL_GetTick() - start < 500u) {
    }
    while (!(USART1->ISR & USART_ISR_TC) && HAL_GetTick() - start < 500u) {
    }
}

void USART1_IRQHandler(void)
{
    const uint32_t isr = USART1->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
    if (isr & USART_ISR_RXNE_RXFNE) {
        const char c = (char)(USART1->RDR & 0xFFu);
        (void)ring_push(&rx_ring, &c);
    }
    if ((isr & USART_ISR_TXE_TXFNF) && (USART1->CR1 & USART_CR1_TXEIE_TXFNFIE)) {
        char c;
        if (ring_pop(&tx_ring, &c)) {
            USART1->TDR = (uint8_t)c;
        } else {
            CLEAR_BIT(USART1->CR1, USART_CR1_TXEIE_TXFNFIE);
        }
    }
}
