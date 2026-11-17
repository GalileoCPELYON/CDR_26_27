/*
 * The three serial lines, interrupt driven: a receive ring each, filled by
 * the interrupt and emptied by the main loop, and a transmit ring each.
 * USART1 is the AX-12A's half-duplex bus: its receiver is off while it
 * transmits, back on at transmission complete, so it never hears itself.
 * USART2 reads its own TX on the TMC2209's single wire: the logic expects
 * that echo (core/tmc2209.h).
 */
#include "bsp/board.h"
#include "bsp/bsp.h"
#include "common/ring.h"

typedef struct {
    UART_HandleTypeDef h;
    ring_t *rx;
    ring_t *tx;
    bool half_duplex;
    byte_port_t port;
} line_t;

RING_DEFINE(console_rx, uint8_t, 128);
RING_DEFINE(console_tx, uint8_t, 1024);
RING_DEFINE(tmc_rx, uint8_t, 64);
RING_DEFINE(tmc_tx, uint8_t, 64);
RING_DEFINE(ax12_rx, uint8_t, 64);
RING_DEFINE(ax12_tx, uint8_t, 64);

static void line_write(void *ctx, const uint8_t *data, size_t len);

static line_t console = {.h = {.Instance = CONSOLE_UART}, .rx = &console_rx, .tx = &console_tx};
static line_t tmc = {.h = {.Instance = TMC_UART}, .rx = &tmc_rx, .tx = &tmc_tx, .port = {line_write, &tmc}};
static line_t ax12 = {
    .h = {.Instance = AX12_UART}, .rx = &ax12_rx, .tx = &ax12_tx, .half_duplex = true, .port = {line_write, &ax12}};

static void pins(GPIO_TypeDef *port, uint32_t pins_mask, uint32_t mode, uint32_t pull, uint32_t af)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = pins_mask;
    g.Mode = mode;
    g.Pull = pull;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = af;
    HAL_GPIO_Init(port, &g);
}

static void start(line_t *l, uint32_t baud, IRQn_Type irq)
{
    UART_InitTypeDef *i = &l->h.Init;
    i->BaudRate = baud;
    i->WordLength = UART_WORDLENGTH_8B;
    i->StopBits = UART_STOPBITS_1;
    i->Parity = UART_PARITY_NONE;
    i->Mode = UART_MODE_TX_RX;
    i->HwFlowCtl = UART_HWCONTROL_NONE;
    i->OverSampling = UART_OVERSAMPLING_16;
    i->OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    i->ClockPrescaler = UART_PRESCALER_DIV1;
    const HAL_StatusTypeDef s = l->half_duplex ? HAL_HalfDuplex_Init(&l->h) : HAL_UART_Init(&l->h);
    if (s != HAL_OK) {
        return;
    }
    SET_BIT(l->h.Instance->CR1, USART_CR1_RXNEIE_RXFNEIE);
    HAL_NVIC_SetPriority(irq, 3, 0);
    HAL_NVIC_EnableIRQ(irq);
}

void bsp_console_init(uint32_t baud)
{
    __HAL_RCC_USART3_CLK_ENABLE();
    pins(CONSOLE_PORT, CONSOLE_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, CONSOLE_AF);
    start(&console, baud, USART3_4_5_6_LPUART1_IRQn);
}

void bsp_tmc_init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    pins(TMC_UART_PORT, TMC_UART_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, TMC_UART_AF);
    start(&tmc, TMC_UART_BAUD, USART2_LPUART2_IRQn);
}

void bsp_ax12_init(uint32_t baud)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    /* Open drain on the bus pulled up to 5 V by R18. */
    pins(AX12_UART_PORT, AX12_UART_PIN, GPIO_MODE_AF_OD, GPIO_NOPULL, AX12_UART_AF);
    start(&ax12, baud, USART1_IRQn);
}

static void line_write(void *ctx, const uint8_t *data, size_t len)
{
    line_t *l = ctx;
    for (size_t i = 0; i < len; i++) {
        (void)ring_push(l->tx, &data[i]);
    }
    if (l->half_duplex) {
        CLEAR_BIT(l->h.Instance->CR1, USART_CR1_RE);
    }
    SET_BIT(l->h.Instance->CR1, USART_CR1_TXEIE_TXFNFIE);
}

void bsp_console_write(const char *s, size_t len)
{
    line_write(&console, (const uint8_t *)s, len);
}

static int getc_of(line_t *l)
{
    uint8_t c;
    return ring_pop(l->rx, &c) ? c : -1;
}

int bsp_console_getc(void)
{
    return getc_of(&console);
}

const byte_port_t *bsp_tmc_port(void)
{
    return &tmc.port;
}

int bsp_tmc_getc(void)
{
    return getc_of(&tmc);
}

const byte_port_t *bsp_ax12_port(void)
{
    return &ax12.port;
}

int bsp_ax12_getc(void)
{
    return getc_of(&ax12);
}

static void serve(line_t *l)
{
    USART_TypeDef *u = l->h.Instance;
    const uint32_t isr = u->ISR;
    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) != 0) {
        u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    }
    if ((isr & USART_ISR_RXNE_RXFNE) != 0) {
        const uint8_t c = (uint8_t)u->RDR;
        (void)ring_push(l->rx, &c);
    }
    if ((u->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0 && (isr & USART_ISR_TXE_TXFNF) != 0) {
        uint8_t c;
        if (ring_pop(l->tx, &c)) {
            u->TDR = c;
        } else {
            CLEAR_BIT(u->CR1, USART_CR1_TXEIE_TXFNFIE);
            if (l->half_duplex) {
                SET_BIT(u->CR1, USART_CR1_TCIE); /* hear the bus once the last bit is out */
            }
        }
    }
    if ((u->CR1 & USART_CR1_TCIE) != 0 && (isr & USART_ISR_TC) != 0) {
        CLEAR_BIT(u->CR1, USART_CR1_TCIE);
        u->ICR = USART_ICR_TCCF;
        SET_BIT(u->CR1, USART_CR1_RE);
    }
}

void USART1_IRQHandler(void)
{
    serve(&ax12);
}

void USART2_LPUART2_IRQHandler(void)
{
    serve(&tmc);
}

void USART3_4_5_6_LPUART1_IRQHandler(void)
{
    serve(&console);
}
