#include "bsp/board.h"
#include "bsp/bsp.h"
#include "common/can_timing.h"
#include "common/ring.h"

#define SAMPLE_POINT_PERMILLE 875u /* CiA 301 recommendation */
#define LOOPBACK_TIMEOUT_MS 10u

typedef struct {
    FDCAN_HandleTypeDef h;
    ring_t *rx;
    can_port_t port;
} can_bus_t;

RING_DEFINE(mot_rx, can_frame_t, 64);
RING_DEFINE(sys_rx, can_frame_t, 64);

static int can_send(void *ctx, const can_frame_t *f);

static can_bus_t buses[2] = {
    {.h = {.Instance = FDCAN2}, .rx = &mot_rx, .port = {.send = can_send, .ctx = &buses[0]}},
    {.h = {.Instance = FDCAN3}, .rx = &sys_rx, .port = {.send = can_send, .ctx = &buses[1]}},
};

static can_bus_t *bus_of(unsigned bus)
{
    return bus == BSP_CAN_MOT ? &buses[0] : (bus == BSP_CAN_SYS ? &buses[1] : NULL);
}

static void pins_init(void)
{
    static bool done;
    if (done) {
        return;
    }
    done = true;
    __HAL_RCC_FDCAN_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = CAN_MOT_PINS;
    g.Alternate = CAN_MOT_AF;
    HAL_GPIO_Init(CAN_MOT_PORT, &g);
    g.Pin = CAN_SYS_PINS;
    g.Alternate = CAN_SYS_AF;
    HAL_GPIO_Init(CAN_SYS_PORT, &g);
}

static bool configure(can_bus_t *b, uint32_t bitrate, uint32_t mode)
{
    can_timing_t t;
    if (!can_timing_compute(HAL_RCC_GetPCLK1Freq(), bitrate, SAMPLE_POINT_PERMILLE, &t)) {
        return false;
    }
    (void)HAL_FDCAN_Stop(&b->h);
    (void)HAL_FDCAN_DeInit(&b->h);
    FDCAN_InitTypeDef *i = &b->h.Init;
    i->ClockDivider = FDCAN_CLOCK_DIV1;
    i->FrameFormat = FDCAN_FRAME_CLASSIC;
    i->Mode = mode;
    i->AutoRetransmission = ENABLE;
    i->TransmitPause = DISABLE;
    i->ProtocolException = DISABLE;
    i->NominalPrescaler = t.prescaler;
    i->NominalSyncJumpWidth = t.sjw;
    i->NominalTimeSeg1 = t.seg1;
    i->NominalTimeSeg2 = t.seg2;
    /* data phase unused in classic mode, but must be valid */
    i->DataPrescaler = 1;
    i->DataSyncJumpWidth = 1;
    i->DataTimeSeg1 = 1;
    i->DataTimeSeg2 = 1;
    i->StdFiltersNbr = 0;
    i->ExtFiltersNbr = 0;
    i->TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&b->h) != HAL_OK) {
        return false;
    }
    /* Every standard data frame to FIFO0; the software filters. */
    if (HAL_FDCAN_ConfigGlobalFilter(&b->h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
        return false;
    }
    return HAL_FDCAN_Start(&b->h) == HAL_OK;
}

bool bsp_can_init(unsigned bus, uint32_t bitrate)
{
    can_bus_t *b = bus_of(bus);
    if (b == NULL) {
        return false;
    }
    pins_init();
    if (!configure(b, bitrate, FDCAN_MODE_NORMAL)) {
        return false;
    }
    if (HAL_FDCAN_ActivateNotification(&b->h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        return false;
    }
    const IRQn_Type irq = bus == BSP_CAN_MOT ? FDCAN2_IT0_IRQn : FDCAN3_IT0_IRQn;
    HAL_NVIC_SetPriority(irq, 4, 0);
    HAL_NVIC_EnableIRQ(irq);
    return true;
}

bool bsp_can_loopback_test(unsigned bus, uint32_t bitrate)
{
    can_bus_t *b = bus_of(bus);
    if (b == NULL) {
        return false;
    }
    pins_init();
    if (!configure(b, bitrate, FDCAN_MODE_INTERNAL_LOOPBACK)) {
        return false;
    }
    FDCAN_TxHeaderTypeDef tx = {0};
    tx.Identifier = 0x7FE;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    uint8_t out[8] = {0xA5, 0x5A, 0x00, 0xFF, 0x12, 0x34, (uint8_t)bus, 0xC3};
    bool ok = HAL_FDCAN_AddMessageToTxFifoQ(&b->h, &tx, out) == HAL_OK;
    const uint32_t start = HAL_GetTick();
    while (ok && HAL_FDCAN_GetRxFifoFillLevel(&b->h, FDCAN_RX_FIFO0) == 0) {
        if (HAL_GetTick() - start > LOOPBACK_TIMEOUT_MS) {
            ok = false;
        }
    }
    if (ok) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t in[8] = {0};
        ok = HAL_FDCAN_GetRxMessage(&b->h, FDCAN_RX_FIFO0, &rx, in) == HAL_OK && rx.Identifier == 0x7FE &&
             rx.DataLength == FDCAN_DLC_BYTES_8;
        for (int i = 0; ok && i < 8; i++) {
            ok = in[i] == out[i];
        }
    }
    (void)HAL_FDCAN_Stop(&b->h);
    (void)HAL_FDCAN_DeInit(&b->h);
    return ok;
}

static int can_send(void *ctx, const can_frame_t *f)
{
    can_bus_t *b = ctx;
    if (f->len > 8) {
        return -1;
    }
    FDCAN_TxHeaderTypeDef tx = {0};
    tx.Identifier = f->id & 0x7FFu;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = f->len; /* classic DLC 0..8 equals the byte count */
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&b->h) == 0) {
        return -1;
    }
    return HAL_FDCAN_AddMessageToTxFifoQ(&b->h, &tx, (uint8_t *)f->data) == HAL_OK ? 0 : -1;
}

const can_port_t *bsp_can_port(unsigned bus)
{
    can_bus_t *b = bus_of(bus);
    return b ? &b->port : NULL;
}

bool bsp_can_pop(unsigned bus, can_frame_t *out)
{
    can_bus_t *b = bus_of(bus);
    return b != NULL && ring_pop(b->rx, out);
}

uint32_t bsp_can_rx_overruns(unsigned bus)
{
    can_bus_t *b = bus_of(bus);
    return b ? b->rx->overruns : 0;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t its)
{
    (void)its;
    can_bus_t *b = h->Instance == FDCAN2 ? &buses[0] : &buses[1];
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];
    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            break;
        }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME) {
            continue;
        }
        can_frame_t f = {.id = rx.Identifier, .len = (uint8_t)(rx.DataLength > 8 ? 8 : rx.DataLength)};
        for (uint8_t i = 0; i < f.len; i++) {
            f.data[i] = data[i];
        }
        (void)ring_push(b->rx, &f);
    }
}

void FDCAN2_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&buses[0].h);
}

void FDCAN3_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&buses[1].h);
}
