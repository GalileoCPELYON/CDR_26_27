/* FDCAN1, the robot bus, in classic CAN. Same scheme as the motor board's. */
#include "bsp/board.h"
#include "bsp/bsp.h"
#include "common/can_timing.h"
#include "common/ring.h"

#define SAMPLE_POINT_PERMILLE 875u /* CiA 301 recommendation */
#define LOOPBACK_TIMEOUT_MS 10u

static FDCAN_HandleTypeDef hcan = {.Instance = FDCAN1};
RING_DEFINE(rx_ring, can_frame_t, 64);

static int can_send(void *ctx, const can_frame_t *f);
static const can_port_t port = {.send = can_send, .ctx = NULL};

/* Classic DLC 0..8 and the HAL's encoding of it, whatever its version. */
static const uint32_t dlc_code[9] = {FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
                                     FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
                                     FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8};

static uint8_t dlc_bytes(uint32_t code)
{
    for (uint8_t i = 0; i < 9u; i++) {
        if (dlc_code[i] == code) {
            return i;
        }
    }
    return 8u; /* an FD length: never on a classic bus */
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
    g.Pin = CAN_PINS;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = CAN_AF;
    HAL_GPIO_Init(CAN_PORT, &g);
}

static bool configure(uint32_t bitrate, uint32_t mode)
{
    can_timing_t t;
    if (!can_timing_compute(HAL_RCC_GetPCLK1Freq(), bitrate, SAMPLE_POINT_PERMILLE, &t)) {
        return false;
    }
    (void)HAL_FDCAN_Stop(&hcan);
    (void)HAL_FDCAN_DeInit(&hcan);
    FDCAN_InitTypeDef *i = &hcan.Init;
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
    i->DataPrescaler = 1;
    i->DataSyncJumpWidth = 1;
    i->DataTimeSeg1 = 1;
    i->DataTimeSeg2 = 1;
    i->StdFiltersNbr = 0;
    i->ExtFiltersNbr = 0;
    i->TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hcan) != HAL_OK) {
        return false;
    }
    /* Every standard data frame to FIFO0; the software keeps its node's. */
    if (HAL_FDCAN_ConfigGlobalFilter(&hcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
        return false;
    }
    return HAL_FDCAN_Start(&hcan) == HAL_OK;
}

bool bsp_can_init(uint32_t bitrate)
{
    pins_init();
    if (!configure(bitrate, FDCAN_MODE_NORMAL)) {
        return false;
    }
    if (HAL_FDCAN_ActivateNotification(&hcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        return false;
    }
    HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
    return true;
}

static void header(FDCAN_TxHeaderTypeDef *tx, uint32_t id, uint8_t len)
{
    tx->Identifier = id & 0x7FFu;
    tx->IdType = FDCAN_STANDARD_ID;
    tx->TxFrameType = FDCAN_DATA_FRAME;
    tx->DataLength = dlc_code[len > 8u ? 8u : len];
    tx->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx->BitRateSwitch = FDCAN_BRS_OFF;
    tx->FDFormat = FDCAN_CLASSIC_CAN;
    tx->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx->MessageMarker = 0;
}

bool bsp_can_loopback_test(uint32_t bitrate)
{
    pins_init();
    if (!configure(bitrate, FDCAN_MODE_INTERNAL_LOOPBACK)) {
        return false;
    }
    FDCAN_TxHeaderTypeDef tx;
    header(&tx, 0x7FE, 8);
    uint8_t out[8] = {0xA5, 0x5A, 0x00, 0xFF, 0x12, 0x34, 0x01, 0xC3};
    bool ok = HAL_FDCAN_AddMessageToTxFifoQ(&hcan, &tx, out) == HAL_OK;
    const uint32_t start = HAL_GetTick();
    while (ok && HAL_FDCAN_GetRxFifoFillLevel(&hcan, FDCAN_RX_FIFO0) == 0) {
        if (HAL_GetTick() - start > LOOPBACK_TIMEOUT_MS) {
            ok = false;
        }
    }
    if (ok) {
        FDCAN_RxHeaderTypeDef rx;
        uint8_t in[8] = {0};
        ok = HAL_FDCAN_GetRxMessage(&hcan, FDCAN_RX_FIFO0, &rx, in) == HAL_OK && rx.Identifier == 0x7FE &&
             dlc_bytes(rx.DataLength) == 8u;
        for (int i = 0; ok && i < 8; i++) {
            ok = in[i] == out[i];
        }
    }
    (void)HAL_FDCAN_Stop(&hcan);
    (void)HAL_FDCAN_DeInit(&hcan);
    return ok;
}

static int can_send(void *ctx, const can_frame_t *f)
{
    (void)ctx;
    if (f->len > 8u || HAL_FDCAN_GetTxFifoFreeLevel(&hcan) == 0) {
        return -1;
    }
    FDCAN_TxHeaderTypeDef tx;
    header(&tx, f->id, f->len);
    return HAL_FDCAN_AddMessageToTxFifoQ(&hcan, &tx, (uint8_t *)f->data) == HAL_OK ? 0 : -1;
}

const can_port_t *bsp_can_port(void)
{
    return &port;
}

bool bsp_can_pop(can_frame_t *out)
{
    return ring_pop(&rx_ring, out);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t its)
{
    (void)its;
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];
    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) {
            break;
        }
        if (rx.IdType != FDCAN_STANDARD_ID || rx.RxFrameType != FDCAN_DATA_FRAME) {
            continue;
        }
        can_frame_t f = {.id = rx.Identifier, .len = dlc_bytes(rx.DataLength)};
        for (uint8_t i = 0; i < f.len; i++) {
            f.data[i] = data[i];
        }
        (void)ring_push(&rx_ring, &f);
    }
}

/* FDCAN1 interrupt line 0 shares its vector with TIM16, unused here. */
void TIM16_FDCAN_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hcan);
}
