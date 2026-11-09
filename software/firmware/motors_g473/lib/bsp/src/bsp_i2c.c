#include "bsp/board.h"
#include "bsp/bsp.h"
#include "core/i2c_timing.h"

#define I2C_TIMEOUT_MS 5u
/* GY-521: 4.7 k pull-ups on the module, short cable on J14. */
#define I2C_RISE_NS 300u
#define I2C_FALL_NS 30u

static I2C_HandleTypeDef hi2c3;
static I2C_HandleTypeDef hi2c4;

static int i2c_write(void *ctx, uint8_t addr, const uint8_t *data, size_t len);
static int i2c_write_read(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen);
static void i2c_delay(void *ctx, uint32_t ms);

static const i2c_bus_t bus = {
    .write = i2c_write,
    .write_read = i2c_write_read,
    .delay_ms = i2c_delay,
    .ctx = &hi2c3,
};

static const i2c_bus_t tof_bus = {
    .write = i2c_write,
    .write_read = i2c_write_read,
    .delay_ms = i2c_delay,
    .ctx = &hi2c4,
};

/* A sensor reset in the middle of a read can hold SDA low forever; nine
 * clock pulses let it finish its byte and release the bus. */
static void bus_recovery(GPIO_TypeDef *port, uint16_t scl, uint16_t sda)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = scl | sda;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(port, scl | sda, GPIO_PIN_SET);
    HAL_GPIO_Init(port, &g);
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 300; d++) {
        }
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);
        for (volatile int d = 0; d < 300; d++) {
        }
    }
    /* STOP condition: SDA low to high while SCL is high */
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 300; d++) {
    }
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);
}

/* One bus at 400 kHz on its pins, recovered first. */
static bool bus_init(I2C_HandleTypeDef *h, I2C_TypeDef *instance, GPIO_TypeDef *port, uint16_t scl, uint16_t sda,
                     uint8_t alternate)
{
    bus_recovery(port, scl, sda);

    GPIO_InitTypeDef g = {0};
    g.Pin = scl | sda;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = alternate;
    HAL_GPIO_Init(port, &g);

    i2c_timing_t t;
    if (!i2c_timing_fast_mode(HAL_RCC_GetPCLK1Freq(), 400000u, I2C_RISE_NS, I2C_FALL_NS, &t)) {
        return false;
    }
    h->Instance = instance;
    h->Init.Timing = t.timingr;
    h->Init.OwnAddress1 = 0;
    h->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    h->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    h->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    h->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(h) != HAL_OK) {
        return false;
    }
    return HAL_I2CEx_ConfigAnalogFilter(h, I2C_ANALOGFILTER_ENABLE) == HAL_OK;
}

bool bsp_i2c_init(void)
{
    __HAL_RCC_I2C3_CLK_ENABLE();
    return bus_init(&hi2c3, I2C3, IMU_I2C_PORT, IMU_SCL_PIN, IMU_SDA_PIN, IMU_I2C_AF);
}

const i2c_bus_t *bsp_i2c_bus(void)
{
    return &bus;
}

/* HYPOTHESIS: the VL53L4CD breakouts carry their own pull-ups; the rise time
 * of the IMU's bus is kept until the cable is measured. */
bool bsp_tof_i2c_init(void)
{
    __HAL_RCC_I2C4_CLK_ENABLE();
    return bus_init(&hi2c4, I2C4, TOF_I2C_PORT, TOF_SCL_PIN, TOF_SDA_PIN, TOF_I2C_AF);
}

const i2c_bus_t *bsp_tof_bus(void)
{
    return &tof_bus;
}

static int i2c_write(void *ctx, uint8_t addr, const uint8_t *data, size_t len)
{
    I2C_HandleTypeDef *h = ctx;
    return HAL_I2C_Master_Transmit(h, (uint16_t)(addr << 1), (uint8_t *)data, (uint16_t)len, I2C_TIMEOUT_MS) ==
                   HAL_OK
               ? 0
               : -1;
}

static int i2c_write_read(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen)
{
    I2C_HandleTypeDef *h = ctx;
    if (wlen == 1) {
        /* register read with a repeated start */
        return HAL_I2C_Mem_Read(h, (uint16_t)(addr << 1), w[0], I2C_MEMADD_SIZE_8BIT, r, (uint16_t)rlen,
                                I2C_TIMEOUT_MS) == HAL_OK
                   ? 0
                   : -1;
    }
    if (HAL_I2C_Master_Transmit(h, (uint16_t)(addr << 1), (uint8_t *)w, (uint16_t)wlen, I2C_TIMEOUT_MS) != HAL_OK) {
        return -1;
    }
    return HAL_I2C_Master_Receive(h, (uint16_t)(addr << 1), r, (uint16_t)rlen, I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

static void i2c_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    HAL_Delay(ms);
}
