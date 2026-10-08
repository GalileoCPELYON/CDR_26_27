#include "bsp/board.h"
#include "bsp/bsp.h"
#include "core/i2c_timing.h"

#define I2C_TIMEOUT_MS 5u
/* GY-521: 4.7 k pull-ups on the module, short cable on J14. */
#define I2C_RISE_NS 300u
#define I2C_FALL_NS 30u

static I2C_HandleTypeDef hi2c3;

static int i2c_write(void *ctx, uint8_t addr, const uint8_t *data, size_t len);
static int i2c_write_read(void *ctx, uint8_t addr, const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen);
static void i2c_delay(void *ctx, uint32_t ms);

static const i2c_bus_t bus = {
    .write = i2c_write,
    .write_read = i2c_write_read,
    .delay_ms = i2c_delay,
    .ctx = &hi2c3,
};

/* A sensor reset in the middle of a read can hold SDA low forever; nine
 * clock pulses let it finish its byte and release the bus. */
static void bus_recovery(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_SCL_PIN | IMU_SDA_PIN;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_SCL_PIN | IMU_SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_Init(IMU_I2C_PORT, &g);
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_SCL_PIN, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 300; d++) {
        }
        HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_SCL_PIN, GPIO_PIN_SET);
        for (volatile int d = 0; d < 300; d++) {
        }
    }
    /* STOP condition: SDA low to high while SCL is high */
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_SDA_PIN, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 300; d++) {
    }
    HAL_GPIO_WritePin(IMU_I2C_PORT, IMU_SDA_PIN, GPIO_PIN_SET);
}

bool bsp_i2c_init(void)
{
    __HAL_RCC_I2C3_CLK_ENABLE();
    bus_recovery();

    GPIO_InitTypeDef g = {0};
    g.Pin = IMU_SCL_PIN | IMU_SDA_PIN;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = IMU_I2C_AF;
    HAL_GPIO_Init(IMU_I2C_PORT, &g);

    i2c_timing_t t;
    if (!i2c_timing_fast_mode(HAL_RCC_GetPCLK1Freq(), 400000u, I2C_RISE_NS, I2C_FALL_NS, &t)) {
        return false;
    }
    hi2c3.Instance = I2C3;
    hi2c3.Init.Timing = t.timingr;
    hi2c3.Init.OwnAddress1 = 0;
    hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c3) != HAL_OK) {
        return false;
    }
    return HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) == HAL_OK;
}

const i2c_bus_t *bsp_i2c_bus(void)
{
    return &bus;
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
