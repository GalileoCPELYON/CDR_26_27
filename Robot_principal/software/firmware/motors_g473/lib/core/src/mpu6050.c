#include "core/mpu6050.h"

#include <float.h>
#include <stddef.h>

#define RESET_BIT 0x80u
#define CLKSEL_PLL_GYRO_X 0x01u
#define DLPF_98HZ 0x02u
#define GYRO_FS_500DPS 0x08u
#define ACCEL_FS_4G 0x08u
#define INT_DATA_RDY_EN 0x01u
#define RESET_DELAY_MS 100u
#define WAKE_DELAY_MS 10u

static int write_reg(const mpu6050_t *dev, uint8_t reg, uint8_t value)
{
    const uint8_t buf[2] = {reg, value};
    return dev->bus->write(dev->bus->ctx, dev->addr, buf, sizeof buf);
}

static int read_regs(const mpu6050_t *dev, uint8_t reg, uint8_t *out, size_t len)
{
    return dev->bus->write_read(dev->bus->ctx, dev->addr, &reg, 1, out, len);
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

void mpu6050_bind(mpu6050_t *dev, const i2c_bus_t *bus, uint8_t addr)
{
    dev->bus = bus;
    dev->addr = addr;
    dev->who_am_i = 0;
    dev->ready = false;
    for (int i = 0; i < 3; i++) {
        dev->gyro_bias_dps[i] = 0.0f;
    }
}

mpu6050_status_t mpu6050_init(mpu6050_t *dev)
{
    dev->ready = false;
    if (write_reg(dev, MPU6050_REG_PWR_MGMT_1, RESET_BIT) != 0) {
        return MPU6050_ERR_BUS;
    }
    dev->bus->delay_ms(dev->bus->ctx, RESET_DELAY_MS);

    uint8_t id = 0;
    if (read_regs(dev, MPU6050_REG_WHO_AM_I, &id, 1) != 0) {
        return MPU6050_ERR_BUS;
    }
    dev->who_am_i = id;
    if (id != MPU6050_WHO_AM_I_VALUE) {
        return MPU6050_ERR_WHO_AM_I;
    }

    static const uint8_t config[][2] = {
        {MPU6050_REG_PWR_MGMT_1, CLKSEL_PLL_GYRO_X},
        {MPU6050_REG_CONFIG, DLPF_98HZ},
        {MPU6050_REG_SMPLRT_DIV, 0x00u}, /* 1 kHz with the DLPF enabled */
        {MPU6050_REG_GYRO_CONFIG, GYRO_FS_500DPS},
        {MPU6050_REG_ACCEL_CONFIG, ACCEL_FS_4G},
        {MPU6050_REG_INT_PIN_CFG, 0x00u}, /* active high, push-pull, pulse */
        {MPU6050_REG_INT_ENABLE, INT_DATA_RDY_EN},
    };
    for (size_t i = 0; i < sizeof config / sizeof config[0]; i++) {
        if (write_reg(dev, config[i][0], config[i][1]) != 0) {
            return MPU6050_ERR_BUS;
        }
        if (i == 0) {
            dev->bus->delay_ms(dev->bus->ctx, WAKE_DELAY_MS);
        }
    }

    /* Read back the range registers: a write that was not applied would
     * silently scale every measurement. */
    uint8_t check[2];
    if (read_regs(dev, MPU6050_REG_GYRO_CONFIG, check, 2) != 0) {
        return MPU6050_ERR_BUS;
    }
    if (check[0] != GYRO_FS_500DPS || check[1] != ACCEL_FS_4G) {
        return MPU6050_ERR_BUS;
    }
    dev->ready = true;
    return MPU6050_OK;
}

void mpu6050_convert(const uint8_t raw[14], mpu6050_sample_t *out)
{
    for (int i = 0; i < 3; i++) {
        out->accel_g[i] = (float)be16(&raw[2 * i]) / MPU6050_ACCEL_LSB_PER_G;
        out->gyro_dps[i] = (float)be16(&raw[8 + 2 * i]) / MPU6050_GYRO_LSB_PER_DPS;
    }
    out->temp_c = (float)be16(&raw[6]) / 340.0f + 36.53f;
}

mpu6050_status_t mpu6050_read(mpu6050_t *dev, mpu6050_sample_t *out)
{
    if (!dev->ready) {
        return MPU6050_ERR_NOT_READY;
    }
    uint8_t raw[14];
    if (read_regs(dev, MPU6050_REG_ACCEL_XOUT_H, raw, sizeof raw) != 0) {
        return MPU6050_ERR_BUS;
    }
    mpu6050_convert(raw, out);
    for (int i = 0; i < 3; i++) {
        out->gyro_dps[i] -= dev->gyro_bias_dps[i];
    }
    return MPU6050_OK;
}

mpu6050_status_t mpu6050_calibrate_gyro(mpu6050_t *dev, uint32_t n, uint32_t period_ms,
                                        float max_spread_dps)
{
    if (!dev->ready || n == 0) {
        return MPU6050_ERR_NOT_READY;
    }
    float saved[3];
    float sum[3] = {0};
    float lo[3] = {FLT_MAX, FLT_MAX, FLT_MAX};
    float hi[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    for (int i = 0; i < 3; i++) {
        saved[i] = dev->gyro_bias_dps[i];
        dev->gyro_bias_dps[i] = 0.0f;
    }
    for (uint32_t k = 0; k < n; k++) {
        mpu6050_sample_t s;
        mpu6050_status_t st = mpu6050_read(dev, &s);
        if (st != MPU6050_OK) {
            for (int i = 0; i < 3; i++) {
                dev->gyro_bias_dps[i] = saved[i];
            }
            return st;
        }
        for (int i = 0; i < 3; i++) {
            sum[i] += s.gyro_dps[i];
            lo[i] = s.gyro_dps[i] < lo[i] ? s.gyro_dps[i] : lo[i];
            hi[i] = s.gyro_dps[i] > hi[i] ? s.gyro_dps[i] : hi[i];
        }
        dev->bus->delay_ms(dev->bus->ctx, period_ms);
    }
    for (int i = 0; i < 3; i++) {
        if (hi[i] - lo[i] > max_spread_dps) {
            for (int j = 0; j < 3; j++) {
                dev->gyro_bias_dps[j] = saved[j];
            }
            return MPU6050_ERR_MOVING;
        }
    }
    for (int i = 0; i < 3; i++) {
        dev->gyro_bias_dps[i] = sum[i] / (float)n;
    }
    return MPU6050_OK;
}
