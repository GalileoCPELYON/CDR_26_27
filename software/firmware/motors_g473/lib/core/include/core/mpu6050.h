/*
 * MPU6050 (GY-521 module on J14) over an abstract I2C bus.
 *
 * Configuration used by the board: gyro +/-500 dps (65.5 LSB/dps), accel
 * +/-4 g (8192 LSB/g), DLPF 98 Hz, 1 kHz internal sample rate, data-ready
 * interrupt on INT (PB5). AD0 is driven by PB4: low selects address 0x68.
 */
#ifndef CORE_MPU6050_H
#define CORE_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#include "core/i2c_bus.h"

#define MPU6050_ADDR_AD0_LOW 0x68u
#define MPU6050_ADDR_AD0_HIGH 0x69u

#define MPU6050_REG_SMPLRT_DIV 0x19u
#define MPU6050_REG_CONFIG 0x1Au
#define MPU6050_REG_GYRO_CONFIG 0x1Bu
#define MPU6050_REG_ACCEL_CONFIG 0x1Cu
#define MPU6050_REG_INT_PIN_CFG 0x37u
#define MPU6050_REG_INT_ENABLE 0x38u
#define MPU6050_REG_INT_STATUS 0x3Au
#define MPU6050_REG_ACCEL_XOUT_H 0x3Bu
#define MPU6050_REG_PWR_MGMT_1 0x6Bu
#define MPU6050_REG_WHO_AM_I 0x75u

#define MPU6050_WHO_AM_I_VALUE 0x68u
#define MPU6050_GYRO_LSB_PER_DPS 65.5f
#define MPU6050_ACCEL_LSB_PER_G 8192.0f

typedef enum {
    MPU6050_OK = 0,
    MPU6050_ERR_BUS = -1,      /* no acknowledge or bus timeout */
    MPU6050_ERR_WHO_AM_I = -2, /* answered with an unexpected identity */
    MPU6050_ERR_NOT_READY = -3,
    MPU6050_ERR_MOVING = -4,   /* bias calibration saw motion */
} mpu6050_status_t;

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float temp_c;
} mpu6050_sample_t;

typedef struct {
    const i2c_bus_t *bus;
    uint8_t addr;
    uint8_t who_am_i;      /* last identity read, for the bring-up report */
    bool ready;
    float gyro_bias_dps[3];
} mpu6050_t;

void mpu6050_bind(mpu6050_t *dev, const i2c_bus_t *bus, uint8_t addr);

/* Reset, identify and configure. */
mpu6050_status_t mpu6050_init(mpu6050_t *dev);

/* Burst-read the 14 measurement bytes and convert them; the gyro bias
 * estimated by mpu6050_calibrate_gyro is subtracted. */
mpu6050_status_t mpu6050_read(mpu6050_t *dev, mpu6050_sample_t *out);

/* Average n samples spaced by period_ms with the robot at rest. Fails with
 * MPU6050_ERR_MOVING if any axis spreads more than max_spread_dps. */
mpu6050_status_t mpu6050_calibrate_gyro(mpu6050_t *dev, uint32_t n, uint32_t period_ms,
                                        float max_spread_dps);

/* Pure conversion of a raw 14-byte block, exposed for tests. */
void mpu6050_convert(const uint8_t raw[14], mpu6050_sample_t *out);

#endif
