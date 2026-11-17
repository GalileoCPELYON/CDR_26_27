#include <gtest/gtest.h>

#include "fake_mpu6050.h"

extern "C" {
#include "core/mpu6050.h"
}

TEST(Mpu6050, InitConfiguresRangesFilterAndInterrupt)
{
    FakeMpu6050 fake;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    ASSERT_EQ(mpu6050_init(&dev), MPU6050_OK);
    EXPECT_TRUE(dev.ready);
    EXPECT_EQ(fake.reg(MPU6050_REG_PWR_MGMT_1), 0x01);  // awake, PLL on gyro X
    EXPECT_EQ(fake.reg(MPU6050_REG_GYRO_CONFIG), 0x08);
    EXPECT_EQ(fake.reg(MPU6050_REG_ACCEL_CONFIG), 0x08);
    EXPECT_EQ(fake.reg(MPU6050_REG_CONFIG), 0x02);
    EXPECT_EQ(fake.reg(MPU6050_REG_INT_ENABLE), 0x01);
    EXPECT_GE(fake.delayed_ms(), 100u) << "reset needs 100 ms";
    ASSERT_FALSE(fake.writes().empty());
    EXPECT_EQ(fake.writes().front(), std::make_pair(uint8_t{0x6B}, uint8_t{0x80}));
}

TEST(Mpu6050, AbsentSensorReportsBusError)
{
    FakeMpu6050 fake;
    fake.absent = true;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    EXPECT_EQ(mpu6050_init(&dev), MPU6050_ERR_BUS);
    EXPECT_FALSE(dev.ready);
}

TEST(Mpu6050, WrongAddressIsABusError)
{
    // AD0 left high (PB4 not driven) moves the sensor to 0x69.
    FakeMpu6050 fake(0x69);
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    EXPECT_EQ(mpu6050_init(&dev), MPU6050_ERR_BUS);
}

TEST(Mpu6050, CloneIdentityIsReported)
{
    FakeMpu6050 fake;
    fake.who_am_i = 0x72;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    EXPECT_EQ(mpu6050_init(&dev), MPU6050_ERR_WHO_AM_I);
    EXPECT_EQ(dev.who_am_i, 0x72);
}

TEST(Mpu6050, RangeWriteNotAppliedIsDetected)
{
    FakeMpu6050 fake;
    fake.ignore_range_writes = true;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    EXPECT_EQ(mpu6050_init(&dev), MPU6050_ERR_BUS);
}

TEST(Mpu6050, ReadConvertsUnits)
{
    FakeMpu6050 fake;
    fake.accel_g = {0.5, -0.25, 1.0};
    fake.gyro_dps = {10.0, -100.0, 250.0};
    fake.temp_c = 31.0;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    ASSERT_EQ(mpu6050_init(&dev), MPU6050_OK);
    mpu6050_sample_t s;
    ASSERT_EQ(mpu6050_read(&dev, &s), MPU6050_OK);
    EXPECT_NEAR(s.accel_g[0], 0.5, 1e-3);
    EXPECT_NEAR(s.accel_g[1], -0.25, 1e-3);
    EXPECT_NEAR(s.accel_g[2], 1.0, 1e-3);
    EXPECT_NEAR(s.gyro_dps[0], 10.0, 0.02);
    EXPECT_NEAR(s.gyro_dps[1], -100.0, 0.02);
    EXPECT_NEAR(s.gyro_dps[2], 250.0, 0.02);
    EXPECT_NEAR(s.temp_c, 31.0, 0.01);
}

TEST(Mpu6050, ConvertSaturatesAtFullScale)
{
    const uint8_t raw[14] = {0x7F, 0xFF, 0x80, 0x00, 0, 0, 0, 0, 0x7F, 0xFF, 0x80, 0x00, 0, 0};
    mpu6050_sample_t s;
    mpu6050_convert(raw, &s);
    EXPECT_NEAR(s.accel_g[0], 4.0, 1e-3);
    EXPECT_NEAR(s.accel_g[1], -4.0, 1e-3);
    EXPECT_NEAR(s.gyro_dps[0], 500.2, 0.1);
    EXPECT_NEAR(s.gyro_dps[1], -500.3, 0.1);
}

TEST(Mpu6050, ReadBeforeInitIsRefused)
{
    FakeMpu6050 fake;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    mpu6050_sample_t s;
    EXPECT_EQ(mpu6050_read(&dev, &s), MPU6050_ERR_NOT_READY);
}

TEST(Mpu6050, GyroBiasCalibratedAtRestAndSubtracted)
{
    FakeMpu6050 fake;
    fake.gyro_dps = {0.3, -1.2, 0.8};
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    ASSERT_EQ(mpu6050_init(&dev), MPU6050_OK);
    ASSERT_EQ(mpu6050_calibrate_gyro(&dev, 50, 2, 0.5f), MPU6050_OK);
    EXPECT_NEAR(dev.gyro_bias_dps[2], 0.8, 0.02);
    mpu6050_sample_t s;
    ASSERT_EQ(mpu6050_read(&dev, &s), MPU6050_OK);
    EXPECT_NEAR(s.gyro_dps[0], 0.0, 0.02);
    EXPECT_NEAR(s.gyro_dps[1], 0.0, 0.02);
    EXPECT_NEAR(s.gyro_dps[2], 0.0, 0.02);
}

TEST(Mpu6050, CalibrationFailureKeepsThePreviousBias)
{
    FakeMpu6050 fake;
    fake.gyro_dps = {0, 0, 0.5};
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    ASSERT_EQ(mpu6050_init(&dev), MPU6050_OK);
    ASSERT_EQ(mpu6050_calibrate_gyro(&dev, 20, 1, 0.5f), MPU6050_OK);
    fake.fail_reads_after = static_cast<int>(fake.reads()) + 5;
    EXPECT_EQ(mpu6050_calibrate_gyro(&dev, 20, 1, 0.5f), MPU6050_ERR_BUS);
    EXPECT_NEAR(dev.gyro_bias_dps[2], 0.5, 0.02);
}

TEST(Mpu6050, CalibrationRejectsMotion)
{
    // A bias of 600 dps is outside the +/-500 dps range: the reading
    // saturates differently per axis; simulate motion by a moving rate.
    FakeMpu6050 fake;
    mpu6050_t dev;
    mpu6050_bind(&dev, fake.bus(), MPU6050_ADDR_AD0_LOW);
    ASSERT_EQ(mpu6050_init(&dev), MPU6050_OK);
    struct Ctx {
        FakeMpu6050 *f;
        int n;
    } ctx{&fake, 0};
    i2c_bus_t moving = *fake.bus();
    static Ctx *s_ctx;
    s_ctx = &ctx;
    moving.delay_ms = [](void *, uint32_t) {
        s_ctx->n++;
        s_ctx->f->gyro_dps[2] = (s_ctx->n % 2) ? 5.0 : -5.0;
    };
    dev.bus = &moving;
    EXPECT_EQ(mpu6050_calibrate_gyro(&dev, 20, 1, 1.0f), MPU6050_ERR_MOVING);
    EXPECT_FLOAT_EQ(dev.gyro_bias_dps[2], 0.0f);
}
