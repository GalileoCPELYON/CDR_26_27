/*
 * Power-on self-test record of the board: every check stores a verdict and a
 * short measured detail, printed on USART1 and summarised on the CAN
 * diagnostic frame and the status LED.
 */
#ifndef CORE_SELFTEST_H
#define CORE_SELFTEST_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    ST_CLOCK_HSE = 0,  /* 8 MHz crystal started, PLL at 170 MHz */
    ST_VDDA,           /* VDDA from VREFINT within 3.3 V +/- 5 % */
    ST_VBAT,           /* +BATT present and in range (or absent on USB) */
    ST_IMU_ID,         /* MPU6050 answers WHO_AM_I = 0x68 */
    ST_IMU_DATA,       /* 1 g at rest along the yaw axis: module flat, right way up */
    ST_IMU_GYRO_BIAS,  /* gyro bias calibrated at rest */
    ST_ENC_LEFT,       /* counter alive (no index required at power-on) */
    ST_ENC_RIGHT,
    ST_CAN_MOT_LOOP,   /* FDCAN2 internal loopback */
    ST_CAN_SYS_LOOP,   /* FDCAN3 internal loopback */
    ST_MKS_LEFT,       /* SERVO42D answers on the private bus */
    ST_MKS_RIGHT,
    ST_DOCK_SWITCHES,  /* rear limit switches released, and pressed at a contact */
    ST_TOF,            /* the gripper's three VL53L4CD up at their addresses */
    ST_COUNT
} selftest_item_t;

typedef enum {
    ST_NOT_RUN = 0,
    ST_PASS,
    ST_WARN,  /* usable but out of the expected range */
    ST_FAIL,
    ST_SKIP,  /* not applicable (e.g. motors unpowered on USB) */
} selftest_verdict_t;

typedef struct {
    selftest_verdict_t verdict[ST_COUNT];
    char detail[ST_COUNT][24];
} selftest_t;

void selftest_init(selftest_t *st);
void selftest_set(selftest_t *st, selftest_item_t item, selftest_verdict_t v, const char *fmt, ...);
const char *selftest_item_name(selftest_item_t item);
const char *selftest_verdict_name(selftest_verdict_t v);

/* Bit i set when item i failed. */
uint32_t selftest_fail_mask(const selftest_t *st);
uint32_t selftest_warn_mask(const selftest_t *st);

/* Index + 1 of the first failed item (blink count on the LED), 0 if none. */
unsigned selftest_first_failure(const selftest_t *st);

/* One line per item: "IMU_ID      PASS  who=0x68". Returns bytes written. */
size_t selftest_format(const selftest_t *st, char *buf, size_t size);

#endif
