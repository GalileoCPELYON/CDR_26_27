/*
 * Self-test of the actuator board. Unlike the motor board's, nothing here
 * blocks: the clock and the robot bus are checked at boot, every other item
 * as the board runs (supplies every 100 ms, the driver when it is
 * configured, the switch at each homing, the servo at each transaction).
 * The order is the catalogue's (actuators_health).
 */
#ifndef CORE_SELFTEST_H
#define CORE_SELFTEST_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    ST_CLOCK_HSE = 0,  /* 8 MHz crystal started, PLL at 64 MHz */
    ST_VDDA,           /* VDDA from VREFINT within 3.3 V +/- 5 % */
    ST_VBAT,           /* +BATT present and in range (or absent on the probe) */
    ST_V12,            /* the 12 V of the pumps, valves and AX-12 */
    ST_CAN_SYS_LOOP,   /* FDCAN1 internal loopback */
    ST_LIFT_DRIVER,    /* TMC2209 configured over its UART */
    ST_LIFT_SWITCH,    /* bottom switch released and pressed by a homing */
    ST_PLATE_SERVO,    /* AX-12A answers, without alarm */
    ST_COUNT
} selftest_item_t;

typedef enum {
    ST_NOT_RUN = 0,
    ST_PASS,
    ST_WARN,
    ST_FAIL,
    ST_SKIP,
} selftest_verdict_t;

typedef struct {
    selftest_verdict_t verdict[ST_COUNT];
} selftest_t;

void selftest_init(selftest_t *st);
void selftest_set(selftest_t *st, selftest_item_t item, selftest_verdict_t v);
const char *selftest_item_name(selftest_item_t item);
const char *selftest_verdict_name(selftest_verdict_t v);
/* Bit i set when item i has that verdict. */
uint32_t selftest_mask(const selftest_t *st, selftest_verdict_t v);
size_t selftest_format(const selftest_t *st, char *buf, size_t size);

#endif
