/*
 * VL53L4CD time-of-flight sensor (ADR-066): the subset of ST's ultra lite
 * driver the gripper needs, on an i2c_bus_t, so that it runs on the board
 * and against a register model on the PC.
 *
 * Ported from STMicroelectronics' VL53L4CD ULD (stm32duino/VL53L4CD,
 * COPYRIGHT(c) 2021 STMicroelectronics, BSD 3-Clause, see vl53l4cd.c): the
 * default configuration, the register map and the sequences are theirs.
 *
 * Registers have 16-bit addresses and big-endian values. Every sensor
 * answers at 0x29 out of its shutdown: one is brought up at a time and moved
 * to its own address before the next.
 */
#ifndef CORE_VL53L4CD_H
#define CORE_VL53L4CD_H

#include <stdbool.h>
#include <stdint.h>

#include "core/i2c_bus.h"

#define VL53L4CD_DEFAULT_ADDR 0x29u
#define VL53L4CD_MODEL_ID 0xEBAAu
/* Range status of a valid measurement, once mapped as ST's driver does. */
#define VL53L4CD_RANGE_VALID 0u

typedef enum {
    VL53L4CD_OK = 0,
    VL53L4CD_ERR_BUS,
    VL53L4CD_ERR_ID,
    VL53L4CD_ERR_TIMEOUT,
    VL53L4CD_ERR_ARG,
} vl53l4cd_status_t;

typedef struct {
    const i2c_bus_t *bus;
    uint8_t addr;              /* 7-bit */
    uint8_t ready_level;       /* GPIO_TIO_HV_STATUS bit 0 when a result waits */
} vl53l4cd_t;

typedef struct {
    uint8_t range_status;      /* VL53L4CD_RANGE_VALID, or why not */
    uint16_t distance_mm;
} vl53l4cd_result_t;

/* A sensor just out of its shutdown, at the default address. */
void vl53l4cd_bind(vl53l4cd_t *s, const i2c_bus_t *bus);

/* Move it to addr (7-bit); it keeps it until its next shutdown. */
vl53l4cd_status_t vl53l4cd_set_address(vl53l4cd_t *s, uint8_t addr);

/* Wait for its boot, check its model, load ST's default configuration, run
 * the VHV calibration, set the timing budget (10..200 ms, continuous mode)
 * and start ranging. Blocking: up to about 2 s on a silent sensor. */
vl53l4cd_status_t vl53l4cd_init(vl53l4cd_t *s, uint32_t timing_budget_ms);

/* Without waiting: 1 when a fresh result was read (its interrupt cleared),
 * 0 when none is ready yet, -1 on a bus error. */
int vl53l4cd_poll(vl53l4cd_t *s, vl53l4cd_result_t *result);

#endif
