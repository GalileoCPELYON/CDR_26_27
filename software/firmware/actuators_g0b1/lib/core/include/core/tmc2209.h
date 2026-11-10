/*
 * TMC2209 over its single-wire UART (PDN_UART), address 0 (MS1 = MS2 = GND).
 *
 * The board's TX reaches the line through 1 k and its RX reads the line
 * itself: every byte sent comes back as an echo before the driver answers.
 * The echo is checked, which also proves the line.
 *
 * At start, and whenever the driver reports a reset, the configuration is
 * written (UART-set microsteps, StealthChop, currents scaled by the module's
 * potentiometer) and proven by the driver's write counter (IFCNT). Then GSTAT
 * is read every half second: a reset means the configuration is gone (VM
 * lost), drv_err a short or an overheat. online is true only between a
 * proven configuration and the next such report.
 */
#ifndef CORE_TMC2209_H
#define CORE_TMC2209_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core/byte_port.h"

#define TMC_REG_GCONF 0x00u
#define TMC_REG_GSTAT 0x01u
#define TMC_REG_IFCNT 0x02u
#define TMC_REG_IHOLD_IRUN 0x10u
#define TMC_REG_CHOPCONF 0x6Cu

#define TMC_GSTAT_RESET 0x1u
#define TMC_GSTAT_DRV_ERR 0x2u

#define TMC_WRITES 4u

typedef enum {
    TMC_IDLE = 0,     /* waiting for its next transaction */
    TMC_WRITING,      /* expecting the echo of a write */
    TMC_READING,      /* expecting the echo, then the answer of a read */
} tmc_phase_t;

typedef struct {
    const byte_port_t *port;
    bool online;
    bool drv_err;
    tmc_phase_t phase;
    uint8_t step;           /* configuration sequence, 0 when not configuring */
    uint8_t sent[8];
    uint8_t sent_len;
    uint8_t rx[12];
    uint8_t rx_len;
    uint8_t expect_len;
    uint32_t deadline_ms;
    uint32_t next_ms;
    uint8_t ifcnt;
    uint8_t read_reg;
    uint32_t value;         /* of the last read */
    uint32_t failures;      /* transactions without a valid answer */
} tmc2209_t;

uint8_t tmc2209_crc(const uint8_t *data, size_t len);
/* Write datagram of reg = value, 8 bytes. */
void tmc2209_write_datagram(uint8_t reg, uint32_t value, uint8_t out[8]);
/* Read request of reg, 4 bytes. */
void tmc2209_read_datagram(uint8_t reg, uint8_t out[4]);

/* The register values the board writes, in order. */
uint32_t tmc2209_config_value(unsigned index, uint8_t *reg);

void tmc2209_init(tmc2209_t *t, const byte_port_t *port);
void tmc2209_on_byte(tmc2209_t *t, uint8_t byte);
void tmc2209_tick(tmc2209_t *t, uint32_t now_ms);

#endif
