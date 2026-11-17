/*
 * Blocking I2C master interface. The hardware layer implements it on I2C3;
 * host tests implement it with a register model of the sensor.
 */
#ifndef CORE_I2C_BUS_H
#define CORE_I2C_BUS_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    /* All functions return 0 on success and a negative value on NACK,
     * arbitration loss or timeout. Addresses are 7-bit. */
    int (*write)(void *ctx, uint8_t addr, const uint8_t *data, size_t len);
    int (*write_read)(void *ctx, uint8_t addr, const uint8_t *wdata, size_t wlen,
                      uint8_t *rdata, size_t rlen);
    void (*delay_ms)(void *ctx, uint32_t ms);
    void *ctx;
} i2c_bus_t;

#endif
