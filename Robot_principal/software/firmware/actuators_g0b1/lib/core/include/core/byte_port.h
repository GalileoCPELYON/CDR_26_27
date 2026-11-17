/*
 * A serial line seen from the logic: bytes go out through write, received
 * bytes come back through the board's callbacks (app_on_tmc_byte,
 * app_on_ax12_byte). The host tests replace it with fake devices.
 */
#ifndef CORE_BYTE_PORT_H
#define CORE_BYTE_PORT_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    /* Queue bytes for transmission, without blocking. */
    void (*write)(void *ctx, const uint8_t *data, size_t len);
    void *ctx;
} byte_port_t;

#endif
