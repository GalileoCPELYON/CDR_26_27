/*
 * Classic CAN frame and a transmit port, shared by the hardware layer and the
 * pure logic. The logic never touches FDCAN registers: it builds frames and
 * hands them to a port, which lets host tests replace the bus with a fake.
 */
#ifndef COMMON_CAN_FRAME_H
#define COMMON_CAN_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_MAX_DLC 8u

typedef struct {
    uint32_t id;      /* 11-bit standard identifier */
    uint8_t len;      /* 0..8 */
    uint8_t data[CAN_MAX_DLC];
} can_frame_t;

typedef struct {
    /* Queue one frame; returns 0 on success, a negative value if the
     * hardware FIFO is full or the bus is off. */
    int (*send)(void *ctx, const can_frame_t *frame);
    void *ctx;
} can_port_t;

static inline int can_port_send(const can_port_t *port, const can_frame_t *frame)
{
    return port->send(port->ctx, frame);
}

#endif
