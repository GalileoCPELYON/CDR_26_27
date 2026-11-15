/*
 * Dynamixel AX-12A over its half-duplex TTL bus, protocol 1.0.
 *
 * The board's half-duplex USART does not hear itself (the receiver is off
 * while it transmits, bsp_uart), so only status packets come back. One
 * transaction at a time, each awaited or timed out: a pending set-point is
 * written first (torque on with the first one), otherwise the position is
 * read, every AX12_PERIOD_MS. Three transactions in a row without a valid
 * status mark the servo offline; it is tried again all the same.
 */
#ifndef CORE_AX12_H
#define CORE_AX12_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core/byte_port.h"

#define AX12_INSTR_PING 0x01u
#define AX12_INSTR_READ 0x02u
#define AX12_INSTR_WRITE 0x03u
#define AX12_ADDR_TORQUE_ENABLE 24u
#define AX12_ADDR_GOAL_POSITION 30u
#define AX12_ADDR_PRESENT_POSITION 36u

#define AX12_ERR_VOLTAGE 0x01u
#define AX12_ERR_OVERHEATING 0x04u
#define AX12_ERR_OVERLOAD 0x20u

#define AX12_PERIOD_MS 20u
#define AX12_PACKET_MAX 16u

typedef enum {
    AX12_REQ_NONE = 0,
    AX12_REQ_TORQUE,
    AX12_REQ_GOAL,
    AX12_REQ_POSITION,
} ax12_request_t;

typedef struct {
    const byte_port_t *port;
    uint8_t id;
    bool online;
    bool torque;              /* torque enabled, by the first set-point */
    bool known;               /* a position was read at least once */
    uint16_t position;        /* ticks, last read */
    uint16_t goal;            /* ticks, the set-point held */
    uint16_t speed;           /* moving speed units */
    bool goal_pending;        /* to write */
    uint8_t error;            /* of the last status */
    ax12_request_t request;
    uint8_t rx[AX12_PACKET_MAX];
    uint8_t rx_len;
    uint32_t deadline_ms;
    uint32_t next_ms;
    uint8_t misses;
    uint32_t failures;
} ax12_t;

/* Builds an instruction packet; returns its length. */
size_t ax12_packet(uint8_t id, uint8_t instruction, const uint8_t *params, size_t count, uint8_t *out);
uint8_t ax12_checksum(const uint8_t *packet_from_id, size_t len);

void ax12_init(ax12_t *a, const byte_port_t *port, uint8_t id, uint16_t speed);
/* A new set-point, written at the next turn (torque on with the first). */
void ax12_set_goal(ax12_t *a, uint16_t ticks);
/* Hold where it was last read: the set-point becomes the position. */
void ax12_hold(ax12_t *a);
void ax12_on_byte(ax12_t *a, uint8_t byte);
void ax12_tick(ax12_t *a, uint32_t now_ms);

#endif
