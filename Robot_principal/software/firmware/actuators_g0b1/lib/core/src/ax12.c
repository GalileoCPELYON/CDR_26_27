#include "core/ax12.h"

#include <string.h>

#define TIMEOUT_MS 3u
#define OFFLINE_AFTER 3u

uint8_t ax12_checksum(const uint8_t *packet_from_id, size_t len)
{
    unsigned sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += packet_from_id[i];
    }
    return (uint8_t)~sum;
}

size_t ax12_packet(uint8_t id, uint8_t instruction, const uint8_t *params, size_t count, uint8_t *out)
{
    out[0] = 0xFF;
    out[1] = 0xFF;
    out[2] = id;
    out[3] = (uint8_t)(count + 2u);
    out[4] = instruction;
    for (size_t i = 0; i < count; i++) {
        out[5 + i] = params[i];
    }
    out[5 + count] = ax12_checksum(&out[2], count + 3u);
    return count + 6u;
}

void ax12_init(ax12_t *a, const byte_port_t *port, uint8_t id, uint16_t speed)
{
    memset(a, 0, sizeof *a);
    a->port = port;
    a->id = id;
    a->speed = speed;
}

void ax12_set_goal(ax12_t *a, uint16_t ticks)
{
    a->goal = ticks;
    a->goal_pending = true;
}

void ax12_hold(ax12_t *a)
{
    if (a->torque && a->known) {
        ax12_set_goal(a, a->position);
    }
}

static void transmit(ax12_t *a, ax12_request_t request, uint8_t instruction, const uint8_t *params, size_t count,
                     uint32_t now)
{
    uint8_t packet[AX12_PACKET_MAX];
    const size_t n = ax12_packet(a->id, instruction, params, count, packet);
    a->request = request;
    a->rx_len = 0;
    a->deadline_ms = now + TIMEOUT_MS;
    if (a->port != NULL) {
        a->port->write(a->port->ctx, packet, n);
    }
}

void ax12_on_byte(ax12_t *a, uint8_t byte)
{
    if (a->request == AX12_REQ_NONE || a->rx_len >= sizeof a->rx) {
        return;
    }
    /* Resynchronise on the FF FF header. */
    if (a->rx_len < 2 && byte != 0xFF) {
        a->rx_len = 0;
        return;
    }
    a->rx[a->rx_len++] = byte;
}

/* Returns whether a complete, valid status of this servo is in rx. */
static bool status_complete(const ax12_t *a, bool *valid)
{
    if (a->rx_len < 4) {
        return false;
    }
    const uint8_t len = a->rx[3];
    if (len < 2 || (size_t)len + 4u > sizeof a->rx) {
        *valid = false;
        return true;
    }
    if (a->rx_len < (uint8_t)(len + 4u)) {
        return false;
    }
    *valid = a->rx[2] == a->id && a->rx[len + 3u] == ax12_checksum(&a->rx[2], (size_t)len + 1u);
    return true;
}

static void finished(ax12_t *a, bool valid, uint32_t now)
{
    const ax12_request_t request = a->request;
    a->request = AX12_REQ_NONE;
    a->next_ms = now + AX12_PERIOD_MS;
    if (!valid) {
        a->failures++;
        if (++a->misses >= OFFLINE_AFTER) {
            a->online = false;
            a->misses = OFFLINE_AFTER;
        }
        a->next_ms = now + 1u;
        return;
    }
    a->misses = 0;
    a->online = true;
    a->error = a->rx[4];
    switch (request) {
    case AX12_REQ_TORQUE:
        a->torque = true;
        a->next_ms = now + 1u; /* the set-point at once */
        break;
    case AX12_REQ_GOAL:
        a->goal_pending = false;
        a->next_ms = now + 1u; /* read where it is right after */
        break;
    case AX12_REQ_POSITION:
        if (a->rx[3] == 4u) {
            a->position = (uint16_t)(a->rx[5] | a->rx[6] << 8);
            if (!a->known && !a->torque) {
                a->goal = a->position; /* limp: it holds nothing, where it stands */
            }
            a->known = true;
        }
        break;
    case AX12_REQ_NONE:
        break;
    }
}

void ax12_tick(ax12_t *a, uint32_t now_ms)
{
    if (a->request != AX12_REQ_NONE) {
        bool valid = false;
        if (status_complete(a, &valid)) {
            finished(a, valid, now_ms);
        } else if ((int32_t)(now_ms - a->deadline_ms) >= 0) {
            finished(a, false, now_ms);
        }
        return;
    }
    if ((int32_t)(now_ms - a->next_ms) < 0) {
        return;
    }
    if (a->goal_pending && !a->torque) {
        const uint8_t p[] = {AX12_ADDR_TORQUE_ENABLE, 1u};
        transmit(a, AX12_REQ_TORQUE, AX12_INSTR_WRITE, p, sizeof p, now_ms);
    } else if (a->goal_pending) {
        const uint8_t p[] = {AX12_ADDR_GOAL_POSITION, (uint8_t)a->goal, (uint8_t)(a->goal >> 8), (uint8_t)a->speed,
                             (uint8_t)(a->speed >> 8)};
        transmit(a, AX12_REQ_GOAL, AX12_INSTR_WRITE, p, sizeof p, now_ms);
    } else {
        const uint8_t p[] = {AX12_ADDR_PRESENT_POSITION, 2u};
        transmit(a, AX12_REQ_POSITION, AX12_INSTR_READ, p, sizeof p, now_ms);
    }
}
