/*
 * Single-producer single-consumer ring of fixed-size items, safe between one
 * interrupt (producer) and the main loop (consumer) on a Cortex-M without
 * disabling interrupts: each index is written by one side only.
 */
#ifndef COMMON_RING_H
#define COMMON_RING_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint8_t *buf;
    uint16_t item_size;
    uint16_t capacity; /* power of two */
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t overruns;
} ring_t;

static inline bool ring_push(ring_t *r, const void *item)
{
    const uint16_t h = r->head;
    if ((uint16_t)(h - r->tail) >= r->capacity) {
        r->overruns++;
        return false;
    }
    memcpy(&r->buf[(h & (r->capacity - 1u)) * r->item_size], item, r->item_size);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    r->head = (uint16_t)(h + 1u);
    return true;
}

static inline bool ring_pop(ring_t *r, void *item)
{
    const uint16_t t = r->tail;
    if (t == r->head) {
        return false;
    }
    memcpy(item, &r->buf[(t & (r->capacity - 1u)) * r->item_size], r->item_size);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    r->tail = (uint16_t)(t + 1u);
    return true;
}

#define RING_DEFINE(name, type, cap)                                                     \
    static uint8_t name##_storage[(cap) * sizeof(type)];                                  \
    static ring_t name = {name##_storage, (uint16_t)sizeof(type), (uint16_t)(cap), 0, 0, 0}

#endif
