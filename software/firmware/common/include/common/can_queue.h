/*
 * Software transmit queue in front of a CAN port. The FDCAN transmit FIFO
 * holds three frames, while one millisecond of the Pi protocol may produce
 * ten (an estimate, a status, a heartbeat, identity, profile and health): the
 * application queues them here and the main loop hands them over, in order,
 * as the hardware frees its slots. Main loop only, no interrupt.
 */
#ifndef COMMON_CAN_QUEUE_H
#define COMMON_CAN_QUEUE_H

#include <stdbool.h>
#include <stdint.h>

#include "common/can_frame.h"

#define CAN_QUEUE_CAPACITY 32u

typedef struct {
    can_frame_t frame[CAN_QUEUE_CAPACITY];
    uint16_t head;     /* oldest frame */
    uint16_t count;
    uint32_t dropped;  /* frames refused because the queue was full */
} can_queue_t;

void can_queue_init(can_queue_t *q);

/* Queue one frame; false, and one more drop counted, when the queue is full. */
bool can_queue_push(can_queue_t *q, const can_frame_t *frame);

/* Send queued frames in order until the queue is empty or the port refuses
 * one, which stays at the head. Returns the number of frames sent. */
unsigned can_queue_flush(can_queue_t *q, const can_port_t *port);

#endif
