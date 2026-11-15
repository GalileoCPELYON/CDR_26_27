#include "common/can_queue.h"

#include <string.h>

void can_queue_init(can_queue_t *q)
{
    memset(q, 0, sizeof *q);
}

bool can_queue_push(can_queue_t *q, const can_frame_t *frame)
{
    if (q->count >= CAN_QUEUE_CAPACITY) {
        q->dropped++;
        return false;
    }
    q->frame[(q->head + q->count) % CAN_QUEUE_CAPACITY] = *frame;
    q->count++;
    return true;
}

unsigned can_queue_flush(can_queue_t *q, const can_port_t *port)
{
    unsigned sent = 0;
    while (q->count > 0 && can_port_send(port, &q->frame[q->head]) == 0) {
        q->head = (uint16_t)((q->head + 1u) % CAN_QUEUE_CAPACITY);
        q->count--;
        sent++;
    }
    return sent;
}
