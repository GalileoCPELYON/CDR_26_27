#include <gtest/gtest.h>

#include <vector>

extern "C" {
#include "common/can_queue.h"
}

namespace {

struct Port {
    std::vector<uint32_t> sent;
    size_t room = 1000;  // frames the hardware still takes
    can_port_t port{&Port::send, this};

    static int send(void *ctx, const can_frame_t *f)
    {
        auto *self = static_cast<Port *>(ctx);
        if (self->room == 0) {
            return -1;
        }
        self->room--;
        self->sent.push_back(f->id);
        return 0;
    }
};

bool push(can_queue_t *q, uint32_t id)
{
    can_frame_t f{};
    f.id = id;
    return can_queue_push(q, &f);
}

}  // namespace

TEST(CanQueue, SendsInOrderAsTheHardwareFreesSlots)
{
    can_queue_t q;
    can_queue_init(&q);
    for (uint32_t id = 1; id <= 10; id++) {
        ASSERT_TRUE(push(&q, id));
    }
    Port p;
    p.room = 3;  // the FDCAN transmit FIFO
    EXPECT_EQ(can_queue_flush(&q, &p.port), 3u);
    EXPECT_EQ(q.count, 7u);
    p.room = 3;
    EXPECT_EQ(can_queue_flush(&q, &p.port), 3u);
    p.room = 100;
    EXPECT_EQ(can_queue_flush(&q, &p.port), 4u);
    const std::vector<uint32_t> expected = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    EXPECT_EQ(p.sent, expected);
    EXPECT_EQ(can_queue_flush(&q, &p.port), 0u);
}

TEST(CanQueue, AFullQueueDropsAndCounts)
{
    can_queue_t q;
    can_queue_init(&q);
    for (uint32_t id = 0; id < CAN_QUEUE_CAPACITY; id++) {
        ASSERT_TRUE(push(&q, id));
    }
    EXPECT_FALSE(push(&q, 99));
    EXPECT_EQ(q.dropped, 1u);
    Port p;
    can_queue_flush(&q, &p.port);
    ASSERT_EQ(p.sent.size(), CAN_QUEUE_CAPACITY);
    EXPECT_EQ(p.sent.back(), CAN_QUEUE_CAPACITY - 1u) << "the oldest frames are kept";
    // Wraps around the storage.
    for (uint32_t id = 0; id < 5; id++) {
        ASSERT_TRUE(push(&q, 100 + id));
    }
    can_queue_flush(&q, &p.port);
    EXPECT_EQ(p.sent.back(), 104u);
}
