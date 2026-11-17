#include <gtest/gtest.h>

extern "C" {
#include "common/can_frame.h"
#include "common/ring.h"
}

RING_DEFINE(frames, can_frame_t, 4);

TEST(Ring, FifoOrderAndOverrun)
{
    can_frame_t f{};
    for (uint32_t i = 0; i < 4; i++) {
        f.id = i;
        EXPECT_TRUE(ring_push(&frames, &f));
    }
    f.id = 99;
    EXPECT_FALSE(ring_push(&frames, &f));
    EXPECT_EQ(frames.overruns, 1u);
    for (uint32_t i = 0; i < 4; i++) {
        ASSERT_TRUE(ring_pop(&frames, &f));
        EXPECT_EQ(f.id, i);
    }
    EXPECT_FALSE(ring_pop(&frames, &f));
}

TEST(Ring, IndicesWrapAround16Bits)
{
    can_frame_t f{};
    for (uint32_t i = 0; i < 70000; i++) {
        f.id = i & 0x7FF;
        ASSERT_TRUE(ring_push(&frames, &f));
        ASSERT_TRUE(ring_pop(&frames, &f));
        ASSERT_EQ(f.id, i & 0x7FF);
    }
}
