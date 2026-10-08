#include <gtest/gtest.h>

extern "C" {
#include "core/encoder.h"
}

TEST(Encoder, SixteenBitCounterWrapsForward)
{
    encoder_t e;
    encoder_init(&e, 16, 65530, 8000, 2);
    EXPECT_EQ(encoder_update(&e, 65535), 5);
    EXPECT_EQ(encoder_update(&e, 4), 5);  // 65535 -> 0 -> 4
    EXPECT_EQ(e.position, 10);
}

TEST(Encoder, SixteenBitCounterWrapsBackward)
{
    encoder_t e;
    encoder_init(&e, 16, 3, 8000, 2);
    EXPECT_EQ(encoder_update(&e, 65533), -6);
    EXPECT_EQ(e.position, -6);
}

TEST(Encoder, ThirtyTwoBitCounterWraps)
{
    encoder_t e;
    encoder_init(&e, 32, 0xFFFFFFF0u, 8000, 2);
    EXPECT_EQ(encoder_update(&e, 0x10u), 32);
    EXPECT_EQ(encoder_update(&e, 0xFFFFFFF0u), -32);
}

TEST(Encoder, LargestSafeStepOnSixteenBits)
{
    encoder_t e;
    encoder_init(&e, 16, 0, 8000, 2);
    EXPECT_EQ(encoder_update(&e, 32767), 32767);
    // Beyond half the range the direction is ambiguous: the polling period
    // must keep the step below 32768 (1 ms at 1 kHz is ~1000x margin).
    EXPECT_EQ(encoder_update(&e, 0), -32767);
}

TEST(Encoder, LongTravelAccumulatesBeyond16Bits)
{
    encoder_t e;
    encoder_init(&e, 16, 0, 8000, 2);
    uint32_t raw = 0;
    for (int i = 0; i < 1000; i++) {
        raw = (raw + 1000) & 0xFFFF;
        encoder_update(&e, raw);
    }
    EXPECT_EQ(e.position, 1000000);
}

TEST(EncoderIndex, ExactTurnsPass)
{
    encoder_t e;
    encoder_init(&e, 32, 0, 8000, 2);
    encoder_on_index(&e, 100);
    encoder_update(&e, 8000);
    encoder_on_index(&e, 8100);
    encoder_update(&e, 24000);
    encoder_on_index(&e, 16100 + 8000);
    EXPECT_EQ(e.index_count, 3u);
    EXPECT_EQ(e.index_errors, 0u);
}

TEST(EncoderIndex, LostTicksAreDetected)
{
    encoder_t e;
    encoder_init(&e, 32, 0, 8000, 2);
    encoder_on_index(&e, 0);
    encoder_update(&e, 7990);
    encoder_on_index(&e, 7990);  // 10 ticks missing
    EXPECT_EQ(e.index_errors, 1u);
    EXPECT_EQ(e.last_index_error, -10);
}

TEST(EncoderIndex, ReversalWithinToleranceIsAccepted)
{
    encoder_t e;
    encoder_init(&e, 32, 0, 8000, 2);
    encoder_on_index(&e, 0);
    encoder_update(&e, 300);
    encoder_on_index(&e, 1);  // came back across the same index, 1 tick hysteresis
    EXPECT_EQ(e.index_errors, 0u);
}

TEST(EncoderIndex, CaptureBetweenPollsUsesTheCapturedValue)
{
    encoder_t e;
    encoder_init(&e, 16, 65000, 8000, 2);
    encoder_on_index(&e, 65100);
    // Polled later, past the wrap; the second index is captured before the
    // poll that sees it.
    encoder_update(&e, 2000);
    encoder_on_index(&e, (65100 + 8000) & 0xFFFF);
    EXPECT_EQ(e.index_errors, 0u);
}
