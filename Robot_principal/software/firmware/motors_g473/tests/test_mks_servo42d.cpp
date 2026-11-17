#include <gtest/gtest.h>

extern "C" {
#include "core/mks_servo42d.h"
}

namespace {
can_frame_t frame(uint32_t id, std::initializer_list<uint8_t> bytes, bool add_checksum = true)
{
    can_frame_t f{};
    f.id = id;
    for (uint8_t b : bytes) {
        f.data[f.len++] = b;
    }
    if (add_checksum) {
        f.data[f.len] = mks_checksum(static_cast<uint8_t>(id), f.data, f.len);
        f.len++;
    }
    return f;
}
}  // namespace

TEST(MksChecksum, SumsAddressAndPayload)
{
    // CAN variant of the manual's speed example (01 40 02 = 320 rpm, acc 2).
    const uint8_t d[] = {0xF6, 0x01, 0x40, 0x02};
    EXPECT_EQ(mks_checksum(0x01, d, 4), static_cast<uint8_t>(0x01 + 0xF6 + 0x01 + 0x40 + 0x02));
    EXPECT_EQ(mks_checksum(0xFF, d, 0), 0xFF);
}

TEST(MksEncode, SpeedForwardMatchesManualLayout)
{
    can_frame_t f;
    mks_encode_speed(&f, 1, 320, 2);
    ASSERT_EQ(f.len, 5);
    EXPECT_EQ(f.id, 1u);
    EXPECT_EQ(f.data[0], 0xF6);
    EXPECT_EQ(f.data[1], 0x01);
    EXPECT_EQ(f.data[2], 0x40);
    EXPECT_EQ(f.data[3], 0x02);
    EXPECT_EQ(f.data[4], 0x3A);
}

TEST(MksEncode, SpeedReverseSetsDirectionBitAndClamps)
{
    can_frame_t f;
    mks_encode_speed(&f, 2, -5000, 0);
    EXPECT_EQ(f.data[1], 0x80 | (3000 >> 8));
    EXPECT_EQ(f.data[2], 3000 & 0xFF);
    mks_encode_speed(&f, 2, 5000, 0);
    EXPECT_EQ(f.data[1], 3000 >> 8);
}

TEST(MksEncode, EnableAndReads)
{
    can_frame_t f;
    mks_encode_enable(&f, 3, true);
    EXPECT_EQ(f.len, 3);
    EXPECT_EQ(f.data[0], 0xF3);
    EXPECT_EQ(f.data[1], 1);
    EXPECT_EQ(f.data[2], static_cast<uint8_t>(3 + 0xF3 + 1));
    mks_encode_read(&f, 3, MKS_CMD_READ_SPEED);
    EXPECT_EQ(f.len, 2);
    mks_encode_emergency_stop(&f, 3);
    EXPECT_EQ(f.data[0], 0xF7);
}

TEST(MksDecode, SpeedIsSignedBigEndian)
{
    mks_reply_t r;
    const can_frame_t f = frame(1, {0x32, 0xFF, 0x38});
    ASSERT_EQ(mks_decode(&f, &r), MKS_DECODE_OK);
    EXPECT_EQ(r.command, 0x32);
    EXPECT_EQ(r.u.speed_rpm, -200);
}

TEST(MksDecode, EncoderAdditionSignExtends48Bits)
{
    mks_reply_t r;
    auto f = frame(2, {0x31, 0xFF, 0xFF, 0xFF, 0xFF, 0xC0, 0x00});  // -0x4000 = -1 turn
    ASSERT_EQ(mks_decode(&f, &r), MKS_DECODE_OK);
    EXPECT_EQ(r.address, 2);
    EXPECT_EQ(r.u.encoder_addition, -0x4000);
    f = frame(2, {0x31, 0x00, 0x00, 0x00, 0x01, 0x40, 0x00});  // 5 turns
    ASSERT_EQ(mks_decode(&f, &r), MKS_DECODE_OK);
    EXPECT_EQ(r.u.encoder_addition, 5 * 0x4000);
}

TEST(MksDecode, EncoderCarry)
{
    mks_reply_t r;
    auto f = frame(1, {0x30, 0xFF, 0xFF, 0xFF, 0xFE, 0x3F, 0xFF});
    ASSERT_EQ(mks_decode(&f, &r), MKS_DECODE_OK);
    EXPECT_EQ(r.u.encoder_carry.carry, -2);
    EXPECT_EQ(r.u.encoder_carry.value, 0x3FFF);
}

TEST(MksDecode, RejectsBadFrames)
{
    mks_reply_t r;
    auto good = frame(1, {0xF3, 0x01});
    auto bad_sum = good;
    bad_sum.data[2] ^= 0x01;
    EXPECT_EQ(mks_decode(&bad_sum, &r), MKS_DECODE_BAD_CHECKSUM);
    auto unknown = frame(1, {0x99, 0x01});
    EXPECT_EQ(mks_decode(&unknown, &r), MKS_DECODE_UNKNOWN_COMMAND);
    auto short_speed = frame(1, {0x32, 0x01});
    EXPECT_EQ(mks_decode(&short_speed, &r), MKS_DECODE_BAD_LENGTH);
    can_frame_t empty{};
    EXPECT_EQ(mks_decode(&empty, &r), MKS_DECODE_BAD_LENGTH);
    auto too_long = good;
    too_long.len = 9;
    EXPECT_EQ(mks_decode(&too_long, &r), MKS_DECODE_BAD_LENGTH);
}

TEST(MksRoundTrip, EveryStatusCommandDecodesItsReply)
{
    for (uint8_t cmd : {0x3A, 0x3D, 0x3E, 0xF1, 0xF3, 0xF6, 0xF7}) {
        mks_reply_t r;
        auto f = frame(7, {cmd, 0x01});
        ASSERT_EQ(mks_decode(&f, &r), MKS_DECODE_OK) << std::hex << int(cmd);
        EXPECT_EQ(r.u.status, 1);
    }
}
