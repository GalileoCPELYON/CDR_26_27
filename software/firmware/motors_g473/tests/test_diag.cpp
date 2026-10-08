#include <gtest/gtest.h>

#include <cmath>

extern "C" {
#include "core/diag.h"
}

TEST(Diag, HeartbeatLayout)
{
    diag_heartbeat_t h{};
    h.mode = 3;
    h.fail_mask = 0x0A05;
    h.vbat_v = 24.37f;
    h.mks_left_online = true;
    h.lease_active = true;
    h.imu_temp_c = -5.4f;
    h.counter = 42;
    can_frame_t f;
    diag_encode_heartbeat(&f, &h);
    EXPECT_EQ(f.id, DIAG_ID_HEARTBEAT);
    EXPECT_EQ(f.len, 8);
    EXPECT_EQ(f.data[0], 3);
    EXPECT_EQ(f.data[1] | (f.data[2] << 8), 0x0A05);
    EXPECT_EQ(f.data[3] | (f.data[4] << 8), 2437);
    EXPECT_EQ(f.data[5], 0x5);
    EXPECT_EQ(static_cast<int8_t>(f.data[6]), -5);
    EXPECT_EQ(f.data[7], 42);
}

TEST(Diag, PoseSaturatesAndRounds)
{
    can_frame_t f;
    diag_encode_pose(&f, 1.2345f, -40.0f, 3.14159f, 12.345f);
    auto s16 = [&](int i) { return static_cast<int16_t>(f.data[i] | (f.data[i + 1] << 8)); };
    EXPECT_EQ(f.id, DIAG_ID_POSE);
    EXPECT_EQ(s16(0), 1235);
    EXPECT_EQ(s16(2), -32768);
    EXPECT_EQ(s16(4), 3142);
    EXPECT_EQ(s16(6), 1235);
}

TEST(Diag, Sat16HandlesNaN)
{
    EXPECT_EQ(diag_sat16(NAN), 0);
    EXPECT_EQ(diag_sat16(1e9f), 32767);
}

TEST(Diag, IdsStayBelowTheCatalogue)
{
    // Lowest priority of the 11-bit space: never delays a catalogue frame.
    EXPECT_GT(DIAG_ID_HEARTBEAT, 0x700u);
    EXPECT_LE(DIAG_ID_POSE, 0x7FFu);
}
