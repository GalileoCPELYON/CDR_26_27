// Where an approach on the ToF sensors stops, and what it tells (ADR-066).
#include <gtest/gtest.h>

#include <cmath>

extern "C" {
#include "core/approach.h"
}

namespace {
constexpr float kPi = 3.14159265358979f;

approach_reading_t reading(float low, float middle, float high)
{
    approach_reading_t r{};
    const float f[3] = {low, middle, high};
    for (unsigned row = 0; row < TOF_ROWS; row++) {
        r.seen[row] = !std::isnan(f[row]);
        r.face_m[row] = r.seen[row] ? f[row] : 0.0f;
    }
    return r;
}

// Driving south at the south outer quarry: its face at y = 0.11, the plate
// face 0.125 ahead of the reference point.
const approach_target_t kSouth = {DOCK_AXIS_Y, -kPi / 2, true, 0.11f + 0.125f, 0.007f};

bool reached(const approach_config_t &c, approach_reading_t r)
{
    return approach_reached(&c, &r);
}

void note(const approach_config_t &c, approach_rows_t &rows, approach_reading_t r)
{
    approach_note_rows(&c, &rows, &r);
}

approach_reading_t sighted(const approach_rows_t &rows, approach_reading_t r)
{
    return approach_sighted(&rows, &r);
}

approach_verdict_t judge(const approach_config_t &c, const approach_target_t &t, pose2d_t pose,
                         approach_reading_t r, float bound, float &across, float &residual)
{
    return approach_judge(&c, &t, pose, &r, bound, &across, &residual);
}
}  // namespace

TEST(Approach, StopsWhenARowSeesTheFaceAtTheStopDistance)
{
    const approach_config_t c = approach_default_config();
    EXPECT_FLOAT_EQ(approach_face_distance(&c, 0.05f), 0.05f - c.recess);
    EXPECT_FALSE(reached(c, reading(0.05f, NAN, NAN)));
    EXPECT_TRUE(reached(c, reading(NAN, c.stop_distance, NAN)));
    EXPECT_FALSE(reached(c, reading(NAN, NAN, NAN)));
}

TEST(Approach, ARowBlindFromItsFirstReadingIsLeftOutUnlessEveryRowIs)
{
    const approach_config_t c = approach_default_config();
    // The top row holds the lintel: at the stop distance from the start.
    approach_rows_t rows = {};
    note(c, rows, reading(NAN, NAN, 0.0f));
    note(c, rows, reading(0.15f, 0.15f, 0.0f));
    EXPECT_EQ(rows.blind, 1u << 2);
    EXPECT_FALSE(reached(c, sighted(rows, reading(0.15f, 0.15f, 0.0f))));
    EXPECT_TRUE(reached(c, sighted(rows, reading(0.15f, c.stop_distance, 0.0f))));
    // Judged once: a row that reaches the face later is never blind.
    note(c, rows, reading(0.15f, c.stop_distance, 0.0f));
    EXPECT_EQ(rows.blind, 1u << 2);
    // Starting against the face, every row is at it: the robot is there.
    approach_rows_t against = {};
    note(c, against, reading(0.0f, 0.0f, 0.0f));
    EXPECT_TRUE(reached(c, sighted(against, reading(0.0f, 0.0f, 0.0f))));
}

TEST(Approach, ThreeAgreeingRowsOnALandmarkMeasureOneAxis)
{
    const approach_config_t c = approach_default_config();
    float across = 0.0f, residual = 0.0f;
    // Believed 1 cm north of where the face says, within a 2 cm envelope.
    const pose2d_t pose = {0.75f, 0.235f + 0.004f + 0.01f, -kPi / 2};
    EXPECT_EQ(judge(c, kSouth, pose, reading(0.004f, 0.004f, 0.004f), 0.02f, across, residual),
              APPROACH_MEASURED);
    EXPECT_NEAR(across, 0.235f + 0.004f, 1e-6f);
    EXPECT_NEAR(residual, 0.01f, 1e-6f);
}

TEST(Approach, AnythingDoubtfulCorrectsNothing)
{
    const approach_config_t c = approach_default_config();
    float across = 0.0f, residual = 0.0f;
    const pose2d_t pose = {0.75f, 0.24f, -kPi / 2};
    const approach_reading_t flat = reading(0.004f, 0.004f, 0.004f);
    // Not a landmark, a row blind, rows disagreeing, askew, beyond the envelope.
    approach_target_t plain = kSouth;
    plain.landmark = false;
    EXPECT_EQ(judge(c, plain, pose, flat, 0.02f, across, residual), APPROACH_STOPPED);
    EXPECT_EQ(judge(c, kSouth, pose, reading(0.004f, NAN, 0.004f), 0.02f, across, residual),
              APPROACH_STOPPED);
    EXPECT_EQ(judge(c, kSouth, pose, reading(0.004f, 0.004f, 0.004f + 3.0f * c.accuracy), 0.02f, across,
                    residual),
              APPROACH_STOPPED);
    const pose2d_t askew = {0.75f, 0.24f, -kPi / 2 + c.max_heading_error + 0.01f};
    EXPECT_EQ(judge(c, kSouth, askew, flat, 0.02f, across, residual), APPROACH_STOPPED);
    const pose2d_t far = {0.75f, 0.239f + 0.05f, -kPi / 2};
    EXPECT_EQ(judge(c, kSouth, far, flat, 0.02f, across, residual), APPROACH_STOPPED);
    EXPECT_NEAR(residual, 0.05f, 1e-5f) << "still reported";
}
