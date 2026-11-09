// The Pi side of the CAN catalogue, for the board scenarios: it encodes what
// galileo_hal_can sends and decodes what the board answered, with the same
// generated codec the firmware compiles. What the Pi does with the answers is
// galileo_hal_can's, tested on its side against a fake board.
#pragma once

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "sim_robot.h"

extern "C" {
#include "can_catalog.h"
}

namespace pi {

template <typename Msg>
can_frame_t frame(uint32_t id, uint32_t size, bool (*encode)(const Msg *, uint8_t *), const Msg &msg)
{
    can_frame_t f{};
    f.id = id;
    f.len = static_cast<uint8_t>(size);
    EXPECT_TRUE(encode(&msg, f.data)) << "the Pi side could not encode frame 0x" << std::hex << id;
    return f;
}

// Every frame of one message the board sent, decoded; frames from index on.
template <typename Msg>
std::vector<Msg> sent(const SimRobot &r, uint32_t id, bool (*decode)(const uint8_t *, uint8_t, Msg *),
                      size_t from = 0)
{
    std::vector<Msg> out;
    for (size_t i = from; i < r.sys_frames.size(); i++) {
        const can_frame_t &f = r.sys_frames[i];
        if (f.id != id) {
            continue;
        }
        Msg m{};
        EXPECT_TRUE(decode(f.data, f.len, &m)) << "the board sent an invalid frame 0x" << std::hex << id;
        out.push_back(m);
    }
    return out;
}

inline std::vector<cc_motion_status_t> statuses(const SimRobot &r, size_t from = 0)
{
    return sent(r, CC_MOTION_STATUS_ID, cc_motion_status_decode, from);
}

inline std::vector<cc_link_ack_t> acks(const SimRobot &r, size_t from = 0)
{
    return sent(r, CC_LINK_ACK_ID, cc_link_ack_decode, from);
}

inline std::vector<cc_pose_declared_t> declared(const SimRobot &r, size_t from = 0)
{
    return sent(r, CC_POSE_DECLARED_ID, cc_pose_declared_decode, from);
}

inline void open_link(SimRobot &r, uint16_t nonce = 0x0B0B, uint32_t fingerprint = CC_FINGERPRINT)
{
    cc_link_open_t m{};
    m.nonce = nonce;
    m.fingerprint = fingerprint;
    r.pi_send(frame(CC_LINK_OPEN_ID, CC_LINK_OPEN_SIZE, cc_link_open_encode, m));
}

inline void caps(SimRobot &r, uint8_t txn, float v = 0.4f, float w = 2.0f, float a = 0.8f, float alpha = 4.0f)
{
    cc_motion_caps_t m{};
    m.txn = txn;
    m.linear_speed = v;
    m.angular_speed = w;
    m.linear_acceleration = a;
    m.angular_acceleration = alpha;
    r.pi_send(frame(CC_MOTION_CAPS_ID, CC_MOTION_CAPS_SIZE, cc_motion_caps_encode, m));
}

inline void go_to(SimRobot &r, uint8_t txn, float x, float y, float theta)
{
    cc_motion_goto_t m{};
    m.txn = txn;
    m.x = x;
    m.y = y;
    m.theta = theta;
    r.pi_send(frame(CC_MOTION_GOTO_ID, CC_MOTION_GOTO_SIZE, cc_motion_goto_encode, m));
}

inline void rotate(SimRobot &r, uint8_t txn, float angle)
{
    cc_motion_rotate_t m{};
    m.txn = txn;
    m.angle = angle;
    r.pi_send(frame(CC_MOTION_ROTATE_ID, CC_MOTION_ROTATE_SIZE, cc_motion_rotate_encode, m));
}

inline void translate(SimRobot &r, uint8_t txn, float distance)
{
    cc_motion_translate_t m{};
    m.txn = txn;
    m.distance = distance;
    r.pi_send(frame(CC_MOTION_TRANSLATE_ID, CC_MOTION_TRANSLATE_SIZE, cc_motion_translate_encode, m));
}

inline void grant(SimRobot &r, uint8_t txn, bool allowed, float duration = 0.1f)
{
    cc_drive_grant_t m{};
    m.txn = txn;
    m.allowed = allowed;
    m.duration = allowed ? duration : 0.0f;
    r.pi_send(frame(CC_DRIVE_GRANT_ID, CC_DRIVE_GRANT_SIZE, cc_drive_grant_encode, m));
}

inline void declare(SimRobot &r, uint8_t req, float x, float y, float theta, float bx = 0.01f, float by = 0.01f,
                    float btheta = 0.01f)
{
    cc_pose_bounds_t b{};
    b.req = req;
    b.x = bx;
    b.y = by;
    b.theta = btheta;
    r.pi_send(frame(CC_POSE_BOUNDS_ID, CC_POSE_BOUNDS_SIZE, cc_pose_bounds_encode, b));
    cc_pose_declare_t d{};
    d.req = req;
    d.x = x;
    d.y = y;
    d.theta = theta;
    r.pi_send(frame(CC_POSE_DECLARE_ID, CC_POSE_DECLARE_SIZE, cc_pose_declare_encode, d));
}

inline void dock(SimRobot &r, uint8_t txn, cc_dock_direction_t direction, float coordinate, float span_min,
                 float span_max)
{
    cc_motion_dock_t m{};
    m.txn = txn;
    m.direction = direction;
    m.coordinate = coordinate;
    m.span_min = span_min;
    m.span_max = span_max;
    r.pi_send(frame(CC_MOTION_DOCK_ID, CC_MOTION_DOCK_SIZE, cc_motion_dock_encode, m));
}

inline std::vector<cc_dock_result_t> dock_results(const SimRobot &r, size_t from = 0)
{
    return sent(r, CC_DOCK_RESULT_ID, cc_dock_result_decode, from);
}

inline void approach(SimRobot &r, uint8_t txn, float distance, cc_dock_direction_t direction, bool landmark,
                     float coordinate, float tolerance)
{
    cc_motion_approach_t m{};
    m.txn = txn;
    m.distance = distance;
    m.direction = direction;
    m.landmark = landmark;
    m.coordinate = coordinate;
    m.tolerance = tolerance;
    r.pi_send(frame(CC_MOTION_APPROACH_ID, CC_MOTION_APPROACH_SIZE, cc_motion_approach_encode, m));
}

inline std::vector<cc_approach_result_t> approach_results(const SimRobot &r, size_t from = 0)
{
    return sent(r, CC_APPROACH_RESULT_ID, cc_approach_result_decode, from);
}

// Run while renewing the grant of txn every 20 ms, as the HAL supervision
// does, until the board reports a final state for txn or ms ran out.
inline cc_motion_state_t drive(SimRobot &r, uint8_t txn, uint32_t ms, float duration = 0.1f)
{
    for (uint32_t t = 0; t < ms; t += 20) {
        grant(r, txn, true, duration);
        const size_t from = r.sys_frames.size();
        r.run_ms(20);
        for (const cc_motion_status_t &s : statuses(r, from)) {
            if (s.txn == txn && s.state != CC_MOTION_STATE_RUNNING) {
                return s.state;
            }
        }
    }
    return CC_MOTION_STATE_RUNNING;
}

}  // namespace pi
