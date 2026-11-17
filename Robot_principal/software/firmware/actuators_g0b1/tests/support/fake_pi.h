// The Pi side of the CAN catalogue for the board scenarios: it encodes what
// galileo_hal_can sends and decodes what the board answered, with the same
// generated codec the firmware compiles.
#pragma once

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "sim_board.h"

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

template <typename Msg>
std::vector<Msg> sent(const SimBoard &b, uint32_t id, bool (*decode)(const uint8_t *, uint8_t, Msg *), size_t from = 0)
{
    std::vector<Msg> out;
    for (size_t i = from; i < b.sys_frames.size(); i++) {
        const can_frame_t &f = b.sys_frames[i];
        if (f.id != id) {
            continue;
        }
        Msg m{};
        EXPECT_TRUE(decode(f.data, f.len, &m)) << "the board sent an invalid frame 0x" << std::hex << id;
        out.push_back(m);
    }
    return out;
}

inline std::vector<cc_actuators_link_ack_t> acks(const SimBoard &b, size_t from = 0)
{
    return sent(b, CC_ACTUATORS_LINK_ACK_ID, cc_actuators_link_ack_decode, from);
}

inline cc_lift_state_t last_lift(const SimBoard &b)
{
    auto all = sent(b, CC_LIFT_STATE_ID, cc_lift_state_decode);
    EXPECT_FALSE(all.empty());
    return all.empty() ? cc_lift_state_t{} : all.back();
}

inline cc_plate_state_t last_plate(const SimBoard &b)
{
    auto all = sent(b, CC_PLATE_STATE_ID, cc_plate_state_decode);
    EXPECT_FALSE(all.empty());
    return all.empty() ? cc_plate_state_t{} : all.back();
}

inline cc_actuators_heartbeat_t last_heartbeat(const SimBoard &b)
{
    auto all = sent(b, CC_ACTUATORS_HEARTBEAT_ID, cc_actuators_heartbeat_decode);
    EXPECT_FALSE(all.empty());
    return all.empty() ? cc_actuators_heartbeat_t{} : all.back();
}

inline void open_link(SimBoard &b, uint16_t nonce = 0x0B0B, uint32_t fingerprint = CC_FINGERPRINT)
{
    cc_actuators_link_open_t m{};
    m.nonce = nonce;
    m.fingerprint = fingerprint;
    b.pi_send(frame(CC_ACTUATORS_LINK_OPEN_ID, CC_ACTUATORS_LINK_OPEN_SIZE, cc_actuators_link_open_encode, m));
}

inline void lift(SimBoard &b, float metres, uint8_t home = 0)
{
    cc_lift_target_t m{};
    m.position = metres;
    m.home = home;
    b.pi_send(frame(CC_LIFT_TARGET_ID, CC_LIFT_TARGET_SIZE, cc_lift_target_encode, m));
}

inline void plate(SimBoard &b, float radians)
{
    cc_plate_target_t m{};
    m.angle = radians;
    b.pi_send(frame(CC_PLATE_TARGET_ID, CC_PLATE_TARGET_SIZE, cc_plate_target_encode, m));
}

inline void vacuum(SimBoard &b, cc_circuit_mode_t mode)
{
    cc_vacuum_set_t m{mode, mode, mode, mode, mode, mode};
    b.pi_send(frame(CC_VACUUM_SET_ID, CC_VACUUM_SET_SIZE, cc_vacuum_set_encode, m));
}

inline void vacuum(SimBoard &b, const cc_vacuum_set_t &m)
{
    b.pi_send(frame(CC_VACUUM_SET_ID, CC_VACUUM_SET_SIZE, cc_vacuum_set_encode, m));
}

// The Pi's liveness for ms milliseconds: vacuum_set every 100 ms.
inline void alive(SimBoard &b, uint32_t ms, const cc_vacuum_set_t &m)
{
    for (uint32_t t = 0; t < ms; t += 100) {
        vacuum(b, m);
        b.run_ms(ms - t < 100 ? ms - t : 100);
    }
}

inline cc_vacuum_set_t all(cc_circuit_mode_t mode)
{
    return cc_vacuum_set_t{mode, mode, mode, mode, mode, mode};
}

}  // namespace pi
