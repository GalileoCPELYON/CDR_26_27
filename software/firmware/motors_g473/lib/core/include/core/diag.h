/*
 * Bring-up diagnostic frames on the robot bus (FDCAN3). They are NOT the Pi
 * protocol: the catalogue (software/firmware/can_catalog/) is designed in
 * Phase 4. They sit at the bottom of the arbitration order (0x7F0, 0x7F1) so
 * they never delay a future catalogue frame, and let a USB-CAN adapter
 * (candump) watch the board before the bridge exists.
 *
 * 0x7F0 heartbeat, 10 Hz
 *   [0]    board mode (led_mode_t)
 *   [1..2] self-test fail mask, little-endian
 *   [3..4] +BATT in 10 mV, little-endian
 *   [5]    bit0 left MKS online, bit1 right MKS online, bit2 lease active,
 *          bit3 heading divergence
 *   [6]    MPU6050 temperature, degC, signed
 *   [7]    rolling counter
 * 0x7F1 pose, 50 Hz
 *   [0..1] x mm, [2..3] y mm, [4..5] theta mrad (int16 little-endian)
 *   [6..7] gyro z in 0.01 deg/s (int16 little-endian)
 */
#ifndef CORE_DIAG_H
#define CORE_DIAG_H

#include <stdbool.h>
#include <stdint.h>

#include "core/can_frame.h"

#define DIAG_ID_HEARTBEAT 0x7F0u
#define DIAG_ID_POSE 0x7F1u

typedef struct {
    uint8_t mode;
    uint16_t fail_mask;
    float vbat_v;
    bool mks_left_online;
    bool mks_right_online;
    bool lease_active;
    bool divergence;
    float imu_temp_c;
    uint8_t counter;
} diag_heartbeat_t;

void diag_encode_heartbeat(can_frame_t *f, const diag_heartbeat_t *h);
void diag_encode_pose(can_frame_t *f, float x_m, float y_m, float theta_rad, float gyro_z_dps);

/* Saturating conversion used by both encoders, exposed for tests. */
int16_t diag_sat16(float v);

#endif
