/*
 * MKS SERVO42D CAN commands (private bus on FDCAN2).
 *
 * Frame: standard identifier = motor address; data[0] = command code,
 * parameters big-endian, last byte = checksum = (address + every previous
 * data byte) & 0xFF. The motor answers with the same identifier and command
 * code. Layouts follow the MKS SERVO42D/57D user manual; the direction bit
 * meaning (CW/CCW) must be checked on the robot, the firmware only exposes a
 * signed speed and lets the configuration flip a motor.
 */
#ifndef CORE_MKS_SERVO42D_H
#define CORE_MKS_SERVO42D_H

#include <stdbool.h>
#include <stdint.h>

#include "common/can_frame.h"

#define MKS_CMD_READ_ENCODER_CARRY 0x30u
#define MKS_CMD_READ_ENCODER_ADDITION 0x31u
#define MKS_CMD_READ_SPEED 0x32u
#define MKS_CMD_READ_EN_PIN 0x3Au
#define MKS_CMD_RELEASE_PROTECTION 0x3Du
#define MKS_CMD_READ_PROTECTION 0x3Eu
#define MKS_CMD_QUERY_STATUS 0xF1u
#define MKS_CMD_ENABLE 0xF3u
#define MKS_CMD_SPEED 0xF6u
#define MKS_CMD_EMERGENCY_STOP 0xF7u

#define MKS_SPEED_MAX_RPM 3000
#define MKS_ENCODER_COUNTS_PER_TURN 0x4000

typedef enum {
    MKS_RUN_QUERY_FAILED = 0,
    MKS_RUN_STOPPED = 1,
    MKS_RUN_ACCELERATING = 2,
    MKS_RUN_DECELERATING = 3,
    MKS_RUN_FULL_SPEED = 4,
    MKS_RUN_HOMING = 5,
    MKS_RUN_CALIBRATING = 6,
} mks_run_state_t;

typedef struct {
    uint8_t address;
    uint8_t command;
    union {
        uint8_t status;          /* enable, speed, stop, release: 1 = success */
        int16_t speed_rpm;       /* READ_SPEED */
        int64_t encoder_addition;/* READ_ENCODER_ADDITION, 0x4000 per turn */
        struct {
            int32_t carry;
            uint16_t value;
        } encoder_carry;
    } u;
} mks_reply_t;

typedef enum {
    MKS_DECODE_OK = 0,
    MKS_DECODE_BAD_LENGTH = -1,
    MKS_DECODE_BAD_CHECKSUM = -2,
    MKS_DECODE_UNKNOWN_COMMAND = -3,
} mks_decode_t;

uint8_t mks_checksum(uint8_t address, const uint8_t *data, uint8_t len);

void mks_encode_read(can_frame_t *f, uint8_t address, uint8_t command);
void mks_encode_enable(can_frame_t *f, uint8_t address, bool enable);
/* Signed speed in rpm, clamped to +/-MKS_SPEED_MAX_RPM; acc 0..255
 * (0 = no ramp, otherwise 1 rpm every (256 - acc) * 50 us). */
void mks_encode_speed(can_frame_t *f, uint8_t address, int32_t rpm, uint8_t acc);
void mks_encode_emergency_stop(can_frame_t *f, uint8_t address);

mks_decode_t mks_decode(const can_frame_t *f, mks_reply_t *out);

#endif
