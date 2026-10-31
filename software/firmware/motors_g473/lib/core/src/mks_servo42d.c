#include "core/mks_servo42d.h"

#include <string.h>

uint8_t mks_checksum(uint8_t address, const uint8_t *data, uint8_t len)
{
    uint32_t sum = address;
    for (uint8_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint8_t)(sum & 0xFFu);
}

static void finish(can_frame_t *f, uint8_t address, uint8_t payload_len)
{
    f->id = address;
    f->data[payload_len] = mks_checksum(address, f->data, payload_len);
    f->len = (uint8_t)(payload_len + 1u);
}

void mks_encode_read(can_frame_t *f, uint8_t address, uint8_t command)
{
    memset(f, 0, sizeof *f);
    f->data[0] = command;
    finish(f, address, 1);
}

void mks_encode_enable(can_frame_t *f, uint8_t address, bool enable)
{
    memset(f, 0, sizeof *f);
    f->data[0] = MKS_CMD_ENABLE;
    f->data[1] = enable ? 1u : 0u;
    finish(f, address, 2);
}

void mks_encode_speed(can_frame_t *f, uint8_t address, int32_t rpm, uint8_t acc)
{
    memset(f, 0, sizeof *f);
    const bool reverse = rpm < 0;
    uint32_t mag = (uint32_t)(reverse ? -rpm : rpm);
    if (mag > MKS_SPEED_MAX_RPM) {
        mag = MKS_SPEED_MAX_RPM;
    }
    f->data[0] = MKS_CMD_SPEED;
    f->data[1] = (uint8_t)((reverse ? 0x80u : 0x00u) | ((mag >> 8) & 0x0Fu));
    f->data[2] = (uint8_t)(mag & 0xFFu);
    f->data[3] = acc;
    finish(f, address, 4);
}

void mks_encode_emergency_stop(can_frame_t *f, uint8_t address)
{
    mks_encode_read(f, address, MKS_CMD_EMERGENCY_STOP);
}

static uint8_t expected_len(uint8_t command)
{
    switch (command) {
    case MKS_CMD_READ_ENCODER_CARRY:
        return 8; /* cmd, carry int32, value uint16, crc */
    case MKS_CMD_READ_ENCODER_ADDITION:
        return 8; /* cmd, int48, crc */
    case MKS_CMD_READ_SPEED:
        return 4; /* cmd, int16, crc */
    case MKS_CMD_READ_EN_PIN:
    case MKS_CMD_RELEASE_PROTECTION:
    case MKS_CMD_READ_PROTECTION:
    case MKS_CMD_QUERY_STATUS:
    case MKS_CMD_ENABLE:
    case MKS_CMD_SPEED:
    case MKS_CMD_EMERGENCY_STOP:
        return 3; /* cmd, status, crc */
    default:
        return 0;
    }
}

mks_decode_t mks_decode(const can_frame_t *f, mks_reply_t *out)
{
    if (f->len < 2 || f->len > CAN_MAX_DLC || f->id > 0x7FFu) {
        return MKS_DECODE_BAD_LENGTH;
    }
    const uint8_t address = (uint8_t)f->id;
    if (mks_checksum(address, f->data, (uint8_t)(f->len - 1u)) != f->data[f->len - 1u]) {
        return MKS_DECODE_BAD_CHECKSUM;
    }
    const uint8_t cmd = f->data[0];
    const uint8_t want = expected_len(cmd);
    if (want == 0) {
        return MKS_DECODE_UNKNOWN_COMMAND;
    }
    if (f->len != want) {
        return MKS_DECODE_BAD_LENGTH;
    }
    memset(out, 0, sizeof *out);
    out->address = address;
    out->command = cmd;
    const uint8_t *d = &f->data[1];
    switch (cmd) {
    case MKS_CMD_READ_ENCODER_CARRY:
        out->u.encoder_carry.carry =
            (int32_t)(((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3]);
        out->u.encoder_carry.value = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
        break;
    case MKS_CMD_READ_ENCODER_ADDITION: {
        uint64_t v = 0;
        for (int i = 0; i < 6; i++) {
            v = (v << 8) | d[i];
        }
        if (v & (1ull << 47)) {
            v |= 0xFFFF000000000000ull; /* sign-extend int48 */
        }
        out->u.encoder_addition = (int64_t)v;
        break;
    }
    case MKS_CMD_READ_SPEED:
        out->u.speed_rpm = (int16_t)(((uint16_t)d[0] << 8) | d[1]);
        break;
    default:
        out->u.status = d[0];
        break;
    }
    return MKS_DECODE_OK;
}
