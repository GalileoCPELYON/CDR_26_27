#include "core/diag.h"

#include <math.h>
#include <string.h>

int16_t diag_sat16(float v)
{
    if (!(v == v)) { /* NaN */
        return 0;
    }
    const float r = roundf(v);
    if (r > 32767.0f) {
        return 32767;
    }
    if (r < -32768.0f) {
        return -32768;
    }
    return (int16_t)r;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

void diag_encode_heartbeat(can_frame_t *f, const diag_heartbeat_t *h)
{
    memset(f, 0, sizeof *f);
    f->id = DIAG_ID_HEARTBEAT;
    f->len = 8;
    f->data[0] = h->mode;
    put16(&f->data[1], h->fail_mask);
    float cv = h->vbat_v * 100.0f;
    if (cv < 0.0f) {
        cv = 0.0f;
    }
    put16(&f->data[3], cv > 65535.0f ? 65535u : (uint16_t)lroundf(cv));
    f->data[5] = (uint8_t)((h->mks_left_online ? 0x1u : 0u) | (h->mks_right_online ? 0x2u : 0u) |
                           (h->lease_active ? 0x4u : 0u) | (h->divergence ? 0x8u : 0u));
    float t = roundf(h->imu_temp_c);
    t = t > 127.0f ? 127.0f : (t < -128.0f ? -128.0f : t);
    f->data[6] = (uint8_t)(int8_t)t;
    f->data[7] = h->counter;
}

void diag_encode_pose(can_frame_t *f, float x_m, float y_m, float theta_rad, float gyro_z_dps)
{
    memset(f, 0, sizeof *f);
    f->id = DIAG_ID_POSE;
    f->len = 8;
    put16(&f->data[0], (uint16_t)diag_sat16(x_m * 1000.0f));
    put16(&f->data[2], (uint16_t)diag_sat16(y_m * 1000.0f));
    put16(&f->data[4], (uint16_t)diag_sat16(theta_rad * 1000.0f));
    put16(&f->data[6], (uint16_t)diag_sat16(gyro_z_dps * 100.0f));
}
