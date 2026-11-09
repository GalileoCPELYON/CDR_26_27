#include "core/selftest.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *const names[ST_COUNT] = {
    [ST_CLOCK_HSE] = "CLOCK_HSE",       [ST_VDDA] = "VDDA",
    [ST_VBAT] = "VBAT",                 [ST_IMU_ID] = "IMU_ID",
    [ST_IMU_DATA] = "IMU_DATA",         [ST_IMU_GYRO_BIAS] = "IMU_GYRO_BIAS",
    [ST_ENC_LEFT] = "ENC_LEFT",         [ST_ENC_RIGHT] = "ENC_RIGHT",
    [ST_CAN_MOT_LOOP] = "CAN_MOT_LOOP", [ST_CAN_SYS_LOOP] = "CAN_SYS_LOOP",
    [ST_MKS_LEFT] = "MKS_LEFT",         [ST_MKS_RIGHT] = "MKS_RIGHT",
    [ST_DOCK_SWITCHES] = "DOCK_SWITCHES", [ST_TOF] = "TOF",
};

static const char *const verdicts[] = {"----", "PASS", "WARN", "FAIL", "SKIP"};

void selftest_init(selftest_t *st)
{
    memset(st, 0, sizeof *st);
}

void selftest_set(selftest_t *st, selftest_item_t item, selftest_verdict_t v, const char *fmt, ...)
{
    if (item >= ST_COUNT) {
        return;
    }
    st->verdict[item] = v;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(st->detail[item], sizeof st->detail[item], fmt, ap);
    va_end(ap);
}

const char *selftest_item_name(selftest_item_t item)
{
    return item < ST_COUNT ? names[item] : "?";
}

const char *selftest_verdict_name(selftest_verdict_t v)
{
    return (unsigned)v < sizeof verdicts / sizeof verdicts[0] ? verdicts[v] : "?";
}

static uint32_t mask_of(const selftest_t *st, selftest_verdict_t v)
{
    uint32_t m = 0;
    for (unsigned i = 0; i < ST_COUNT; i++) {
        if (st->verdict[i] == v) {
            m |= 1u << i;
        }
    }
    return m;
}

uint32_t selftest_fail_mask(const selftest_t *st)
{
    return mask_of(st, ST_FAIL);
}

uint32_t selftest_warn_mask(const selftest_t *st)
{
    return mask_of(st, ST_WARN);
}

unsigned selftest_first_failure(const selftest_t *st)
{
    for (unsigned i = 0; i < ST_COUNT; i++) {
        if (st->verdict[i] == ST_FAIL) {
            return i + 1u;
        }
    }
    return 0;
}

size_t selftest_format(const selftest_t *st, char *buf, size_t size)
{
    size_t n = 0;
    if (size == 0) {
        return 0;
    }
    buf[0] = '\0';
    for (unsigned i = 0; i < ST_COUNT && n < size; i++) {
        int w = snprintf(buf + n, size - n, "%-14s %s  %s\r\n", names[i],
                         selftest_verdict_name(st->verdict[i]), st->detail[i]);
        if (w < 0) {
            break;
        }
        n += (size_t)w;
    }
    return n < size ? n : size - 1u;
}
