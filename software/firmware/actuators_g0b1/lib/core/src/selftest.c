#include "core/selftest.h"

#include <stdio.h>

void selftest_init(selftest_t *st)
{
    for (unsigned i = 0; i < ST_COUNT; i++) {
        st->verdict[i] = ST_NOT_RUN;
    }
}

void selftest_set(selftest_t *st, selftest_item_t item, selftest_verdict_t v)
{
    if ((unsigned)item < ST_COUNT) {
        st->verdict[item] = v;
    }
}

const char *selftest_item_name(selftest_item_t item)
{
    static const char *const names[ST_COUNT] = {
        "clock", "vdda", "battery", "rail_12v", "robot_bus", "lift_driver", "lift_switch", "plate_servo",
    };
    return (unsigned)item < ST_COUNT ? names[item] : "?";
}

const char *selftest_verdict_name(selftest_verdict_t v)
{
    static const char *const names[] = {"not run", "PASS", "WARN", "FAIL", "skip"};
    return (unsigned)v < 5u ? names[v] : "?";
}

uint32_t selftest_mask(const selftest_t *st, selftest_verdict_t v)
{
    uint32_t mask = 0;
    for (unsigned i = 0; i < ST_COUNT; i++) {
        if (st->verdict[i] == v) {
            mask |= 1u << i;
        }
    }
    return mask;
}

size_t selftest_format(const selftest_t *st, char *buf, size_t size)
{
    size_t n = 0;
    for (unsigned i = 0; i < ST_COUNT && n < size; i++) {
        const int w = snprintf(buf + n, size - n, "  %-12s %s\r\n", selftest_item_name((selftest_item_t)i),
                               selftest_verdict_name(st->verdict[i]));
        if (w < 0) {
            break;
        }
        n += (size_t)w;
    }
    return n < size ? n : size - 1u;
}
