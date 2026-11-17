#include "core/lease.h"

#define LEASE_MAX_MS 3600000u

void lease_init(lease_t *l)
{
    l->active = false;
    l->expires_ms = 0;
    l->grants = 0;
    l->expirations = 0;
}

void lease_grant(lease_t *l, uint32_t now_ms, uint32_t duration_ms)
{
    if (duration_ms > LEASE_MAX_MS) {
        duration_ms = LEASE_MAX_MS;
    }
    l->active = true;
    l->expires_ms = now_ms + duration_ms;
    l->grants++;
}

void lease_revoke(lease_t *l)
{
    l->active = false;
}

bool lease_check(lease_t *l, uint32_t now_ms)
{
    if (!l->active) {
        return false;
    }
    if ((int32_t)(now_ms - l->expires_ms) >= 0) {
        l->active = false;
        l->expirations++;
        return false;
    }
    return true;
}
