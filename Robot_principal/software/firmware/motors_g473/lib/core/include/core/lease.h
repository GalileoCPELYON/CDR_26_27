/*
 * Expiring right to drive (catalogue requirement: "associer chaque mouvement
 * à une propriété expirante appliquée sur le MCU"). The motors may move only
 * while a lease is active; when the renewals stop (Pi, bus or bench console
 * lost) the lease expires on the MCU and the application stops the motors.
 * Comparisons are wrap-safe on a 32-bit millisecond clock.
 */
#ifndef CORE_LEASE_H
#define CORE_LEASE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool active;
    uint32_t expires_ms;
    uint32_t grants;
    uint32_t expirations;
} lease_t;

void lease_init(lease_t *l);
/* Grant or renew for duration_ms from now (duration capped at 1 h). */
void lease_grant(lease_t *l, uint32_t now_ms, uint32_t duration_ms);
void lease_revoke(lease_t *l);
/* Returns true while valid; the first call after the deadline returns false,
 * counts one expiration and clears the lease. */
bool lease_check(lease_t *l, uint32_t now_ms);

#endif
