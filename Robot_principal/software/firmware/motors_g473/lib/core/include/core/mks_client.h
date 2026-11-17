/*
 * Master of the private MKS bus: keeps one request in flight per motor,
 * gives commands priority over polling, retries on timeout and declares a
 * motor offline after consecutive misses. Commands are levels, not events:
 * the latest requested enable state and speed are re-sent until the motor
 * acknowledges them.
 */
#ifndef CORE_MKS_CLIENT_H
#define CORE_MKS_CLIENT_H

#include <stdbool.h>
#include <stdint.h>

#include "common/can_frame.h"
#include "core/mks_servo42d.h"

#define MKS_CLIENT_MOTORS 2u

typedef enum {
    MKS_LINK_UNKNOWN = 0, /* never answered yet */
    MKS_LINK_ONLINE,
    MKS_LINK_OFFLINE,     /* too many consecutive timeouts */
} mks_link_t;

typedef struct {
    uint8_t address;
    bool inverted;            /* mirror mounting: flips the speed sign */
    mks_link_t link;

    /* wanted state */
    bool want_enable;
    int32_t want_rpm;
    uint8_t want_acc;
    /* acknowledged state */
    bool acked_enable_valid;
    bool acked_enable;
    bool acked_speed_valid;
    int32_t acked_rpm;

    /* measurements (motor frame, inversion removed) */
    int16_t speed_rpm;
    int64_t encoder_addition;
    uint32_t last_reply_ms;

    /* request in flight */
    bool busy;
    uint8_t busy_cmd;
    bool busy_enable;         /* value carried by the ENABLE in flight */
    int32_t busy_rpm;         /* value carried by the SPEED in flight */
    uint32_t sent_ms;
    uint8_t misses;
    uint8_t next_poll;        /* round-robin index over the poll list */
    uint32_t last_poll_ms;

    uint32_t tx_errors;
    uint32_t rx_rejected;     /* bad checksum, length or unexpected reply */
} mks_motor_t;

typedef struct {
    const can_port_t *port;
    mks_motor_t motor[MKS_CLIENT_MOTORS];
    uint32_t reply_timeout_ms;
    uint32_t poll_period_ms;
    uint8_t max_misses;
} mks_client_t;

void mks_client_init(mks_client_t *c, const can_port_t *port, const uint8_t addresses[MKS_CLIENT_MOTORS],
                     const bool inverted[MKS_CLIENT_MOTORS]);

void mks_client_set_enable(mks_client_t *c, unsigned motor, bool enable);
void mks_client_set_speed(mks_client_t *c, unsigned motor, int32_t rpm, uint8_t acc);
/* Speed 0 on every motor with the given deceleration ramp. */
void mks_client_stop_all(mks_client_t *c, uint8_t acc);

/* Call periodically (1 kHz in the firmware). */
void mks_client_tick(mks_client_t *c, uint32_t now_ms);

/* Feed every frame received on the private bus. */
void mks_client_on_frame(mks_client_t *c, const can_frame_t *f, uint32_t now_ms);

/* True when the motor has acknowledged the wanted enable state and speed. */
bool mks_client_settled(const mks_client_t *c, unsigned motor);

#endif
