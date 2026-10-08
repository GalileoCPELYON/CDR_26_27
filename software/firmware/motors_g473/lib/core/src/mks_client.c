#include "core/mks_client.h"

#include <string.h>

static const uint8_t poll_list[] = {MKS_CMD_READ_SPEED, MKS_CMD_READ_ENCODER_ADDITION};

void mks_client_init(mks_client_t *c, const can_port_t *port, const uint8_t addresses[MKS_CLIENT_MOTORS],
                     const bool inverted[MKS_CLIENT_MOTORS])
{
    memset(c, 0, sizeof *c);
    c->port = port;
    c->reply_timeout_ms = 10u;
    c->poll_period_ms = 5u;
    c->max_misses = 5u;
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        c->motor[i].address = addresses[i];
        c->motor[i].inverted = inverted[i];
        c->motor[i].link = MKS_LINK_UNKNOWN;
    }
}

void mks_client_set_enable(mks_client_t *c, unsigned motor, bool enable)
{
    if (motor < MKS_CLIENT_MOTORS) {
        c->motor[motor].want_enable = enable;
    }
}

void mks_client_set_speed(mks_client_t *c, unsigned motor, int32_t rpm, uint8_t acc)
{
    if (motor < MKS_CLIENT_MOTORS) {
        if (rpm > MKS_SPEED_MAX_RPM) {
            rpm = MKS_SPEED_MAX_RPM;
        } else if (rpm < -MKS_SPEED_MAX_RPM) {
            rpm = -MKS_SPEED_MAX_RPM;
        }
        c->motor[motor].want_rpm = rpm;
        c->motor[motor].want_acc = acc;
    }
}

void mks_client_stop_all(mks_client_t *c, uint8_t acc)
{
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        mks_client_set_speed(c, i, 0, acc);
    }
}

bool mks_client_settled(const mks_client_t *c, unsigned motor)
{
    const mks_motor_t *m = &c->motor[motor];
    return m->acked_enable_valid && m->acked_enable == m->want_enable && m->acked_speed_valid &&
           m->acked_rpm == m->want_rpm;
}

static void send(mks_client_t *c, mks_motor_t *m, const can_frame_t *f, uint32_t now_ms)
{
    if (can_port_send(c->port, f) != 0) {
        m->tx_errors++;
        return; /* retried at the next tick */
    }
    m->busy = true;
    m->busy_cmd = f->data[0];
    m->sent_ms = now_ms;
}

static void service(mks_client_t *c, mks_motor_t *m, uint32_t now_ms)
{
    can_frame_t f;
    if (!m->acked_enable_valid || m->acked_enable != m->want_enable) {
        mks_encode_enable(&f, m->address, m->want_enable);
        m->busy_enable = m->want_enable;
        send(c, m, &f, now_ms);
        return;
    }
    if (m->want_enable && (!m->acked_speed_valid || m->acked_rpm != m->want_rpm)) {
        const int32_t rpm = m->inverted ? -m->want_rpm : m->want_rpm;
        mks_encode_speed(&f, m->address, rpm, m->want_acc);
        m->busy_rpm = m->want_rpm;
        send(c, m, &f, now_ms);
        return;
    }
    if ((uint32_t)(now_ms - m->last_poll_ms) >= c->poll_period_ms) {
        mks_encode_read(&f, m->address, poll_list[m->next_poll]);
        m->next_poll = (uint8_t)((m->next_poll + 1u) % (sizeof poll_list / sizeof poll_list[0]));
        m->last_poll_ms = now_ms;
        send(c, m, &f, now_ms);
    }
}

void mks_client_tick(mks_client_t *c, uint32_t now_ms)
{
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        mks_motor_t *m = &c->motor[i];
        if (m->busy && (uint32_t)(now_ms - m->sent_ms) >= c->reply_timeout_ms) {
            m->busy = false;
            if (m->misses < 255u) {
                m->misses++;
            }
            if (m->misses >= c->max_misses) {
                m->link = MKS_LINK_OFFLINE;
                /* A motor that comes back must be told its state again. */
                m->acked_enable_valid = false;
                m->acked_speed_valid = false;
            }
        }
        if (!m->busy) {
            service(c, m, now_ms);
        }
    }
}

void mks_client_on_frame(mks_client_t *c, const can_frame_t *f, uint32_t now_ms)
{
    mks_reply_t r;
    if (mks_decode(f, &r) != MKS_DECODE_OK) {
        for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
            if (c->motor[i].address == (uint8_t)f->id) {
                c->motor[i].rx_rejected++;
            }
        }
        return;
    }
    for (unsigned i = 0; i < MKS_CLIENT_MOTORS; i++) {
        mks_motor_t *m = &c->motor[i];
        if (m->address != r.address) {
            continue;
        }
        if (!m->busy || m->busy_cmd != r.command) {
            m->rx_rejected++; /* late reply to a timed-out request */
            return;
        }
        m->busy = false;
        m->misses = 0;
        m->link = MKS_LINK_ONLINE;
        m->last_reply_ms = now_ms;
        switch (r.command) {
        case MKS_CMD_ENABLE:
            if (r.u.status == 1u) {
                m->acked_enable_valid = true;
                m->acked_enable = m->busy_enable;
                if (!m->busy_enable) {
                    m->acked_speed_valid = true;
                    m->acked_rpm = 0;
                    m->want_rpm = 0;
                }
            }
            break;
        case MKS_CMD_SPEED:
            if (r.u.status == 1u) {
                m->acked_speed_valid = true;
                m->acked_rpm = m->busy_rpm;
            }
            break;
        case MKS_CMD_READ_SPEED:
            m->speed_rpm = m->inverted ? (int16_t)-r.u.speed_rpm : r.u.speed_rpm;
            break;
        case MKS_CMD_READ_ENCODER_ADDITION:
            m->encoder_addition = m->inverted ? -r.u.encoder_addition : r.u.encoder_addition;
            break;
        default:
            break;
        }
        return;
    }
}
