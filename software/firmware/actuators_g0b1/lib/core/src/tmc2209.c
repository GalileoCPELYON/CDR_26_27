#include "core/tmc2209.h"

#include <string.h>

#include "core/board_config.h"

#define SYNC 0x05u
#define ADDRESS 0x00u
#define REPLY_ADDRESS 0xFFu
#define TIMEOUT_MS 5u
#define RETRY_MS 1000u
#define POLL_MS 500u

/* GCONF: I_scale_analog (the module's potentiometer scales the current),
 * pdn_disable (PDN_UART is the UART), mstep_reg_select (microsteps from
 * CHOPCONF), multistep_filt. StealthChop, as at reset. */
#define GCONF_VALUE 0x000001C1u
/* CHOPCONF: reset value with MRES = 4 (16 microsteps) and intpol. */
#define CHOPCONF_VALUE 0x14000053u
#define IHOLD_IRUN_VALUE ((1u << 16) | (TMC_IRUN << 8) | TMC_IHOLD)

uint8_t tmc2209_crc(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (int j = 0; j < 8; j++) {
            if (((crc >> 7) ^ (byte & 0x01u)) != 0) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
            byte = (uint8_t)(byte >> 1);
        }
    }
    return crc;
}

void tmc2209_write_datagram(uint8_t reg, uint32_t value, uint8_t out[8])
{
    out[0] = SYNC;
    out[1] = ADDRESS;
    out[2] = (uint8_t)(reg | 0x80u);
    out[3] = (uint8_t)(value >> 24);
    out[4] = (uint8_t)(value >> 16);
    out[5] = (uint8_t)(value >> 8);
    out[6] = (uint8_t)value;
    out[7] = tmc2209_crc(out, 7);
}

void tmc2209_read_datagram(uint8_t reg, uint8_t out[4])
{
    out[0] = SYNC;
    out[1] = ADDRESS;
    out[2] = (uint8_t)(reg & 0x7Fu);
    out[3] = tmc2209_crc(out, 3);
}

uint32_t tmc2209_config_value(unsigned index, uint8_t *reg)
{
    static const uint8_t regs[TMC_WRITES] = {TMC_REG_GSTAT, TMC_REG_GCONF, TMC_REG_CHOPCONF, TMC_REG_IHOLD_IRUN};
    static const uint32_t values[TMC_WRITES] = {
        TMC_GSTAT_RESET | TMC_GSTAT_DRV_ERR, /* clears both flags */
        GCONF_VALUE,
        CHOPCONF_VALUE,
        IHOLD_IRUN_VALUE,
    };
    *reg = regs[index];
    return values[index];
}

void tmc2209_init(tmc2209_t *t, const byte_port_t *port)
{
    memset(t, 0, sizeof *t);
    t->port = port;
    t->step = 1; /* configure as soon as the first tick */
}

static void send(tmc2209_t *t, const uint8_t *data, uint8_t len, uint8_t expect, uint32_t now)
{
    memcpy(t->sent, data, len);
    t->sent_len = len;
    t->expect_len = expect;
    t->rx_len = 0;
    t->deadline_ms = now + TIMEOUT_MS;
    if (t->port != NULL) {
        t->port->write(t->port->ctx, data, len);
    }
}

static void read_reg(tmc2209_t *t, uint8_t reg, uint32_t now)
{
    uint8_t d[4];
    tmc2209_read_datagram(reg, d);
    t->read_reg = reg;
    t->phase = TMC_READING;
    send(t, d, 4, 12, now);
}

static void write_reg(tmc2209_t *t, uint8_t reg, uint32_t value, uint32_t now)
{
    uint8_t d[8];
    tmc2209_write_datagram(reg, value, d);
    t->phase = TMC_WRITING;
    send(t, d, 8, 8, now);
}

/* Configuration: step 1 reads IFCNT, steps 2 to 1 + TMC_WRITES write, the
 * last step reads IFCNT again, which must have counted every write. */
#define STEP_FIRST_WRITE 2u
#define STEP_CHECK (STEP_FIRST_WRITE + TMC_WRITES)

static void fail(tmc2209_t *t, uint32_t now)
{
    t->failures++;
    t->online = false;
    t->phase = TMC_IDLE;
    t->step = 1;
    t->next_ms = now + RETRY_MS;
}

static void advance(tmc2209_t *t, uint32_t now)
{
    if (t->step == 0) {
        read_reg(t, TMC_REG_GSTAT, now);
    } else if (t->step == 1 || t->step == STEP_CHECK) {
        read_reg(t, TMC_REG_IFCNT, now);
    } else {
        uint8_t reg;
        const uint32_t value = tmc2209_config_value((unsigned)(t->step - STEP_FIRST_WRITE), &reg);
        write_reg(t, reg, value, now);
    }
}

static void answered(tmc2209_t *t, uint32_t now)
{
    t->phase = TMC_IDLE;
    if (t->step == 0) {
        /* Polling GSTAT. */
        t->drv_err = (t->value & TMC_GSTAT_DRV_ERR) != 0;
        if ((t->value & TMC_GSTAT_RESET) != 0) {
            t->online = false; /* configuration lost: write it again */
            t->step = 1;
            t->next_ms = now;
        } else {
            t->next_ms = now + POLL_MS;
        }
        return;
    }
    if (t->step == 1) {
        t->ifcnt = (uint8_t)t->value;
    } else if (t->step == STEP_CHECK) {
        if ((uint8_t)t->value != (uint8_t)(t->ifcnt + TMC_WRITES)) {
            fail(t, now);
            return;
        }
        t->online = true;
        t->drv_err = false;
        t->step = 0;
        t->next_ms = now + POLL_MS;
        return;
    }
    t->step++;
    t->next_ms = now;
}

void tmc2209_on_byte(tmc2209_t *t, uint8_t byte)
{
    if (t->phase == TMC_IDLE || t->rx_len >= sizeof t->rx) {
        return; /* line noise between transactions */
    }
    t->rx[t->rx_len++] = byte;
}

static bool reply_valid(tmc2209_t *t)
{
    if (memcmp(t->rx, t->sent, t->sent_len) != 0) {
        return false; /* the echo is not what was sent: the line is not ours */
    }
    if (t->phase == TMC_WRITING) {
        return true;
    }
    const uint8_t *r = &t->rx[t->sent_len];
    if (r[0] != SYNC || r[1] != REPLY_ADDRESS || r[2] != t->read_reg || r[7] != tmc2209_crc(r, 7)) {
        return false;
    }
    t->value = (uint32_t)r[3] << 24 | (uint32_t)r[4] << 16 | (uint32_t)r[5] << 8 | r[6];
    return true;
}

void tmc2209_tick(tmc2209_t *t, uint32_t now_ms)
{
    if (t->phase != TMC_IDLE) {
        if (t->rx_len >= t->expect_len) {
            if (reply_valid(t)) {
                answered(t, now_ms);
            } else {
                fail(t, now_ms);
            }
        } else if ((int32_t)(now_ms - t->deadline_ms) >= 0) {
            fail(t, now_ms);
        }
        return;
    }
    if ((int32_t)(now_ms - t->next_ms) >= 0) {
        advance(t, now_ms);
    }
}
