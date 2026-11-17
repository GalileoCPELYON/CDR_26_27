/*
 * Ported from STMicroelectronics' VL53L4CD ultra lite driver
 * (https://github.com/stm32duino/VL53L4CD, src/vl53l4cd_api.cpp):
 *
 * COPYRIGHT(c) 2021 STMicroelectronics
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *   3. Neither the name of STMicroelectronics nor the names of its
 *      contributors may be used to endorse or promote products derived from
 *      this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * Only what the gripper uses is kept, in C on an i2c_bus_t; the sequences and
 * the default configuration are ST's, unchanged.
 */
#include "core/vl53l4cd.h"

#include <stddef.h>

#define REG_I2C_SLAVE_DEVICE_ADDRESS 0x0001u
#define REG_OSC_FREQUENCY 0x0006u
#define REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND 0x0008u
#define REG_GPIO_HV_MUX_CTRL 0x0030u
#define REG_GPIO_TIO_HV_STATUS 0x0031u
#define REG_RANGE_CONFIG_A 0x005Eu
#define REG_RANGE_CONFIG_B 0x0061u
#define REG_INTERMEASUREMENT_MS 0x006Cu
#define REG_SYSTEM_INTERRUPT_CLEAR 0x0086u
#define REG_SYSTEM_START 0x0087u
#define REG_RESULT_RANGE_STATUS 0x0089u
#define REG_RESULT_SPAD_NB 0x008Cu
#define REG_RESULT_DISTANCE 0x0096u
#define REG_FIRMWARE_SYSTEM_STATUS 0x00E5u
#define REG_IDENTIFICATION_MODEL_ID 0x010Fu

#define CONFIG_FIRST 0x2Du
#define CONFIG_LAST 0x87u
#define WAIT_LIMIT_MS 1000u

/* ST's default configuration of registers 0x2D to 0x87. */
static const uint8_t default_configuration[CONFIG_LAST - CONFIG_FIRST + 1u] = {
    0x12, 0x00, 0x00, 0x11, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, /* 0x2d */
    0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x14, 0x21, /* 0x3d */
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00, /* 0x4d */
    0x00, 0x01, 0xcc, 0x07, 0x01, 0xf1, 0x05, 0x00, 0xa0, 0x00, 0x80, 0x08, 0x38, 0x00, 0x00, 0x00, /* 0x5d */
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x07, 0x05, 0x06, 0x06, 0x00, /* 0x6d */
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,                               /* 0x7d */
};

/* Register range status to ST's reported status (VL53L4CD_GetResult). */
static const uint8_t status_rtn[24] = {255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255,
                                       9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12};

static int write_bytes(vl53l4cd_t *s, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t frame[6];
    if (len > sizeof frame - 2u) {
        return -1;
    }
    frame[0] = (uint8_t)(reg >> 8);
    frame[1] = (uint8_t)reg;
    for (size_t i = 0; i < len; i++) {
        frame[2u + i] = data[i];
    }
    return s->bus->write(s->bus->ctx, s->addr, frame, len + 2u);
}

static int read_bytes(vl53l4cd_t *s, uint16_t reg, uint8_t *data, size_t len)
{
    const uint8_t index[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    return s->bus->write_read(s->bus->ctx, s->addr, index, sizeof index, data, len);
}

static int write_byte(vl53l4cd_t *s, uint16_t reg, uint8_t value)
{
    return write_bytes(s, reg, &value, 1u);
}

static int write_word(vl53l4cd_t *s, uint16_t reg, uint16_t value)
{
    const uint8_t data[2] = {(uint8_t)(value >> 8), (uint8_t)value};
    return write_bytes(s, reg, data, sizeof data);
}

static int write_dword(vl53l4cd_t *s, uint16_t reg, uint32_t value)
{
    const uint8_t data[4] = {(uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8), (uint8_t)value};
    return write_bytes(s, reg, data, sizeof data);
}

static int read_byte(vl53l4cd_t *s, uint16_t reg, uint8_t *value)
{
    return read_bytes(s, reg, value, 1u);
}

static int read_word(vl53l4cd_t *s, uint16_t reg, uint16_t *value)
{
    uint8_t data[2];
    const int rc = read_bytes(s, reg, data, sizeof data);
    *value = (uint16_t)((uint16_t)data[0] << 8 | data[1]);
    return rc;
}

static void wait_ms(vl53l4cd_t *s, uint32_t ms)
{
    if (s->bus->delay_ms != NULL) {
        s->bus->delay_ms(s->bus->ctx, ms);
    }
}

void vl53l4cd_bind(vl53l4cd_t *s, const i2c_bus_t *bus)
{
    s->bus = bus;
    s->addr = VL53L4CD_DEFAULT_ADDR;
    s->ready_level = 0u;
}

vl53l4cd_status_t vl53l4cd_set_address(vl53l4cd_t *s, uint8_t addr)
{
    /* ST's driver takes the 8-bit address and writes it shifted: the 7-bit one. */
    if (write_byte(s, REG_I2C_SLAVE_DEVICE_ADDRESS, addr) != 0) {
        return VL53L4CD_ERR_BUS;
    }
    s->addr = addr;
    return VL53L4CD_OK;
}

/* VL53L4CD_CheckForDataReady, the polarity read once at the start. */
static int data_ready(vl53l4cd_t *s)
{
    uint8_t status;
    if (read_byte(s, REG_GPIO_TIO_HV_STATUS, &status) != 0) {
        return -1;
    }
    return (status & 1u) == s->ready_level ? 1 : 0;
}

static void read_polarity(vl53l4cd_t *s, int *rc)
{
    uint8_t mux = 0;
    *rc |= read_byte(s, REG_GPIO_HV_MUX_CTRL, &mux);
    s->ready_level = (uint8_t)((mux & 0x10u) != 0u ? 0u : 1u);
}

static vl53l4cd_status_t wait_data_ready(vl53l4cd_t *s)
{
    for (uint32_t i = 0; i < WAIT_LIMIT_MS; i++) {
        const int ready = data_ready(s);
        if (ready < 0) {
            return VL53L4CD_ERR_BUS;
        }
        if (ready == 1) {
            return VL53L4CD_OK;
        }
        wait_ms(s, 1u);
    }
    return VL53L4CD_ERR_TIMEOUT;
}

/* VL53L4CD_SetRangeTiming, continuous mode (no inter-measurement period). */
static vl53l4cd_status_t set_timing_budget(vl53l4cd_t *s, uint32_t timing_budget_ms)
{
    if (timing_budget_ms < 10u || timing_budget_ms > 200u) {
        return VL53L4CD_ERR_ARG;
    }
    uint16_t osc_frequency = 0;
    if (read_word(s, REG_OSC_FREQUENCY, &osc_frequency) != 0) {
        return VL53L4CD_ERR_BUS;
    }
    if (osc_frequency == 0u) {
        return VL53L4CD_ERR_ARG;
    }
    const uint32_t macro_period_us = (2304u * (0x40000000u / (uint32_t)osc_frequency)) >> 6;
    uint32_t timing_budget_us = timing_budget_ms * 1000u - 2500u;
    int rc = write_dword(s, REG_INTERMEASUREMENT_MS, 0u);
    timing_budget_us <<= 12;
    static const uint16_t registers[2] = {REG_RANGE_CONFIG_A, REG_RANGE_CONFIG_B};
    static const uint32_t factors[2] = {16u, 12u};
    for (unsigned k = 0; k < 2u; k++) {
        const uint32_t tmp = macro_period_us * factors[k];
        uint32_t ls_byte = ((timing_budget_us + ((tmp >> 6) >> 1)) / (tmp >> 6)) - 1u;
        uint16_t ms_byte = 0;
        while ((ls_byte & 0xFFFFFF00u) > 0u) {
            ls_byte >>= 1;
            ms_byte++;
        }
        rc |= write_word(s, registers[k], (uint16_t)((uint16_t)(ms_byte << 8) + (uint16_t)(ls_byte & 0xFFu)));
    }
    return rc == 0 ? VL53L4CD_OK : VL53L4CD_ERR_BUS;
}

vl53l4cd_status_t vl53l4cd_init(vl53l4cd_t *s, uint32_t timing_budget_ms)
{
    /* VL53L4CD_SensorInit: wait for the boot. */
    uint8_t booted = 0;
    uint32_t waited = 0;
    for (;;) {
        if (read_byte(s, REG_FIRMWARE_SYSTEM_STATUS, &booted) != 0) {
            return VL53L4CD_ERR_BUS;
        }
        if (booted == 0x3u) {
            break;
        }
        if (++waited >= WAIT_LIMIT_MS) {
            return VL53L4CD_ERR_TIMEOUT;
        }
        wait_ms(s, 1u);
    }
    uint16_t id = 0;
    if (read_word(s, REG_IDENTIFICATION_MODEL_ID, &id) != 0) {
        return VL53L4CD_ERR_BUS;
    }
    if (id != VL53L4CD_MODEL_ID) {
        return VL53L4CD_ERR_ID;
    }
    int rc = 0;
    for (uint16_t reg = CONFIG_FIRST; reg <= CONFIG_LAST; reg++) {
        rc |= write_byte(s, reg, default_configuration[reg - CONFIG_FIRST]);
    }
    if (rc != 0) {
        return VL53L4CD_ERR_BUS;
    }
    read_polarity(s, &rc);
    /* Start VHV, wait for its result, then stop. */
    rc |= write_byte(s, REG_SYSTEM_START, 0x40u);
    if (rc != 0) {
        return VL53L4CD_ERR_BUS;
    }
    vl53l4cd_status_t st = wait_data_ready(s);
    if (st != VL53L4CD_OK) {
        return st;
    }
    rc |= write_byte(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01u);
    rc |= write_byte(s, REG_SYSTEM_START, 0x00u);
    rc |= write_byte(s, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09u);
    rc |= write_byte(s, 0x000Bu, 0x00u);
    rc |= write_word(s, 0x0024u, 0x0500u);
    if (rc != 0) {
        return VL53L4CD_ERR_BUS;
    }
    st = set_timing_budget(s, timing_budget_ms);
    if (st != VL53L4CD_OK) {
        return st;
    }
    /* VL53L4CD_StartRanging, continuous: the first result, then cleared. */
    if (write_byte(s, REG_SYSTEM_START, 0x21u) != 0) {
        return VL53L4CD_ERR_BUS;
    }
    st = wait_data_ready(s);
    if (st != VL53L4CD_OK) {
        return st;
    }
    return write_byte(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01u) == 0 ? VL53L4CD_OK : VL53L4CD_ERR_BUS;
}

int vl53l4cd_poll(vl53l4cd_t *s, vl53l4cd_result_t *result)
{
    const int ready = data_ready(s);
    if (ready <= 0) {
        return ready;
    }
    /* VL53L4CD_GetResult, the status and the distance only. */
    uint8_t raw = 0;
    uint16_t spads = 0;
    uint16_t distance = 0;
    int rc = read_byte(s, REG_RESULT_RANGE_STATUS, &raw);
    rc |= read_word(s, REG_RESULT_SPAD_NB, &spads);
    rc |= read_word(s, REG_RESULT_DISTANCE, &distance);
    rc |= write_byte(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01u);
    if (rc != 0) {
        return -1;
    }
    raw &= 0x1Fu;
    result->range_status = raw < sizeof status_rtn ? status_rtn[raw] : raw;
    if (spads / 256u == 0u) {
        result->range_status = 255u;
    }
    result->distance_mm = distance;
    return 1;
}
