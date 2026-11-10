/*
 * Board support: thin layer between the STM32 HAL and the hardware-free
 * application (lib/core). Every function here is what the application's
 * ports and checks expect; nothing here knows about robots.
 */
#ifndef BSP_BSP_H
#define BSP_BSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "common/can_frame.h"
#include "core/i2c_bus.h"

/* Clock tree: HSE 8 MHz -> PLL 170 MHz (boost mode). Falls back to HSI16 if
 * the crystal does not start; returns false in that case. */
bool bsp_clock_init(void);
bool bsp_clock_hse_ok(void);

void bsp_gpio_init(void);
void bsp_led(bool on);
/* Rear limit switch of side (0 left, 1 right) pressed, or its wire cut. */
bool bsp_dock_switch(unsigned side);

uint32_t bsp_millis(void);
void bsp_delay_ms(uint32_t ms);

void bsp_uart_init(uint32_t baud);
void bsp_uart_write(const char *s, size_t len); /* non-blocking, drops if full */
int bsp_uart_getc(void);                        /* -1 if nothing received */
void bsp_uart_flush(void);                      /* wait until sent */

bool bsp_i2c_init(void);
const i2c_bus_t *bsp_i2c_bus(void);
/* I2C4, the gripper's ToF sensors (ADR-066), and their XSHUT, row 0 lowest. */
bool bsp_tof_i2c_init(void);
const i2c_bus_t *bsp_tof_bus(void);
void bsp_tof_enable(unsigned row, bool on);

void bsp_encoders_init(void);
uint32_t bsp_enc1_raw(void); /* TIM2, 32-bit */
uint32_t bsp_enc2_raw(void); /* TIM4, 16-bit */
bool bsp_enc_pop_index(unsigned *channel, uint32_t *captured_raw);

#define BSP_CAN_MOT 2u /* FDCAN2 */
#define BSP_CAN_SYS 3u /* FDCAN3 */
bool bsp_can_init(unsigned bus, uint32_t bitrate);
bool bsp_can_loopback_test(unsigned bus, uint32_t bitrate);
const can_port_t *bsp_can_port(unsigned bus);
bool bsp_can_pop(unsigned bus, can_frame_t *out);
uint32_t bsp_can_rx_overruns(unsigned bus);

bool bsp_adc_init(void);
bool bsp_adc_read_supply(float *vdda_v, float *vbat_v);

/* Nonzero identifier of this boot, drawn by the hardware RNG; random is
 * false when the RNG failed and the identifier only mixes the chip's unique
 * ID with the start-up timing. */
uint16_t bsp_boot_id(bool *random);

void bsp_iwdg_init(uint32_t timeout_ms);
void bsp_iwdg_kick(void);
bool bsp_reset_was_watchdog(void);

#endif
