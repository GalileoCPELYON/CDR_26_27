/*
 * The only code that touches the ST HAL. Everything above (lib/core) sees
 * frames, byte ports, a step generator and plain outputs.
 */
#ifndef BSP_BSP_H
#define BSP_BSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "common/can_frame.h"
#include "core/byte_port.h"
#include "core/supply.h"

/* Clock: HSE 8 MHz -> PLL 64 MHz; HSI16 if the crystal does not start. */
void bsp_clock_init(void);
bool bsp_clock_hse_ok(void);
uint32_t bsp_millis(void);

void bsp_gpio_init(void);
void bsp_led(unsigned led, bool on);   /* 0 STATUS, 1 CAN */
bool bsp_bottom_switch(void);
void bsp_pump(unsigned circuit, bool on);
void bsp_valve(unsigned circuit, bool on);

/* FDCAN1, the robot bus. */
bool bsp_can_init(uint32_t bitrate);
bool bsp_can_loopback_test(uint32_t bitrate);
const can_port_t *bsp_can_port(void);
bool bsp_can_pop(can_frame_t *out);

/* Serial lines: the console (USART3), the TMC2209 (USART2), the AX-12A
 * (USART1, half duplex, deaf while it transmits). getc returns -1 when
 * nothing waits. */
void bsp_console_init(uint32_t baud);
void bsp_console_write(const char *s, size_t len);
int bsp_console_getc(void);
void bsp_tmc_init(void);
const byte_port_t *bsp_tmc_port(void);
int bsp_tmc_getc(void);
void bsp_ax12_init(uint32_t baud);
const byte_port_t *bsp_ax12_port(void);
int bsp_ax12_getc(void);

/* The step generator on TIM15_CH1: see lib/core/include/core/app.h. */
void bsp_stepper_init(void);
void bsp_stepper_run(int32_t rate, int32_t limit);
int32_t bsp_stepper_position(void);
void bsp_stepper_zero(void);
void bsp_stepper_enable(bool on);

bool bsp_adc_init(void);
bool bsp_adc_read(supply_raw_t *raw);

void bsp_iwdg_init(uint32_t timeout_ms);
void bsp_iwdg_kick(void);
bool bsp_reset_was_watchdog(void);

/* Drawn at every boot from the unique ID and ADC noise; never zero. The G0B1
 * has no RNG: distinct from one boot to the next, not unpredictable. */
uint16_t bsp_boot_id(void);

#endif
