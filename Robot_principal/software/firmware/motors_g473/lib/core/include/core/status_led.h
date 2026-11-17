/*
 * STATUS LED (D5, PC13, active low) patterns, as a pure function of the
 * board state and time so the blink codes can be tested on a PC.
 *   BOOT     steady on while the self-test runs
 *   IDLE     short flash every second
 *   DRIVING  4 Hz while a drive lease is active
 *   FAULT    N short blinks then a pause, N = failed self-test item index + 1
 */
#ifndef CORE_STATUS_LED_H
#define CORE_STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LED_BOOT = 0,
    LED_IDLE,
    LED_DRIVING,
    LED_FAULT,
} led_mode_t;

bool status_led_on(led_mode_t mode, unsigned fault_code, uint32_t now_ms);

#endif
