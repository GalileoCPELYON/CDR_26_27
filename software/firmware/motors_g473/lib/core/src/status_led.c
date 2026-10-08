#include "core/status_led.h"

#define BLINK_MS 200u
#define PAUSE_MS 1500u

bool status_led_on(led_mode_t mode, unsigned fault_code, uint32_t now_ms)
{
    switch (mode) {
    case LED_BOOT:
        return true;
    case LED_IDLE:
        return (now_ms % 1000u) < 100u;
    case LED_DRIVING:
        return (now_ms % 250u) < 125u;
    case LED_FAULT: {
        if (fault_code == 0) {
            return true;
        }
        const uint32_t period = fault_code * 2u * BLINK_MS + PAUSE_MS;
        const uint32_t t = now_ms % period;
        if (t >= fault_code * 2u * BLINK_MS) {
            return false;
        }
        return (t % (2u * BLINK_MS)) < BLINK_MS;
    }
    }
    return false;
}
