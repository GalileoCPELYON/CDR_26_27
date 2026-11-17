/*
 * Actuator board firmware: wires the hardware-free application
 * (lib/core/app.c) to the STM32G0B1 peripherals.
 *
 * Bench console: USART3 on J2 (pins 6 TX, 7 RX), 115200 8N1 (type "help").
 * Robot bus FDCAN1: the Pi protocol of the CAN catalogue (ADR-048, ADR-069).
 */
#include "bsp/bsp.h"
#include "core/app.h"
#include "core/board_config.h"
#include "stm32g0xx_hal.h"

#ifndef FW_VERSION
#define FW_VERSION "unknown"
#endif
#ifndef FW_BUILD
#define FW_BUILD 0u
#endif

#define CONSOLE_BAUD 115200u
#define WATCHDOG_MS 100u
#define MAX_CATCH_UP_MS 5u

static app_t app;

static void uart_write(void *ctx, const char *s, size_t len)
{
    (void)ctx;
    bsp_console_write(s, len);
}

static void set_led(void *ctx, unsigned led, bool on)
{
    (void)ctx;
    bsp_led(led, on);
}

static void stepper_run(void *ctx, int32_t rate, int32_t limit)
{
    (void)ctx;
    bsp_stepper_run(rate, limit);
}

static int32_t stepper_position(void *ctx)
{
    (void)ctx;
    return bsp_stepper_position();
}

static void stepper_zero(void *ctx)
{
    (void)ctx;
    bsp_stepper_zero();
}

static void stepper_enable(void *ctx, bool on)
{
    (void)ctx;
    bsp_stepper_enable(on);
}

static bool bottom_switch(void *ctx)
{
    (void)ctx;
    return bsp_bottom_switch();
}

static void pump(void *ctx, unsigned circuit, bool on)
{
    (void)ctx;
    bsp_pump(circuit, on);
}

static void valve(void *ctx, unsigned circuit, bool on)
{
    (void)ctx;
    bsp_valve(circuit, on);
}

static bool read_supply(void *ctx, supply_raw_t *raw)
{
    (void)ctx;
    return bsp_adc_read(raw);
}

static bool check_hse(void *ctx)
{
    (void)ctx;
    return bsp_clock_hse_ok();
}

static bool check_loopback(void *ctx)
{
    (void)ctx;
    const bool ok = bsp_can_loopback_test(CC_BITRATE);
    /* the test leaves the controller stopped: back to normal operation */
    return bsp_can_init(CC_BITRATE) && ok;
}

int main(void)
{
    HAL_Init();
    bsp_clock_init();
    bsp_gpio_init();
    bsp_led(0, true);
    bsp_iwdg_init(WATCHDOG_MS * 10u); /* generous during the start */
    bsp_console_init(CONSOLE_BAUD);
    bsp_tmc_init();
    bsp_ax12_init(AX12_BAUD);
    const bool adc_ok = bsp_adc_init();
    bsp_stepper_init();
    const bool can_ok = bsp_can_init(CC_BITRATE);

    static const char banner[] = "\r\nGalileo actuator board G0B1, firmware " FW_VERSION "\r\n";
    bsp_console_write(banner, sizeof banner - 1u);
    if (bsp_reset_was_watchdog()) {
        static const char wd[] = "WARNING: reset by the watchdog\r\n";
        bsp_console_write(wd, sizeof wd - 1u);
    }

    app_io_t io = {
        .sys_bus = can_ok ? bsp_can_port() : NULL,
        .tmc_uart = bsp_tmc_port(),
        .ax12_uart = bsp_ax12_port(),
        .boot_id = bsp_boot_id(),
        .uart_write = uart_write,
        .set_led = set_led,
        .stepper_run = stepper_run,
        .stepper_position = stepper_position,
        .stepper_zero = stepper_zero,
        .stepper_enable = stepper_enable,
        .bottom_switch = bottom_switch,
        .pump = pump,
        .valve = valve,
        .read_supply = adc_ok ? read_supply : NULL,
        .ctx = NULL,
        .checks = {.hse_ok = check_hse, .can_loopback = check_loopback, .ctx = NULL},
    };
    app_config_t cfg = app_default_config();
    cfg.firmware_build = FW_BUILD;
    app_init(&app, &cfg, &io, bsp_millis());
    app_selftest(&app);
    bsp_iwdg_init(WATCHDOG_MS);
    bsp_iwdg_kick();

    uint32_t last = bsp_millis();
    for (;;) {
        can_frame_t f;
        while (bsp_can_pop(&f)) {
            app_on_sys_frame(&app, &f);
        }
        int c;
        while ((c = bsp_tmc_getc()) >= 0) {
            app_on_tmc_byte(&app, (uint8_t)c);
        }
        while ((c = bsp_ax12_getc()) >= 0) {
            app_on_ax12_byte(&app, (uint8_t)c);
        }
        while ((c = bsp_console_getc()) >= 0) {
            app_on_uart_char(&app, (char)c);
        }

        const uint32_t now = bsp_millis();
        uint32_t late = now - last;
        if (late > MAX_CATCH_UP_MS) {
            /* A long console command blocked the loop: do not replay the
             * missed milliseconds. */
            last = now - 1u;
            late = 1;
        }
        while (late-- > 0) {
            last++;
            app_tick(&app, last);
        }
        bsp_iwdg_kick();

        /* Nothing left for this millisecond: sleep until the next interrupt.
         * Interrupts are masked around the test so one arriving in between
         * still wakes WFI instead of being missed. */
        __disable_irq();
        if (bsp_millis() == last) {
            __WFI();
        }
        __enable_irq();
    }
}
