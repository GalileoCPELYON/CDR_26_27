/*
 * Motor/odometry board firmware (bring-up stage): wires the hardware-free
 * application (lib/core/app.c) to the STM32G473 peripherals.
 *
 * Bench console: USART1 on J4, 115200 8N1 (type "help").
 * Robot bus FDCAN3: the Pi protocol of the CAN catalogue (ADR-048).
 */
#include "bsp/bsp.h"
#include "core/app.h"
#include "stm32g4xx_hal.h"

#ifndef FW_VERSION
#define FW_VERSION "unknown"
#endif
#ifndef FW_BUILD
#define FW_BUILD 0u
#endif

/* Bit rates: the SERVO42D factory default is 500 kbit/s; the robot bus runs
 * at the catalogue's. */
#define CAN_MOT_BITRATE 500000u
#define CAN_SYS_BITRATE CC_BITRATE
#define UART_BAUD 115200u
#define WATCHDOG_MS 100u
#define MAX_CATCH_UP_MS 5u

static app_t app;

static void uart_write(void *ctx, const char *s, size_t len)
{
    (void)ctx;
    bsp_uart_write(s, len);
}

static void set_led(void *ctx, bool on)
{
    (void)ctx;
    bsp_led(on);
}

static bool dock_switch(void *ctx, unsigned side)
{
    (void)ctx;
    return bsp_dock_switch(side);
}

static void tof_enable(void *ctx, unsigned row, bool on)
{
    (void)ctx;
    bsp_tof_enable(row, on);
}

static bool check_hse(void *ctx)
{
    (void)ctx;
    return bsp_clock_hse_ok();
}

static bool check_loopback(void *ctx, unsigned bus)
{
    (void)ctx;
    const uint32_t rate = bus == BSP_CAN_MOT ? CAN_MOT_BITRATE : CAN_SYS_BITRATE;
    const bool ok = bsp_can_loopback_test(bus, rate);
    /* the test leaves the controller stopped: back to normal operation */
    return bsp_can_init(bus, rate) && ok;
}

static bool check_supply(void *ctx, float *vdda, float *vbat)
{
    (void)ctx;
    return bsp_adc_read_supply(vdda, vbat);
}

int main(void)
{
    HAL_Init();
    bsp_clock_init();
    bsp_gpio_init();
    bsp_led(true);
    bsp_iwdg_init(WATCHDOG_MS * 20u); /* generous during the self-test */
    bsp_uart_init(UART_BAUD);
    const bool adc_ok = bsp_adc_init();
    const bool i2c_ok = bsp_i2c_init();
    const bool tof_ok = bsp_tof_i2c_init();
    bsp_encoders_init();
    const bool mot_ok = bsp_can_init(BSP_CAN_MOT, CAN_MOT_BITRATE);
    const bool sys_ok = bsp_can_init(BSP_CAN_SYS, CAN_SYS_BITRATE);

    static const char banner[] = "\r\nGalileo motor board G473, firmware " FW_VERSION "\r\n";
    bsp_uart_write(banner, sizeof banner - 1u);
    if (bsp_reset_was_watchdog()) {
        static const char wd[] = "WARNING: reset by the watchdog\r\n";
        bsp_uart_write(wd, sizeof wd - 1u);
    }
    bool random = false;
    const uint16_t boot_id = bsp_boot_id(&random);
    if (!random) {
        static const char rng[] = "WARNING: RNG failed, boot id from the unique ID and timing\r\n";
        bsp_uart_write(rng, sizeof rng - 1u);
    }

    app_io_t io = {
        .mot_bus = mot_ok ? bsp_can_port(BSP_CAN_MOT) : NULL,
        .sys_bus = sys_ok ? bsp_can_port(BSP_CAN_SYS) : NULL,
        .imu_bus = i2c_ok ? bsp_i2c_bus() : NULL,
        .boot_id = boot_id,
        .uart_write = uart_write,
        .set_led = set_led,
        .dock_switch = dock_switch,
        .tof_bus = tof_ok ? bsp_tof_bus() : NULL,
        .tof_enable = tof_enable,
        .ctx = NULL,
        .checks =
            {
                .hse_ok = check_hse,
                .can_loopback = check_loopback,
                .read_vdda_vbat = adc_ok ? check_supply : NULL,
                .ctx = NULL,
            },
    };
    app_config_t cfg = app_default_config();
    cfg.firmware_build = FW_BUILD;
    app_init(&app, &cfg, &io);
    bsp_iwdg_kick();
    app_selftest(&app, bsp_millis());
    bsp_iwdg_kick();

    uint32_t last = bsp_millis();
    for (;;) {
        can_frame_t f;
        while (bsp_can_pop(BSP_CAN_MOT, &f)) {
            app_on_mot_frame(&app, &f);
        }
        while (bsp_can_pop(BSP_CAN_SYS, &f)) {
            app_on_sys_frame(&app, &f);
        }
        unsigned ch;
        uint32_t raw;
        while (bsp_enc_pop_index(&ch, &raw)) {
            app_on_index(&app, ch, raw);
        }
        int c;
        while ((c = bsp_uart_getc()) >= 0) {
            app_on_uart_char(&app, (char)c);
        }

        const uint32_t now = bsp_millis();
        uint32_t late = now - last;
        if (late > MAX_CATCH_UP_MS) {
            /* A long console command blocked the loop: do not replay the
             * missed milliseconds, the encoders kept counting anyway. */
            last = now - 1u;
            late = 1;
        }
        while (late-- > 0) {
            last++;
            app_tick(&app, last, bsp_enc1_raw(), bsp_enc2_raw());
        }
        bsp_iwdg_kick();

        /* Nothing left for this millisecond: sleep until the next interrupt
         * (SysTick at the latest). Interrupts are masked around the test so
         * one arriving in between still wakes WFI instead of being missed;
         * the handler runs right after __enable_irq. */
        __disable_irq();
        if (bsp_millis() == last) {
            __WFI();
        }
        __enable_irq();
    }
}
