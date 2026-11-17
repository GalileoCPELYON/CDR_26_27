#include "sim_board.h"

#include <cmath>

extern "C" {
#include "core/board_config.h"
}

namespace {

SimBoard &board(void *ctx)
{
    return *static_cast<SimBoard *>(ctx);
}

void uart_write(void *ctx, const char *s, size_t n)
{
    board(ctx).uart.append(s, n);
}

void stepper_run(void *ctx, int32_t rate, int32_t limit)
{
    board(ctx).rate = rate;
    board(ctx).limit = limit;
}

int32_t stepper_position(void *ctx)
{
    return board(ctx).count;
}

void stepper_zero(void *ctx)
{
    board(ctx).count = 0;
}

void stepper_enable(void *ctx, bool on)
{
    board(ctx).enabled = on;
}

bool bottom_switch(void *ctx)
{
    return board(ctx).switch_pressed();
}

void set_pump(void *ctx, unsigned i, bool on)
{
    SimBoard &b = board(ctx);
    if (on && !b.pump[i]) {
        b.pump_starts[i]++;
        b.pump_start_ms.push_back(b.now);
    }
    b.pump[i] = on;
}

void set_valve(void *ctx, unsigned i, bool on)
{
    board(ctx).valve[i] = on;
}

bool read_supply(void *ctx, supply_raw_t *raw)
{
    *raw = board(ctx).supply;
    return true;
}

bool hse_ok(void *ctx)
{
    return board(ctx).hse;
}

bool can_loopback(void *ctx)
{
    return board(ctx).loopback;
}

}  // namespace

SimBoard::SimBoard(double lift_mm, uint16_t id) : boot_id(id)
{
    carriage_steps = lift_mm / 1000.0 * static_cast<double>(LIFT_STEPS_PER_M);
    tmc.power_cycle();
}

int SimBoard::can_send(void *ctx, const can_frame_t *f)
{
    SimBoard &b = board(ctx);
    if (b.sys_bus) {
        return b.sys_bus(*f);
    }
    b.sys_frames.push_back(*f);
    return 0;
}

void SimBoard::tmc_write(void *ctx, const uint8_t *d, size_t n)
{
    board(ctx).tmc.receive(d, n);
}

void SimBoard::ax12_write(void *ctx, const uint8_t *d, size_t n)
{
    board(ctx).ax12.receive(d, n);
}

double SimBoard::lift_mm() const
{
    return carriage_steps / static_cast<double>(LIFT_STEPS_PER_M) * 1000.0;
}

bool SimBoard::switch_pressed() const
{
    if (switch_cut) {
        return true;
    }
    return !switch_dead && carriage_steps <= 0.0;
}

void SimBoard::start()
{
    sys_port_ = {can_send, this};
    tmc_port_ = {tmc_write, this};
    ax12_port_ = {ax12_write, this};
    app_io_t io{};
    io.sys_bus = &sys_port_;
    io.tmc_uart = &tmc_port_;
    io.ax12_uart = &ax12_port_;
    io.boot_id = boot_id;
    io.uart_write = uart_write;
    io.set_led = nullptr;
    io.stepper_run = stepper_run;
    io.stepper_position = stepper_position;
    io.stepper_zero = stepper_zero;
    io.stepper_enable = stepper_enable;
    io.bottom_switch = bottom_switch;
    io.pump = set_pump;
    io.valve = set_valve;
    io.read_supply = read_supply;
    io.ctx = this;
    io.checks.hse_ok = hse_ok;
    io.checks.can_loopback = can_loopback;
    io.checks.ctx = this;
    app_config_t cfg = app_default_config();
    app_init(&app, &cfg, &io, now);
    app_selftest(&app);
}

void SimBoard::pi_send(const can_frame_t &f)
{
    app_on_sys_frame(&app, &f);
}

void SimBoard::command(const std::string &line)
{
    app_execute(&app, line.c_str());
}

void SimBoard::run_ms(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        while (!tmc.rx.empty()) {
            app_on_tmc_byte(&app, tmc.rx.front());
            tmc.rx.pop_front();
        }
        while (!ax12.rx.empty()) {
            app_on_ax12_byte(&app, ax12.rx.front());
            ax12.rx.pop_front();
        }
        now++;
        app_tick(&app, now);
        // The step generator for one millisecond, never past its limit.
        if (enabled && rate != 0) {
            frac_ += std::abs(rate) * 0.001;
            while (frac_ >= 1.0 && count != limit) {
                frac_ -= 1.0;
                const int dir = rate > 0 ? 1 : -1;
                if ((dir > 0 && count >= limit) || (dir < 0 && count <= limit)) {
                    break;
                }
                count += dir;
                // A carriage at the bottom stops on its frame; its steps are lost.
                if (dir > 0 || carriage_steps > -0.002 * LIFT_STEPS_PER_M) {
                    carriage_steps += dir;
                }
            }
            if (count == limit) {
                frac_ = 0.0;
            }
        } else {
            frac_ = 0.0;
        }
        if (lift_lost_mm != 0.0) {
            carriage_steps -= lift_lost_mm / 1000.0 * static_cast<double>(LIFT_STEPS_PER_M);
            lift_lost_mm = 0.0;
        }
        ax12.advance(0.001);
    }
}
