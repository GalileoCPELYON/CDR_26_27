#include "sim_board.h"

#include <algorithm>
#include <cmath>

extern "C" {
#include "robot_params.h"
}

namespace {
constexpr double kPi = 3.14159265358979323846;
}

SimBoard::SimBoard()
{
    cfg = app_default_config();
    geo.drive_wheel_radius_m = ROBOT_DRIVE_WHEEL_RADIUS_M;
    geo.drive_separation_m = ROBOT_DRIVE_WHEEL_SEPARATION_M;
    geo.odo_wheel_diameter_m = ROBOT_ODOM_WHEEL_DIAMETER_M;
    geo.odo_separation_m = ROBOT_ODOM_WHEEL_SEPARATION_M;
    geo.ticks_per_rev = ROBOT_ODOM_TICKS_PER_REV;
    mpu.gyro_dps = {0.0, 0.0, gyro_bias_dps};

    sys_port_.send = &SimBoard::sys_send;
    sys_port_.ctx = this;
    io_.mot_bus = mks.port();
    io_.sys_bus = &sys_port_;
    io_.imu_bus = mpu.bus();
    io_.uart_write = &SimBoard::uart_write;
    io_.set_led = &SimBoard::set_led;
    io_.ctx = this;
    io_.checks.hse_ok = &SimBoard::check_hse;
    io_.checks.can_loopback = &SimBoard::check_loop;
    io_.checks.read_vdda_vbat = &SimBoard::check_supply;
    io_.checks.ctx = this;
}

bool SimBoard::read_dock_switch(void *ctx, unsigned side)
{
    const auto *self = static_cast<const SimBoard *>(ctx);
    switch (self->dock_switch_fault[side]) {
    case SwitchFault::Cut:
        return true;
    case SwitchFault::Dead:
        return false;
    case SwitchFault::None:
    default:
        return self->dock_switch_touched[side];
    }
}

void SimBoard::enable_tof(void *ctx, unsigned row, bool on)
{
    static_cast<SimBoard *>(ctx)->tofs.enable(row, on);
}

int SimBoard::sys_send(void *ctx, const can_frame_t *f)
{
    auto *self = static_cast<SimBoard *>(ctx);
    if (self->sys_bus) {
        return self->sys_bus(*f);
    }
    self->sys_frames.push_back(*f);
    return 0;
}
void SimBoard::uart_write(void *ctx, const char *s, size_t len)
{
    static_cast<SimBoard *>(ctx)->uart.append(s, len);
}
void SimBoard::set_led(void *ctx, bool on)
{
    static_cast<SimBoard *>(ctx)->led = on;
}
bool SimBoard::check_hse(void *ctx)
{
    return static_cast<SimBoard *>(ctx)->hse_ok;
}
bool SimBoard::check_loop(void *ctx, unsigned bus)
{
    return static_cast<SimBoard *>(ctx)->can_loop_ok[bus == 2 ? 0 : 1];
}
bool SimBoard::check_supply(void *ctx, float *vdda, float *vbat)
{
    auto *self = static_cast<SimBoard *>(ctx);
    *vdda = static_cast<float>(self->vdda_v);
    *vbat = static_cast<float>(self->vbat_v);
    return true;
}

void SimBoard::boot()
{
    mpu.gyro_dps = {0.0, 0.0, gyro_bias_dps};
    io_.boot_id = boot_id;
    io_.dock_switch = dock_switches ? &SimBoard::read_dock_switch : nullptr;
    io_.tof_bus = tof_sensors ? tofs.bus() : nullptr;
    io_.tof_enable = tof_sensors ? &SimBoard::enable_tof : nullptr;
    app_init(&app, &cfg, &io_);
    app_selftest(&app, now_ms);
}

void SimBoard::command(const std::string &line)
{
    for (char c : line) {
        app_on_uart_char(&app, c);
    }
    app_on_uart_char(&app, '\r');
}

void SimBoard::pi_send(const can_frame_t &f)
{
    app_on_sys_frame(&app, &f);
}

// The right motor is mirrored on the chassis: a positive shaft speed drives
// that wheel backwards.
WheelSpeeds SimBoard::wheel_speeds(double left_rpm, double right_rpm) const
{
    return {left_rpm / 60.0 * 2 * kPi, -right_rpm / 60.0 * 2 * kPi};
}

WheelSpeeds SimBoard::drive()
{
    now_ms++;
    for (const can_frame_t &f : mks.step(now_ms, 1e-3)) {
        app_on_mot_frame(&app, &f);
    }
    return wheel_speeds(mks.servos[0].rpm, mks.servos[1].rpm);
}

WheelSpeeds SimBoard::commanded() const
{
    const auto target = [](const FakeServo &s) { return s.enabled ? s.target_rpm : 0.0; };
    return wheel_speeds(target(mks.servos[0]), target(mks.servos[1]));
}

void SimBoard::sense(double v, double w)
{
    const double dt = 1e-3;
    // Casters: travel of each odometry wheel, whose real diameter may differ
    // from the one the firmware was built with.
    const double ticks_per_m = geo.ticks_per_rev / (kPi * geo.odo_wheel_diameter_m * caster_scale);
    const double d_left = (v - w * geo.odo_separation_m / 2) * dt * (1.0 - left_slip);
    const double d_right = (v + w * geo.odo_separation_m / 2) * dt;
    caster_pos_[0] += d_left * ticks_per_m;
    caster_pos_[1] += d_right * ticks_per_m;

    // Wiring: casters to counters, with their counting direction.
    const int left_idx = left_counter == 2 ? 1 : 0;
    const double before[2] = {counter_pos_[0], counter_pos_[1]};
    counter_pos_[left_idx] = left_counter_sign * caster_pos_[0];
    counter_pos_[1 - left_idx] = right_counter_sign * caster_pos_[1];
    enc_raw[0] = static_cast<uint32_t>(static_cast<int64_t>(std::floor(counter_pos_[0])));
    enc_raw[1] = static_cast<uint32_t>(static_cast<int64_t>(std::floor(counter_pos_[1]))) & 0xFFFFu;

    // Index pulse once per revolution of each caster.
    for (int ch = 0; ch < 2; ch++) {
        const double rev_before = std::floor(before[ch] / geo.ticks_per_rev);
        const double rev_after = std::floor(counter_pos_[ch] / geo.ticks_per_rev);
        if (rev_before != rev_after) {
            const double edge = std::max(rev_before, rev_after) * geo.ticks_per_rev;
            uint32_t raw = static_cast<uint32_t>(static_cast<int64_t>(edge));
            if (ch == 1) {
                raw &= 0xFFFFu;
            }
            app_on_index(&app, static_cast<unsigned>(ch + 1), raw);
        }
    }

    mpu.gyro_dps = {0.0, 0.0, w * (1.0 + gyro_scale) * 180.0 / kPi + gyro_bias_dps};
    tofs.step_ms();
    app_tick(&app, now_ms, enc_raw[0], enc_raw[1]);
}
