#include "sim_robot.h"

#include <cmath>

extern "C" {
#include "robot_params.h"
}

namespace {
constexpr double kPi = 3.14159265358979323846;
}

SimRobot::SimRobot()
{
    cfg = app_default_config();
    geo.drive_wheel_radius_m = ROBOT_DRIVE_WHEEL_RADIUS_M;
    geo.drive_separation_m = ROBOT_DRIVE_WHEEL_SEPARATION_M;
    geo.odo_wheel_diameter_m = ROBOT_ODOM_WHEEL_DIAMETER_M;
    geo.odo_separation_m = ROBOT_ODOM_WHEEL_SEPARATION_M;
    geo.ticks_per_rev = ROBOT_ODOM_TICKS_PER_REV;
    mpu.gyro_dps = {0.0, 0.0, gyro_bias_dps};

    sys_port_.send = &SimRobot::sys_send;
    sys_port_.ctx = this;
    io_.mot_bus = mks.port();
    io_.sys_bus = &sys_port_;
    io_.imu_bus = mpu.bus();
    io_.uart_write = &SimRobot::uart_write;
    io_.set_led = &SimRobot::set_led;
    io_.ctx = this;
    io_.checks.hse_ok = &SimRobot::check_hse;
    io_.checks.can_loopback = &SimRobot::check_loop;
    io_.checks.read_vdda_vbat = &SimRobot::check_supply;
    io_.checks.ctx = this;
}

int SimRobot::sys_send(void *ctx, const can_frame_t *f)
{
    auto *self = static_cast<SimRobot *>(ctx);
    if (self->sys_bus) {
        return self->sys_bus(*f);
    }
    self->sys_frames.push_back(*f);
    return 0;
}
void SimRobot::uart_write(void *ctx, const char *s, size_t len)
{
    static_cast<SimRobot *>(ctx)->uart.append(s, len);
}
void SimRobot::set_led(void *ctx, bool on)
{
    static_cast<SimRobot *>(ctx)->led = on;
}
bool SimRobot::check_hse(void *ctx)
{
    return static_cast<SimRobot *>(ctx)->hse_ok;
}
bool SimRobot::check_loop(void *ctx, unsigned bus)
{
    return static_cast<SimRobot *>(ctx)->can_loop_ok[bus == 2 ? 0 : 1];
}
bool SimRobot::check_supply(void *ctx, float *vdda, float *vbat)
{
    auto *self = static_cast<SimRobot *>(ctx);
    *vdda = static_cast<float>(self->vdda_v);
    *vbat = static_cast<float>(self->vbat_v);
    return true;
}

void SimRobot::boot()
{
    mpu.gyro_dps = {0.0, 0.0, gyro_bias_dps};
    io_.boot_id = boot_id;
    app_init(&app, &cfg, &io_);
    app_selftest(&app, now_ms);
}

void SimRobot::command(const std::string &line)
{
    for (char c : line) {
        app_on_uart_char(&app, c);
    }
    app_on_uart_char(&app, '\r');
}

void SimRobot::pi_send(const can_frame_t &f)
{
    app_on_sys_frame(&app, &f);
}

void SimRobot::table_pose(double &tx, double &ty, double &tth) const
{
    const double c = std::cos(table.start_theta);
    const double s = std::sin(table.start_theta);
    tx = table.start_x + c * x - s * y;
    ty = table.start_y + s * x + c * y;
    tth = table.start_theta + theta;
}

bool SimRobot::inside_table(double px, double py, double pth) const
{
    const double c = std::cos(table.start_theta);
    const double s = std::sin(table.start_theta);
    const double tx = table.start_x + c * px - s * py;
    const double ty = table.start_y + s * px + c * py;
    const double th = table.start_theta + pth;
    for (const double along : {table.front, -table.back}) {
        for (const double across : {table.half_width, -table.half_width}) {
            const double cx = tx + along * std::cos(th) - across * std::sin(th);
            const double cy = ty + along * std::sin(th) + across * std::cos(th);
            if (cx < 0.0 || cx > table.length_x || cy < 0.0 || cy > table.width_y) {
                return false;
            }
        }
    }
    return true;
}

void SimRobot::run_ms(uint32_t ms)
{
    const double dt = 1e-3;
    for (uint32_t k = 0; k < ms; k++) {
        now_ms++;
        // Motors -> drive wheel speeds. The right motor is mirrored on the
        // chassis: a positive shaft speed drives that wheel backwards.
        for (const can_frame_t &f : mks.step(now_ms, dt)) {
            app_on_mot_frame(&app, &f);
        }
        const double w_l = mks.servos[0].rpm / 60.0 * 2 * kPi;
        const double w_r = -mks.servos[1].rpm / 60.0 * 2 * kPi;
        const double radius = geo.drive_wheel_radius_m * drive_radius_scale;
        const double v_l = w_l * radius;
        const double v_r = w_r * radius;
        double v = blocked ? 0.0 : 0.5 * (v_l + v_r);
        double w = blocked ? 0.0 : (v_r - v_l) / geo.drive_separation_m;

        // Ground truth (exact arc integration), unless an edge stops it.
        const double mid = theta + 0.5 * w * dt;
        const double nx = x + v * dt * std::cos(mid);
        const double ny = y + v * dt * std::sin(mid);
        const double nth = theta + w * dt;
        if (table.enabled && !inside_table(nx, ny, nth)) {
            v = 0.0;
            w = 0.0;
        } else {
            x = nx;
            y = ny;
            theta = nth;
        }

        // Casters: travel of each odometry wheel, whose real diameter may
        // differ from the one the firmware was built with.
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
        app_tick(&app, now_ms, enc_raw[0], enc_raw[1]);
    }
}
