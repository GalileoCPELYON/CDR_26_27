// Whole-board simulation on the PC: the real application (core/app.c) runs
// against a differential robot model. Motor speeds come from the simulated
// SERVO42D, the robot moves, the odometry casters turn the simulated encoder
// counters (TIM2 32-bit, TIM4 16-bit, with index pulses), the IMU sees the
// true yaw rate plus a bias. The tests compare the firmware's pose with the
// ground truth; the host executable (host/motors_host.cpp) runs the same
// board in real time on a SocketCAN interface (ADR-051).
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "fake_mks.h"
#include "fake_mpu6050.h"

extern "C" {
#include "core/app.h"
}

struct SimGeometry {
    double drive_wheel_radius_m;
    double drive_separation_m;
    double odo_wheel_diameter_m;
    double odo_separation_m;
    int ticks_per_rev;
};

// The table's edges, when the robot stands on one: a footprint corner that
// would leave [0, length_x] x [0, width_y] stops the robot there, its drive
// wheels slipping, as a border does (ADR-020: the playing area is the inner
// face of the borders).
struct SimTable {
    bool enabled = false;
    double length_x = 0, width_y = 0;
    double start_x = 0, start_y = 0, start_theta = 0;  // where the robot boots on it
    double front = 0, back = 0, half_width = 0;         // footprint around the reference point
};

class SimRobot {
public:
    SimRobot();

    // Configuration before boot().
    app_config_t cfg;
    SimGeometry geo;
    double gyro_bias_dps = 0.4;     // physical bias, unknown to the firmware
    bool hse_ok = true;
    bool can_loop_ok[2] = {true, true};
    double vbat_v = 24.0;
    double vdda_v = 3.29;
    double left_slip = 0.0;          // fraction of the left caster travel lost
    double gyro_scale = 0.0;         // sensitivity error of the simulated MPU6050
    double drive_radius_scale = 1.0; // real drive wheel radius / robot.yaml's
    bool blocked = false;            // pushing against a wall: wheels slip, robot stays
    double caster_scale = 1.0;       // real caster diameter / robot.yaml's
    SimTable table;
    // Wiring as on the robot: which counter the left caster drives and the
    // direction each one counts when the robot moves forward.
    int left_counter = 1;
    int left_counter_sign = 1;
    int right_counter_sign = 1;
    uint16_t boot_id = 0x5A17;       // what the hardware RNG drew at this boot

    FakeMksBus mks;
    FakeMpu6050 mpu;

    void boot();                              // app_init + self-test
    void run_ms(uint32_t ms);                 // advance the simulation
    void command(const std::string &line);    // type on the bench console
    void pi_send(const can_frame_t &f);       // a frame from the Pi on the robot bus

    // Ground truth, in the odometry frame of the boot.
    double x = 0, y = 0, theta = 0;
    // The same on the table, when there is one.
    void table_pose(double &tx, double &ty, double &tth) const;

    app_t app{};
    uint32_t now_ms = 0;
    std::string uart;                        // everything printed
    std::vector<can_frame_t> sys_frames;     // frames sent on the robot bus
    // When set, the robot bus is this port instead of sys_frames: the host
    // executable hands the frames to SocketCAN, refusals included.
    std::function<int(const can_frame_t &)> sys_bus;
    bool led = false;
    uint32_t enc_raw[2] = {0, 0};            // TIM2, TIM4 hardware counters

private:
    static int sys_send(void *ctx, const can_frame_t *f);
    static void uart_write(void *ctx, const char *s, size_t len);
    static void set_led(void *ctx, bool on);
    static bool check_hse(void *ctx);
    static bool check_loop(void *ctx, unsigned bus);
    static bool check_supply(void *ctx, float *vdda, float *vbat);

    bool inside_table(double px, double py, double pth) const;

    double caster_pos_[2] = {0, 0};          // left, right ticks (fractional)
    double counter_pos_[2] = {0, 0};
    can_port_t sys_port_{};
    app_io_t io_{};
};
