// The whole motor board on a PC, without the robot it moves: the real
// application (core/app.c) wired to the simulated SERVO42D, MPU6050 and
// encoder counters (TIM2 32-bit, TIM4 16-bit, with index pulses). Whatever
// moves the robot says, millisecond by millisecond, how its body really moved:
// the kinematic robot of the tests (sim_robot.h) or Gazebo
// (galileo_sim_motors, ADR-054). Both see the same board.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "fake_mks.h"
#include "fake_mpu6050.h"
#include "fake_vl53l4cd.h"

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

// Angular speeds of the two drive wheels, rad/s, positive when they drive the
// robot forward.
struct WheelSpeeds {
    double left = 0.0;
    double right = 0.0;
};

class SimBoard {
public:
    SimBoard();
    virtual ~SimBoard() = default;
    SimBoard(const SimBoard &) = delete;
    SimBoard &operator=(const SimBoard &) = delete;

    // Configuration before boot().
    app_config_t cfg;
    SimGeometry geo;                 // the real robot, robot.yaml by default
    double gyro_bias_dps = 0.4;      // physical bias, unknown to the firmware
    bool hse_ok = true;
    bool can_loop_ok[2] = {true, true};
    double vbat_v = 24.0;
    double vdda_v = 3.29;
    double left_slip = 0.0;          // fraction of the left caster travel lost
    double gyro_scale = 0.0;         // sensitivity error of the simulated MPU6050
    double caster_scale = 1.0;       // real caster diameter / robot.yaml's
    // Wiring as on the robot: which counter the left caster drives and the
    // direction each one counts when the robot moves forward.
    int left_counter = 1;
    int left_counter_sign = 1;
    int right_counter_sign = 1;
    uint16_t boot_id = 0x5A17;       // what the hardware RNG drew at this boot
    // The rear limit switches (ADR-065): fitted or not, then what touches
    // them, set by whatever moves the robot before each millisecond, and
    // their wiring faults: a cut wire reads pressed, a dead lever released.
    bool dock_switches = true;
    bool dock_switch_touched[2] = {false, false};   // left, right
    enum class SwitchFault { None, Cut, Dead };
    SwitchFault dock_switch_fault[2] = {SwitchFault::None, SwitchFault::None};
    // The gripper's ToF sensors (ADR-066): fitted or not; what each sees is
    // set on tofs.sensors[row].range_m by whatever moves the robot.
    bool tof_sensors = true;

    FakeMksBus mks;
    FakeMpu6050 mpu;
    FakeTofBus tofs;

    void boot();                              // app_init + self-test
    void command(const std::string &line);    // type on the bench console
    void pi_send(const can_frame_t &f);       // a frame from the Pi on the robot bus

    // One millisecond, in two halves. First the motors answer the firmware
    // and ramp: the drive wheels turn at the returned speeds during that
    // millisecond. Then the body's true motion over it, forward speed v (m/s)
    // and yaw rate w (rad/s), turns the casters and the gyro, and the
    // firmware ticks.
    WheelSpeeds drive();
    void sense(double v, double w);
    // The speeds the firmware last asked of the motors, ramps aside.
    WheelSpeeds commanded() const;

    app_t app{};
    uint32_t now_ms = 0;
    std::string uart;                        // everything printed
    std::vector<can_frame_t> sys_frames;     // frames sent on the robot bus
    // When set, the robot bus is this port instead of sys_frames: the host
    // executable and Gazebo hand the frames to their bus, refusals included.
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
    static bool read_dock_switch(void *ctx, unsigned side);
    static void enable_tof(void *ctx, unsigned row, bool on);
    WheelSpeeds wheel_speeds(double left_rpm, double right_rpm) const;

    double caster_pos_[2] = {0, 0};          // left, right ticks (fractional)
    double counter_pos_[2] = {0, 0};
    can_port_t sys_port_{};
    app_io_t io_{};
};
