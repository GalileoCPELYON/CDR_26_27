// The actuator board on a PC: lib/core with its mechanisms simulated, for the
// scenario tests and actuators_host (ADR-069). The lift is a carriage the
// step generator moves, its bottom switch pressed at and below zero; the
// TMC2209 and the AX-12A answer on their lines; pumps and valves are outputs.
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "fake_ax12.h"
#include "fake_tmc2209.h"

extern "C" {
#include "core/app.h"
}

class SimBoard {
public:
    // lift_mm: where the carriage stands at power-up, above the switch.
    explicit SimBoard(double lift_mm = 12.0, uint16_t boot_id = 0x1234);
    SimBoard(const SimBoard &) = delete;
    SimBoard &operator=(const SimBoard &) = delete;

    void start();                 // app_init + app_selftest, at now
    void run_ms(uint32_t ms);
    void pi_send(const can_frame_t &f);
    void command(const std::string &line);

    // Mechanisms.
    double lift_mm() const;       // carriage above the switch's trigger point
    bool switch_pressed() const;
    bool switch_cut = false;      // the NC wire cut: reads pressed
    bool switch_dead = false;     // never presses (unplugged NO, broken lever)
    double lift_lost_mm = 0.0;    // the carriage slips by this, once (lost steps)

    app_t app{};
    uint32_t now = 0;
    FakeTmc2209 tmc;
    FakeAx12 ax12;
    bool pump[VACUUM_CIRCUITS] = {};
    bool valve[VACUUM_CIRCUITS] = {};
    unsigned pump_starts[VACUUM_CIRCUITS] = {};
    std::vector<uint32_t> pump_start_ms;
    bool enabled = false;
    int32_t count = 0;            // the step generator's position
    int32_t rate = 0;
    int32_t limit = 0;
    double carriage_steps = 0.0;  // true position, steps above the trigger point
    std::vector<can_frame_t> sys_frames;
    std::function<int(const can_frame_t &)> sys_bus;  // replaces the capture when set
    std::string uart;
    uint16_t boot_id;
    bool hse = true;
    bool loopback = true;
    supply_raw_t supply{1500, 1650, 2700, 2611};  // 3.3 V VDDA, 23.9 V, 12.0 V

    // Callbacks of app_io_t.
    static int can_send(void *ctx, const can_frame_t *f);
    static void tmc_write(void *ctx, const uint8_t *d, size_t n);
    static void ax12_write(void *ctx, const uint8_t *d, size_t n);

private:
    double frac_ = 0.0;
    can_port_t sys_port_{};
    byte_port_t tmc_port_{};
    byte_port_t ax12_port_{};
};
