// Whole-board simulation on the PC: the board (sim_board.h) on a kinematic
// differential robot. Motor speeds come from the simulated SERVO42D, the robot
// moves exactly as its wheels say unless a table edge or a wall stops it. The
// tests compare the firmware's pose with the ground truth; the host executable
// (host/motors_host.cpp) runs the same robot in real time on a SocketCAN
// interface (ADR-051).
#pragma once

#include <vector>

#include "sim_board.h"

extern "C" {
#include "robot_params.h"
}

// The table's edges, when the robot stands on one: a footprint corner that
// would leave [0, length_x] x [0, width_y] stops the robot there, its drive
// wheels slipping, as a border does (ADR-020: the playing area is the inner
// face of the borders).
// A quarry stack on the table, axis-aligned, as high as its stones.
struct SimStack {
    double x0, y0, x1, y1, height;
};

// The rear limit switches (ADR-065) stand on the rear face at +/-switch_y and
// press when their point comes within trigger_reach of an edge. The gripper's
// ToF sensors (ADR-066) look ahead from tof_ahead of the reference point, at
// the heights of their rows: the stacks stop the robot and whatever is
// higher than a row stops its beam, the borders too below border_height.
struct SimTable {
    bool enabled = false;
    double length_x = 0, width_y = 0;
    double start_x = 0, start_y = 0, start_theta = 0;  // where the robot boots on it
    double front = 0, back = 0, half_width = 0;         // footprint around the reference point
    double switch_y = ROBOT_DOCKING_SWITCH_Y, trigger_reach = ROBOT_DOCKING_TRIGGER_REACH;
    std::vector<SimStack> stacks;
    double tof_ahead = 0, border_height = 0.07;
    double tof_z[3] = {0.055, 0.165, 0.275};
};

class SimRobot : public SimBoard {
public:
    double drive_radius_scale = 1.0; // real drive wheel radius / robot.yaml's
    bool blocked = false;            // pushing against a wall: wheels slip, robot stays
    SimTable table;

    void run_ms(uint32_t ms);                 // advance the simulation

    // Ground truth, in the odometry frame of the boot.
    double x = 0, y = 0, theta = 0;
    // The same on the table, when there is one.
    void table_pose(double &tx, double &ty, double &tth) const;

private:
    bool inside_table(double px, double py, double pth) const;
    void touch_switches();
    void aim_tofs();
};
