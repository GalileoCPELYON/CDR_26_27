#include "sim_robot.h"

#include <cmath>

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

void SimRobot::touch_switches()
{
    for (int side = 0; side < 2; side++) {
        dock_switch_touched[side] = false;
    }
    if (!table.enabled) {
        return;
    }
    double tx, ty, th;
    table_pose(tx, ty, th);
    const double reach = table.trigger_reach;
    for (int side = 0; side < 2; side++) {
        const double across = side == 0 ? table.switch_y : -table.switch_y;
        const double px = tx - table.back * std::cos(th) - across * std::sin(th);
        const double py = ty - table.back * std::sin(th) + across * std::cos(th);
        dock_switch_touched[side] =
            px <= reach || px >= table.length_x - reach || py <= reach || py >= table.width_y - reach;
    }
}

void SimRobot::run_ms(uint32_t ms)
{
    const double dt = 1e-3;
    for (uint32_t k = 0; k < ms; k++) {
        const WheelSpeeds wheels = drive();
        const double radius = geo.drive_wheel_radius_m * drive_radius_scale;
        const double v_l = wheels.left * radius;
        const double v_r = wheels.right * radius;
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
        touch_switches();
        sense(v, w);
    }
}
