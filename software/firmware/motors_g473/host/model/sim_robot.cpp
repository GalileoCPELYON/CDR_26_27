#include "sim_robot.h"

#include <algorithm>
#include <cmath>

void SimRobot::table_pose(double &tx, double &ty, double &tth) const
{
    const double c = std::cos(table.start_theta);
    const double s = std::sin(table.start_theta);
    tx = table.start_x + c * x - s * y;
    ty = table.start_y + s * x + c * y;
    tth = table.start_theta + theta;
}

namespace {
// Distance along (dx, dy) from (px, py) to the box, infinite if missed.
double ray_box(double px, double py, double dx, double dy, const SimStack &b)
{
    double t0 = 0.0, t1 = INFINITY;
    const double o[2] = {px, py}, d[2] = {dx, dy}, lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
    for (int k = 0; k < 2; k++) {
        if (std::abs(d[k]) < 1e-12) {
            if (o[k] < lo[k] || o[k] > hi[k]) {
                return INFINITY;
            }
            continue;
        }
        double a = (lo[k] - o[k]) / d[k], c = (hi[k] - o[k]) / d[k];
        if (a > c) {
            std::swap(a, c);
        }
        t0 = std::max(t0, a);
        t1 = std::min(t1, c);
        if (t0 > t1) {
            return INFINITY;
        }
    }
    return t0;
}
}  // namespace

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
            for (const SimStack &b : table.stacks) {
                if (cx > b.x0 && cx < b.x1 && cy > b.y0 && cy < b.y1) {
                    return false;
                }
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

void SimRobot::aim_tofs()
{
    if (!table.enabled) {
        return;
    }
    double tx, ty, th;
    table_pose(tx, ty, th);
    const double dx = std::cos(th), dy = std::sin(th);
    const double px = tx + table.tof_ahead * dx, py = ty + table.tof_ahead * dy;
    for (unsigned row = 0; row < FakeTofBus::kRows; row++) {
        double best = INFINITY;
        for (const SimStack &b : table.stacks) {
            if (table.tof_z[row] < b.height) {
                best = std::min(best, ray_box(px, py, dx, dy, b));
            }
        }
        if (table.tof_z[row] < table.border_height) {
            // Leaving [0, L] x [0, W].
            if (dx > 0) best = std::min(best, (table.length_x - px) / dx);
            if (dx < 0) best = std::min(best, -px / dx);
            if (dy > 0) best = std::min(best, (table.width_y - py) / dy);
            if (dy < 0) best = std::min(best, -py / dy);
        }
        tofs.sensors[row].range_m = std::isfinite(best) ? best : std::nan("");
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
        aim_tofs();
        sense(v, w);
    }
}
