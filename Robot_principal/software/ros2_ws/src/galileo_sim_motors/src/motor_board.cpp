// Copyright 2026 Équipe Galileo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The motor board in Gazebo (ADR-054): lib/core of the G473 firmware,
// unchanged, ticked once per simulated millisecond. It drives the two wheel
// joints of the model at the speeds of its simulated SERVO42D, reads the
// casters and the gyro from the chassis' true motion, and talks to
// galileo_hal_can on the simulated robot bus (datagram_bus.h of the
// firmware's common host code).
//
// <plugin filename="galileo_motor_board_system" name="galileo_sim_motors::MotorBoard">
//   <left_joint>left_wheel_joint</left_joint>    positive turns drive forward
//   <right_joint>right_wheel_joint</right_joint>
//   <bus>galileo-motors-1a2b</bus>               the robot bus, see datagram_bus.h
//   <command_topic>/sim/cmd_vel</command_topic>  gz.msgs.Twist the motors are asked for
//   <caster_scale>1.0</caster_scale>             real caster diameter / robot.yaml's
//   <caster_separation_scale>1.0</caster_separation_scale>
//   <gyro_scale>0.0</gyro_scale>                 sensitivity error of the MPU6050
//   <gyro_bias_dps>0.4</gyro_bias_dps>
//   <left_switch>dock_switch_left</left_switch>  collisions of the chassis whose
//   <right_switch>dock_switch_right</right_switch> contacts press the rear switches
//   <tof_link>lift</tof_link>                    the gripper's ToF sensors ride on it,
//   <tof_x>0.005</tof_x>                         their lenses this far ahead of its origin,
//   <tof_z>-0.11 0.0 0.11</tof_z>                at these heights from it, low row first
//   <stone_size>0.32 0.11 0.11</stone_size>      the boxes models named *_stone_* are
//   <table>3 2 0.07</table>                      length, width, border height
// </plugin>
//
// Time: the firmware runs on simulated time only. After each physics step it
// catches up, one app_tick per millisecond the step lasted, with the casters
// and the gyro following the chassis' motion over that step at constant speed.
// The wheel speeds it reached are applied over the next step: actuation lags
// sensing by one physics step, as a bus and a driver do on the robot.
//
// The rear limit switches (ADR-065) are the levers' collisions: whatever the
// physics finds touching one presses it, a table border as well as an
// opponent's flank, read over the step the firmware catches up on.
//
// The gripper's ToF sensors (ADR-066) are three horizontal beams from the
// plate, cast without rendering: against the stones (boxes of the models
// named *_stone_*, wherever the physics put them) and, below the borders'
// height, against the table edges. Opponents and the Graal are not seen.

#include <gz/msgs/twist.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

// The firmware's host code keeps its headers flat, as its own tests include them.
#include "datagram_bus.h"  // NOLINT(build/include_subdir)
#include "sim_board.h"  // NOLINT(build/include_subdir)

namespace galileo_sim_motors
{

namespace
{

double normalize(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

class MotorBoard
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    const gz::sim::Model model(entity);
    left_ = model.JointByName(ecm, sdf->Get<std::string>("left_joint"));
    right_ = model.JointByName(ecm, sdf->Get<std::string>("right_joint"));
    body_ = model.CanonicalLink(ecm);
    if (left_ == gz::sim::kNullEntity || right_ == gz::sim::kNullEntity ||
      body_ == gz::sim::kNullEntity)
    {
      gzerr << "MotorBoard: wheel joints or canonical link missing from the model\n";
      return;
    }
    const auto bus_name = sdf->Get<std::string>("bus");
    try {
      bus_ = std::make_unique<DatagramBus>(bus_name);
    } catch (const std::exception & error) {
      gzerr << "MotorBoard: " << error.what() << "\n";
      return;
    }
    board_.caster_scale = sdf->Get<double>("caster_scale", 1.0).first;
    board_.geo.odo_separation_m *= sdf->Get<double>("caster_separation_scale", 1.0).first;
    board_.gyro_scale = sdf->Get<double>("gyro_scale", 0.0).first;
    board_.gyro_bias_dps = sdf->Get<double>("gyro_bias_dps", board_.gyro_bias_dps).first;
    tof_link_ = model.LinkByName(ecm, sdf->Get<std::string>("tof_link", "").first);
    tof_x_ = sdf->Get<double>("tof_x", 0.0).first;
    tof_z_ = sdf->Get<gz::math::Vector3d>("tof_z", gz::math::Vector3d::Zero).first;
    stone_size_ = sdf->Get<gz::math::Vector3d>("stone_size", gz::math::Vector3d::Zero).first;
    table_ = sdf->Get<gz::math::Vector3d>("table", gz::math::Vector3d::Zero).first;
    if (tof_link_ == gz::sim::kNullEntity) {
      gzwarn << "MotorBoard: no tof_link: every approach stops on a stall\n";
      board_.tof_sensors = false;
    }
    // The physics fills the contacts of a collision that holds this component.
    const char * const tags[2] = {"left_switch", "right_switch"};
    for (int side = 0; side < 2; ++side) {
      switches_[side] = collision_named(ecm, sdf->Get<std::string>(tags[side], "").first);
      if (switches_[side] == gz::sim::kNullEntity) {
        gzwarn << "MotorBoard: no " << tags[side] << " collision: every docking is sensorless\n";
        board_.dock_switches = false;
        continue;
      }
      ecm.CreateComponent(switches_[side], gz::sim::components::ContactSensorData());
    }
    // The board draws it from its hardware RNG at every boot.
    std::random_device rng;
    board_.boot_id = static_cast<uint16_t>(1u + rng() % 0xFFFFu);
    board_.sys_bus = [this](const can_frame_t & frame) {return bus_->send(frame);};
    command_ = node_.Advertise<gz::msgs::Twist>(sdf->Get<std::string>("command_topic"));
    board_.boot();
    flush_console();
    gzmsg << "MotorBoard: firmware booted on bus " << bus_name << "\n";
    configured_ = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_ || info.paused) {
      return;
    }
    ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(left_, {wheels_.left});
    ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(right_, {wheels_.right});
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_ || info.paused) {
      return;
    }
    const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(info.simTime).count();
    const gz::math::Pose3d pose = gz::sim::worldPose(body_, ecm);
    if (!started_) {
      // The board's uptime starts with its first simulated millisecond.
      started_ = true;
      origin_ms_ = now;
      last_ = pose;
      return;
    }
    const int64_t steps = now - origin_ms_ - static_cast<int64_t>(board_.now_ms);
    if (steps <= 0) {
      return;
    }
    // The chassis' motion over the physics step, at constant speed: forward
    // along its mean heading, and its yaw.
    const double dt = static_cast<double>(steps) * 1e-3;
    const double yaw = normalize(pose.Rot().Yaw() - last_.Rot().Yaw());
    const double mean = last_.Rot().Yaw() + 0.5 * yaw;
    const auto moved = pose.Pos() - last_.Pos();
    const double v = (moved.X() * std::cos(mean) + moved.Y() * std::sin(mean)) / dt;
    const double w = yaw / dt;
    last_ = pose;

    can_frame_t frame{};
    while (bus_->receive(frame)) {
      board_.pi_send(frame);
    }
    for (int side = 0; side < 2; ++side) {
      const auto * contacts = switches_[side] == gz::sim::kNullEntity ? nullptr :
        ecm.Component<gz::sim::components::ContactSensorData>(switches_[side]);
      board_.dock_switch_touched[side] = contacts != nullptr && contacts->Data().contact_size() > 0;
    }
    aim_tofs(ecm);
    for (int64_t k = 0; k < steps; ++k) {
      wheels_ = board_.drive();
      board_.sense(v, w);
    }
    publish_command();
    flush_console();
  }

private:
  // The chassis collision a lever is: the URDF converter lumps the fixed
  // joints into the canonical link and decorates the name it was given.
  gz::sim::Entity collision_named(
    const gz::sim::EntityComponentManager & ecm, const std::string & name) const
  {
    if (name.empty()) {
      return gz::sim::kNullEntity;
    }
    for (const auto collision : gz::sim::Link(body_).Collisions(ecm)) {
      const auto * label = ecm.Component<gz::sim::components::Name>(collision);
      if (label != nullptr && label->Data().find(name) != std::string::npos) {
        return collision;
      }
    }
    return gz::sim::kNullEntity;
  }

  // The three beams of the gripper's ToF sensors, over the stones and borders.
  void aim_tofs(const gz::sim::EntityComponentManager & ecm)
  {
    if (tof_link_ == gz::sim::kNullEntity) {
      return;
    }
    std::vector<gz::math::Pose3d> stones;
    ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
      [&](const gz::sim::Entity & entity, const gz::sim::components::Model *,
      const gz::sim::components::Name * name) {
        if (name->Data().find("_stone_") != std::string::npos) {
          stones.push_back(gz::sim::worldPose(entity, ecm));
        }
        return true;
      });
    const gz::math::Pose3d plate = gz::sim::worldPose(tof_link_, ecm);
    const double yaw = plate.Rot().Yaw();
    const gz::math::Vector3d along(std::cos(yaw), std::sin(yaw), 0.0);
    const double heights[3] = {tof_z_.X(), tof_z_.Y(), tof_z_.Z()};
    for (unsigned row = 0; row < FakeTofBus::kRows; ++row) {
      const gz::math::Vector3d lens = plate.Pos() + plate.Rot().RotateVector(
        gz::math::Vector3d(tof_x_, 0.0, heights[row]));
      double best = std::numeric_limits<double>::infinity();
      for (const auto & stone : stones) {
        best = std::min(best, ray_box(lens, along, stone));
      }
      if (lens.Z() < table_.Z()) {
        // Leaving the table's inner rectangle, under the borders' tops.
        if (along.X() > 1e-9) {best = std::min(best, (table_.X() - lens.X()) / along.X());}
        if (along.X() < -1e-9) {best = std::min(best, -lens.X() / along.X());}
        if (along.Y() > 1e-9) {best = std::min(best, (table_.Y() - lens.Y()) / along.Y());}
        if (along.Y() < -1e-9) {best = std::min(best, -lens.Y() / along.Y());}
      }
      board_.tofs.sensors[row].range_m = std::isfinite(best) ? best : std::nan("");
    }
  }

  // Distance along a unit ray to a stone's box, infinite if it misses.
  double ray_box(
    const gz::math::Vector3d & origin, const gz::math::Vector3d & direction,
    const gz::math::Pose3d & box) const
  {
    const gz::math::Vector3d o = box.Rot().RotateVectorReverse(origin - box.Pos());
    const gz::math::Vector3d d = box.Rot().RotateVectorReverse(direction);
    double t0 = 0.0;
    double t1 = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
      const double half = stone_size_[k] / 2.0;
      if (std::abs(d[k]) < 1e-12) {
        if (std::abs(o[k]) > half) {
          return std::numeric_limits<double>::infinity();
        }
        continue;
      }
      double a = (-half - o[k]) / d[k];
      double b = (half - o[k]) / d[k];
      if (a > b) {
        std::swap(a, b);
      }
      t0 = std::max(t0, a);
      t1 = std::min(t1, b);
      if (t0 > t1) {
        return std::numeric_limits<double>::infinity();
      }
    }
    return t0;
  }

  // What the firmware asks of the motors, as the chassis twist it means.
  void publish_command()
  {
    const WheelSpeeds asked = board_.commanded();
    const double radius = board_.geo.drive_wheel_radius_m;
    gz::msgs::Twist message;
    message.mutable_linear()->set_x(0.5 * radius * (asked.left + asked.right));
    message.mutable_angular()->set_z(
      radius * (asked.right - asked.left) / board_.geo.drive_separation_m);
    command_.Publish(message);
  }

  // The console J4, line by line on the server's output.
  void flush_console()
  {
    std::string::size_type end;
    while ((end = board_.uart.find('\n')) != std::string::npos) {
      std::string line = board_.uart.substr(0, end);
      board_.uart.erase(0, end + 1);
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      std::printf("[motors] %s\n", line.c_str());
    }
    std::fflush(stdout);
  }

  SimBoard board_;
  std::unique_ptr<DatagramBus> bus_;
  gz::sim::Entity left_{gz::sim::kNullEntity};
  gz::sim::Entity right_{gz::sim::kNullEntity};
  gz::sim::Entity body_{gz::sim::kNullEntity};
  gz::sim::Entity switches_[2]{gz::sim::kNullEntity, gz::sim::kNullEntity};
  gz::sim::Entity tof_link_{gz::sim::kNullEntity};
  double tof_x_{0.0};
  gz::math::Vector3d tof_z_;
  gz::math::Vector3d stone_size_;
  gz::math::Vector3d table_;
  WheelSpeeds wheels_;
  gz::math::Pose3d last_;
  int64_t origin_ms_{0};
  bool started_{false};
  bool configured_{false};
  gz::transport::Node node_;
  gz::transport::Node::Publisher command_;
};

}  // namespace galileo_sim_motors

GZ_ADD_PLUGIN(
  galileo_sim_motors::MotorBoard, gz::sim::System,
  galileo_sim_motors::MotorBoard::ISystemConfigure,
  galileo_sim_motors::MotorBoard::ISystemPreUpdate,
  galileo_sim_motors::MotorBoard::ISystemPostUpdate)
