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

// The actuator board in Gazebo (ADR-070): lib/core of the G0B1 firmware,
// unchanged, ticked once per simulated millisecond, over the simulated
// mechanisms of its host tests (host/model): the lift's stepper and bottom
// switch, the TMC2209 and the AX-12A. It publishes where those mechanisms
// are, for the gripper's joints to follow, and what each suction circuit's
// pump and valve do, for the cups; it talks to galileo_hal_can
// (can_actuators) on its own simulated robot bus (datagram_bus.h of the
// firmware's common host code).
//
// <plugin filename="galileo_actuator_board_system" name="galileo_sim_actuators::ActuatorBoard">
//   <bus>galileo-actuators-1a2b</bus>            the robot bus, see datagram_bus.h
//   <lift_joint>suction_lift_joint</lift_joint>  0 = the switch's trigger point
//   <lift_topic>/sim/actuators/lift</lift_topic> gz.msgs.Double, the carriage, m
//   <plate_joint>suction_plate_joint</plate_joint> 0 = rows lying across
//   <plate_topic>/sim/actuators/plate</plate_topic> the horn, rad
//   <circuit>/sim/actuators/vacuum_low_left</circuit>   six, V1 to V6
//   ...
// </plugin>
//
// Time: as the motor board's (ADR-054), the firmware runs on simulated time
// only, one app_tick per millisecond each physics step lasted, caught up after
// the step; the joints follow over the next steps.
//
// The mechanisms: the board's model is the truth of the stepper and of the
// servo, both at 0 at power-up, where the model's joints start. The lift
// joint follows the carriage the steps put it at, through a position
// controller, and the lift's switch is the model's: a lift the physics holds
// back does not lose steps here, it lags. The AX-12A, limp until its first
// command, reads where the plate joint is; under torque, the joint follows
// its horn.
//
// The lift's stop: unpowered at boot, the carriage falls onto its joint's
// lower stop, a few millimetres under the switch. Resting there, a joint
// driven in velocity no longer obeys DART, the stop's constraint taking the
// place of the command, until something shakes it off. The joint is lifted
// off its stop, to the carriage, whenever it rests on it while the carriage
// stands above: the carriage never goes that low.
//
// The suction circuits: a running pump sucks (1.0), an open valve vents (0.0),
// both off hold (0.5), on the topics galileo_simulation::Suction reads.
//
// Each output is sent when it changes: the joints' controllers and the cups
// keep the last one.

#include <gz/msgs/double.pb.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <random>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocityReset.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

// The firmware's host code keeps its headers flat, as its own tests include them.
#include "datagram_bus.h"  // NOLINT(build/include_subdir)
#include "sim_board.h"  // NOLINT(build/include_subdir)

extern "C" {
#include "core/board_config.h"
}

namespace galileo_sim_actuators
{

namespace
{

// What a circuit's pump and valve make of its cups, in Suction's unit.
constexpr double kSucks = 1.0;
constexpr double kHolds = 0.5;
constexpr double kVents = 0.0;
// A lift joint this close to its lower stop rests on it.
constexpr double kOnStop = 1e-4;

double plate_angle(double ticks)
{
  return (ticks - AX12_ZERO_TICKS) * AX12_DIRECTION * AX12_RAD_PER_TICK;
}

double plate_ticks(double angle)
{
  return AX12_ZERO_TICKS + angle / (AX12_DIRECTION * AX12_RAD_PER_TICK);
}

// One output of the board, sent when its value changes.
class Output
{
public:
  void advertise(gz::transport::Node & node, const std::string & topic)
  {
    publisher_ = node.Advertise<gz::msgs::Double>(topic);
  }

  void send(double value)
  {
    if (sent_ && value == last_) {
      return;
    }
    gz::msgs::Double message;
    message.set_data(value);
    if (publisher_.Publish(message)) {
      sent_ = true;
      last_ = value;
    }
  }

private:
  gz::transport::Node::Publisher publisher_;
  double last_{0.0};
  bool sent_{false};
};

}  // namespace

class ActuatorBoard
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
    lift_joint_ = model.JointByName(ecm, sdf->Get<std::string>("lift_joint"));
    plate_joint_ = model.JointByName(ecm, sdf->Get<std::string>("plate_joint"));
    const auto * axis = ecm.Component<gz::sim::components::JointAxis>(lift_joint_);
    if (axis == nullptr || plate_joint_ == gz::sim::kNullEntity) {
      gzerr << "ActuatorBoard: lift or plate joint missing from the model\n";
      return;
    }
    lift_stop_ = axis->Data().Lower();
    // The physics fills a joint's position once it holds the component.
    for (const auto joint : {lift_joint_, plate_joint_}) {
      if (ecm.Component<gz::sim::components::JointPosition>(joint) == nullptr) {
        ecm.CreateComponent(joint, gz::sim::components::JointPosition());
      }
    }
    lift_.advertise(node_, sdf->Get<std::string>("lift_topic"));
    plate_.advertise(node_, sdf->Get<std::string>("plate_topic"));
    unsigned count = 0;
    for (auto element = sdf->FindElement("circuit"); element != nullptr;
      element = element->GetNextElement("circuit"))
    {
      if (count < VACUUM_CIRCUITS) {
        circuits_[count].advertise(node_, element->Get<std::string>());
      }
      ++count;
    }
    if (count != VACUUM_CIRCUITS) {
      gzerr << "ActuatorBoard: " << count << " circuits named, the board drives " <<
        VACUUM_CIRCUITS << "\n";
      return;
    }
    const auto bus_name = sdf->Get<std::string>("bus");
    try {
      bus_ = std::make_unique<DatagramBus>(bus_name);
    } catch (const std::exception & error) {
      gzerr << "ActuatorBoard: " << error.what() << "\n";
      return;
    }
    // The G0B1 draws it from its unique ID and ADC noise at every boot.
    std::random_device rng;
    board_ = std::make_unique<SimBoard>(0.0, static_cast<uint16_t>(1u + rng() % 0xFFFFu));
    board_->ax12.position = plate_ticks(0.0);
    board_->sys_bus = [this](const can_frame_t & frame) {return bus_->send(frame);};
    board_->start();
    flush_console();
    gzmsg << "ActuatorBoard: firmware booted on bus " << bus_name << "\n";
    configured_ = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_ || info.paused) {
      return;
    }
    const auto * lift = ecm.Component<gz::sim::components::JointPosition>(lift_joint_);
    const double carriage = board_->lift_mm() / 1000.0;
    if (lift != nullptr && !lift->Data().empty() && lift->Data()[0] <= lift_stop_ + kOnStop &&
      carriage > lift_stop_ + kOnStop)
    {
      ecm.SetComponentData<gz::sim::components::JointPositionReset>(lift_joint_, {carriage});
      ecm.SetComponentData<gz::sim::components::JointVelocityReset>(lift_joint_, {0.0});
    }
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & ecm) override
  {
    if (!configured_ || info.paused) {
      return;
    }
    const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(info.simTime).count();
    if (!started_) {
      // The board's uptime starts with its first simulated millisecond.
      started_ = true;
      origin_ms_ = now;
      return;
    }
    const int64_t steps = now - origin_ms_ - static_cast<int64_t>(board_->now);
    if (steps <= 0) {
      return;
    }
    can_frame_t frame{};
    while (bus_->receive(frame)) {
      board_->pi_send(frame);
    }
    // A limp servo turns with its shaft.
    const auto * plate = ecm.Component<gz::sim::components::JointPosition>(plate_joint_);
    if (!board_->ax12.torque && plate != nullptr && !plate->Data().empty()) {
      board_->ax12.position = plate_ticks(plate->Data()[0]);
    }
    board_->run_ms(static_cast<uint32_t>(steps));
    lift_.send(board_->lift_mm() / 1000.0);
    if (board_->ax12.torque) {
      plate_.send(plate_angle(board_->ax12.position));
    }
    for (unsigned i = 0; i < VACUUM_CIRCUITS; ++i) {
      circuits_[i].send(board_->pump[i] ? kSucks : board_->valve[i] ? kVents : kHolds);
    }
    flush_console();
  }

private:
  // The console, line by line on the server's output.
  void flush_console()
  {
    std::string::size_type end;
    while ((end = board_->uart.find('\n')) != std::string::npos) {
      std::string line = board_->uart.substr(0, end);
      board_->uart.erase(0, end + 1);
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      std::printf("[actuators] %s\n", line.c_str());
    }
    std::fflush(stdout);
  }

  std::unique_ptr<SimBoard> board_;
  std::unique_ptr<DatagramBus> bus_;
  gz::sim::Entity lift_joint_{gz::sim::kNullEntity};
  gz::sim::Entity plate_joint_{gz::sim::kNullEntity};
  double lift_stop_{0.0};
  gz::transport::Node node_;
  Output lift_;
  Output plate_;
  Output circuits_[VACUUM_CIRCUITS];
  int64_t origin_ms_{0};
  bool started_{false};
  bool configured_{false};
};

}  // namespace galileo_sim_actuators

GZ_ADD_PLUGIN(
  galileo_sim_actuators::ActuatorBoard, gz::sim::System,
  galileo_sim_actuators::ActuatorBoard::ISystemConfigure,
  galileo_sim_actuators::ActuatorBoard::ISystemPreUpdate,
  galileo_sim_actuators::ActuatorBoard::ISystemPostUpdate)
