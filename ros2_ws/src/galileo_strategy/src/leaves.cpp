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

#include <string>
#include <vector>

#include "galileo_strategy/leaves.hpp"

namespace galileo_strategy
{

namespace
{

template<typename T>
T required_input(const BT::TreeNode & node, const std::string & port)
{
  const auto value = node.getInput<T>(port);
  if (!value) {
    throw BT::RuntimeError(node.name(), ": missing input [", port, "]: ", value.error());
  }
  return value.value();
}

}  // namespace

MotionLeaf::MotionLeaf(const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::StatefulActionNode(name, config), robot_(robot) {}

BT::NodeStatus MotionLeaf::onStart()
{
  return begin() ? BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
}

BT::NodeStatus MotionLeaf::onRunning()
{
  switch (robot_->motion_status()) {
    case MotionStatus::kRunning:
      return BT::NodeStatus::RUNNING;
    case MotionStatus::kSucceeded:
      return BT::NodeStatus::SUCCESS;
    default:
      // A blank, refused, blocked or preempted motion is a failure the tree
      // handles, never an arrival (ADR-023).
      return BT::NodeStatus::FAILURE;
  }
}

void MotionLeaf::onHalted()
{
  robot_->cancel_motion();
}

BT::PortsList NavigateTo::providedPorts()
{
  return {BT::InputPort<std::string>("target", "named place of the theme")};
}

bool NavigateTo::begin()
{
  const auto target = required_input<std::string>(*this, "target");
  const auto pose = robot_->points().find(robot_->side(), target);
  return pose && robot_->start_navigation(*pose);
}

BT::PortsList Translate::providedPorts()
{
  return {BT::InputPort<double>("distance", "m, + forward, - backward")};
}

bool Translate::begin()
{
  return robot_->start_translation(required_input<double>(*this, "distance"));
}

BT::PortsList Rotate::providedPorts()
{
  return {BT::InputPort<double>("angle", "rad, counterclockwise for yellow")};
}

bool Rotate::begin()
{
  const auto angle = required_input<double>(*this, "angle");
  // Blue plays the mirror image of yellow across the table's middle: a
  // reflection turns every rotation the other way. Places arrive mirrored
  // from galileo_config; a relative angle is the one thing left to mirror.
  return robot_->start_rotation(robot_->side() == Side::kBlue ? -angle : angle);
}

BT::PortsList Recalibrate::providedPorts()
{
  return {BT::InputPort<std::string>("target", "named place that names its edge")};
}

bool Recalibrate::begin()
{
  const auto target = required_input<std::string>(*this, "target");
  const auto side = robot_->side();
  const auto pose = robot_->points().find(side, target);
  const auto wall = robot_->points().wall(side, target);
  return pose && wall && robot_->start_recalibration(*pose, *wall);
}

MoveActuator::MoveActuator(
  const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::StatefulActionNode(name, config), robot_(robot) {}

BT::PortsList MoveActuator::providedPorts()
{
  return {
    BT::InputPort<std::string>("actuator", "actuator of robot.yaml"),
    BT::InputPort<std::string>("position", "one of its named positions"),
  };
}

BT::NodeStatus MoveActuator::onStart()
{
  actuator_ = required_input<std::string>(*this, "actuator");
  const auto position = required_input<std::string>(*this, "position");
  return robot_->start_actuator(actuator_, position) ?
         BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
}

BT::NodeStatus MoveActuator::onRunning()
{
  switch (robot_->actuator_status(actuator_)) {
    case MotionStatus::kRunning:
      return BT::NodeStatus::RUNNING;
    case MotionStatus::kSucceeded:
      return BT::NodeStatus::SUCCESS;
    default:
      // Refused, blocked, interrupted or replaced: never a success (ADR-023).
      return BT::NodeStatus::FAILURE;
  }
}

void MoveActuator::onHalted()
{
  robot_->cancel_actuator(actuator_);
}

Wait::Wait(const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::StatefulActionNode(name, config), robot_(robot) {}

BT::PortsList Wait::providedPorts()
{
  return {BT::InputPort<double>("seconds", "match time to wait")};
}

BT::NodeStatus Wait::onStart()
{
  deadline_ = robot_->match_time() + required_input<double>(*this, "seconds");
  return onRunning();
}

BT::NodeStatus Wait::onRunning()
{
  return robot_->match_time() >= deadline_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

TimeRemainingAbove::TimeRemainingAbove(
  const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::ConditionNode(name, config), robot_(robot) {}

BT::PortsList TimeRemainingAbove::providedPorts()
{
  return {BT::InputPort<double>("seconds", "match time that must still remain")};
}

BT::NodeStatus TimeRemainingAbove::tick()
{
  return robot_->remaining() > required_input<double>(*this, "seconds") ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

IsSide::IsSide(const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::ConditionNode(name, config), robot_(robot) {}

BT::PortsList IsSide::providedPorts()
{
  return {BT::InputPort<std::string>("side", "yellow or blue")};
}

BT::NodeStatus IsSide::tick()
{
  const auto side = required_input<std::string>(*this, "side");
  if (side != "yellow" && side != "blue") {
    throw BT::RuntimeError(name(), ": side must be yellow or blue, not ", side);
  }
  const auto wanted = side == "blue" ? Side::kBlue : Side::kYellow;
  return robot_->side() == wanted ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

void register_leaves(BT::BehaviorTreeFactory & factory, Robot * robot)
{
  factory.registerNodeType<NavigateTo>("NavigateTo", robot);
  factory.registerNodeType<Translate>("Translate", robot);
  factory.registerNodeType<Rotate>("Rotate", robot);
  factory.registerNodeType<Recalibrate>("Recalibrate", robot);
  factory.registerNodeType<MoveActuator>("MoveActuator", robot);
  factory.registerNodeType<Wait>("Wait", robot);
  factory.registerNodeType<TimeRemainingAbove>("TimeRemainingAbove", robot);
  factory.registerNodeType<IsSide>("IsSide", robot);
}

namespace
{

struct PlaceLeaf
{
  BT::TreeNode * node;
  std::string target;
  // Given by the caller of a sequence rather than written in it.
  bool parameter;
};

// Every leaf that drives to a named place, with the place it names.
std::vector<PlaceLeaf> place_leaves(BT::Tree & tree)
{
  std::vector<PlaceLeaf> leaves;
  tree.applyVisitor(
    [&](BT::TreeNode * node) {
      if (dynamic_cast<NavigateTo *>(node) == nullptr &&
      dynamic_cast<Recalibrate *>(node) == nullptr)
      {
        return;
      }
      // A place a sequence reads from its parameters resolves through the
      // blackboard; one no caller gives stays as written, e.g. "{place}".
      const auto & ports = static_cast<const BT::TreeNode *>(node)->config().input_ports;
      const auto port = ports.find("target");
      const auto written = port == ports.end() ? std::string() : port->second;
      const bool parameter = BT::TreeNode::isBlackboardPointer(written);
      const auto resolved = node->getInput<std::string>("target");
      leaves.push_back({node, resolved ? resolved.value() : written, parameter});
    });
  return leaves;
}

}  // namespace

std::vector<std::string> navigation_targets(BT::Tree & tree)
{
  std::vector<std::string> targets;
  for (const auto & leaf : place_leaves(tree)) {
    targets.push_back(leaf.target);
  }
  return targets;
}

std::vector<std::string> unknown_targets(BT::Tree & tree, const PointTable & points)
{
  std::vector<std::string> unknown;
  for (const auto & target : navigation_targets(tree)) {
    if (!points.contains(target)) {
      unknown.push_back(target.empty() ? "<missing target>" : target);
    }
  }
  return unknown;
}

std::vector<std::string> unknown_actuator_moves(BT::Tree & tree, const ActuatorTable & actuators)
{
  std::vector<std::string> unknown;
  tree.applyVisitor(
    [&](BT::TreeNode * node) {
      if (dynamic_cast<MoveActuator *>(node) == nullptr) {
        return;
      }
      // Read as written: a "{parameter}" is a place, never an actuator.
      const auto & ports = static_cast<const BT::TreeNode *>(node)->config().input_ports;
      auto written = [&](const char * port) {
        const auto found = ports.find(port);
        return found == ports.end() ? std::string() : found->second;
      };
      const auto actuator = written("actuator");
      const auto position = written("position");
      if (!actuators.contains(actuator, position)) {
        unknown.push_back(
          (actuator.empty() ? "<missing actuator>" : actuator) + "." +
          (position.empty() ? "<missing position>" : position));
      }
    });
  return unknown;
}

std::vector<std::string> targets_without_wall(
  BT::Tree & tree, const PointTable & points, bool parameters)
{
  std::vector<std::string> found;
  for (const auto & leaf : place_leaves(tree)) {
    // Walls are mirrored with the places: yellow answers for both sides.
    if (dynamic_cast<Recalibrate *>(leaf.node) != nullptr && (parameters || !leaf.parameter) &&
      points.contains(leaf.target) && !points.wall(Side::kYellow, leaf.target))
    {
      found.push_back(leaf.target);
    }
  }
  return found;
}

}  // namespace galileo_strategy
