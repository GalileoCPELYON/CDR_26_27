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

#include <algorithm>
#include <regex>
#include <string>
#include <functional>
#include <set>
#include <vector>

#include "behaviortree_cpp/control_node.h"
#include "behaviortree_cpp/decorator_node.h"
#include "galileo_strategy/failures.hpp"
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

BT::NodeStatus report(BT::TreeNode & node, Failure failure)
{
  const auto written = node.setOutput("reason", failure_name(failure));
  if (!written) {
    throw BT::RuntimeError(node.name(), ": cannot write [reason]: ", written.error());
  }
  return failure == Failure::kNone ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

const std::regex kFlagName("[a-z][a-z0-9_]*");

// What a flag leaf was written with; flags are always literal.
std::string written_port(const BT::NodeConfig & config, const std::string & port)
{
  const auto found = config.input_ports.find(port);
  return found == config.input_ports.end() ? std::string() : found->second;
}

void require_flag_ports(const std::string & name, const BT::NodeConfig & config)
{
  const auto flag = written_port(config, "flag");
  if (!std::regex_match(flag, kFlagName)) {
    throw BT::RuntimeError(
      name, ": flag must be lowercase letters, digits and _, not [", flag, "]");
  }
  const auto value = written_port(config, "value");
  if (!value.empty() && value != "true" && value != "false") {
    throw BT::RuntimeError(name, ": value must be true or false, not [", value, "]");
  }
}

std::string flag_entry(const BT::TreeNode & node)
{
  return "flag_" + required_input<std::string>(node, "flag");
}

// A failed status whose cause went missing is still a failure, never "none".
Failure known(Failure failure)
{
  return failure == Failure::kNone ? Failure::kFault : failure;
}

}  // namespace

MotionLeaf::MotionLeaf(const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::StatefulActionNode(name, config), robot_(robot) {}

BT::PortsList MotionLeaf::with_reason(BT::PortsList ports)
{
  ports.insert(
    BT::OutputPort<std::string>("reason", kFailureEntry, "none, or why the motion failed"));
  return ports;
}

BT::PortsList MotionLeaf::with_pace(BT::PortsList ports)
{
  ports.insert(
    BT::InputPort<std::string>("pace", "", "pace of robot.yaml; none: the full profile"));
  return with_reason(ports);
}

std::string MotionLeaf::pace() const
{
  return required_input<std::string>(*this, "pace");
}

BT::NodeStatus MotionLeaf::onStart()
{
  operation_ = begin();
  return operation_ ? BT::NodeStatus::RUNNING : report(*this, Failure::kRefused);
}

BT::NodeStatus MotionLeaf::onRunning()
{
  switch (operation_->status()) {
    case MotionStatus::kRunning:
      return BT::NodeStatus::RUNNING;
    case MotionStatus::kSucceeded:
      return report(*this, Failure::kNone);
    default:
      // A blank, refused, blocked or preempted motion is a failure the tree
      // handles, never an arrival (ADR-023).
      return report(*this, known(operation_->failure()));
  }
}

void MotionLeaf::onHalted()
{
  if (operation_) {
    operation_->cancel();
  }
}

BT::PortsList NavigateTo::providedPorts()
{
  return with_pace({BT::InputPort<std::string>("target", "named place of the theme")});
}

OperationPtr NavigateTo::begin()
{
  const auto target = required_input<std::string>(*this, "target");
  const auto pose = robot_->points().find(robot_->side(), target);
  return pose ? robot_->start_navigation(*pose, pace()) : nullptr;
}

BT::PortsList Translate::providedPorts()
{
  return with_pace({
      BT::InputPort<double>("distance", "m, + forward, - backward"),
      BT::InputPort<bool>("contact", false, "a short forward approach into what lies ahead"),
  });
}

OperationPtr Translate::begin()
{
  return robot_->start_translation(
    required_input<double>(*this, "distance"), required_input<bool>(*this, "contact"), pace());
}

BT::PortsList Rotate::providedPorts()
{
  return with_pace({BT::InputPort<double>("angle", "rad, counterclockwise for yellow")});
}

OperationPtr Rotate::begin()
{
  const auto angle = required_input<double>(*this, "angle");
  // Blue plays the mirror image of yellow across the table's middle: a
  // reflection turns every rotation the other way. Places arrive mirrored
  // from galileo_config; a relative angle is the one thing left to mirror.
  return robot_->start_rotation(robot_->side() == Side::kBlue ? -angle : angle, pace());
}

BT::PortsList Recalibrate::providedPorts()
{
  return with_reason(
    {BT::InputPort<std::string>(
        "target", "", "named place that names its edge; none: the nearest edge")});
}

OperationPtr Recalibrate::begin()
{
  const auto target = required_input<std::string>(*this, "target");
  if (target.empty()) {
    return robot_->start_nearest_recalibration();
  }
  const auto side = robot_->side();
  const auto pose = robot_->points().find(side, target);
  const auto wall = robot_->points().wall(side, target);
  return pose && wall ? robot_->start_recalibration(*pose, *wall) : nullptr;
}

MoveActuator::MoveActuator(
  const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::StatefulActionNode(name, config), robot_(robot) {}

BT::PortsList MoveActuator::providedPorts()
{
  return {
    BT::InputPort<std::string>("actuator", "actuator of robot.yaml"),
    BT::InputPort<std::string>("position", "one of its named positions"),
    BT::OutputPort<std::string>("reason", kFailureEntry, "none, or why the move failed"),
  };
}

BT::NodeStatus MoveActuator::onStart()
{
  const auto actuator = required_input<std::string>(*this, "actuator");
  const auto position = required_input<std::string>(*this, "position");
  operation_ = robot_->start_actuator(actuator, position);
  return operation_ ?
         BT::NodeStatus::RUNNING : report(*this, Failure::kRefused);
}

BT::NodeStatus MoveActuator::onRunning()
{
  switch (operation_->status()) {
    case MotionStatus::kRunning:
      return BT::NodeStatus::RUNNING;
    case MotionStatus::kSucceeded:
      return report(*this, Failure::kNone);
    default:
      // Refused, blocked, interrupted or replaced: never a success (ADR-023).
      return report(*this, known(operation_->failure()));
  }
}

void MoveActuator::onHalted()
{
  if (operation_) {
    operation_->cancel();
  }
}

StoneLeaf::StoneLeaf(
  const std::string & name, const BT::NodeConfig & config, Robot * robot, StoneMove move)
: BT::StatefulActionNode(name, config), robot_(robot), move_(move) {}

BT::PortsList StoneLeaf::providedPorts()
{
  return {
    BT::InputPort<std::string>("place", "named place that serves a map element"),
    BT::InputPort<int>("count", 1, "stones taken or put"),
    BT::OutputPort<std::string>("reason", kFailureEntry, "none, or why it was refused"),
  };
}

BT::NodeStatus StoneLeaf::onStart()
{
  const auto place = required_input<std::string>(*this, "place");
  const auto element = robot_->points().element(robot_->side(), place);
  operation_ = element ?
    robot_->start_stone_move(move_, *element, required_input<int>(*this, "count")) : nullptr;
  return operation_ ? BT::NodeStatus::RUNNING : report(*this, Failure::kRefused);
}

BT::NodeStatus StoneLeaf::onRunning()
{
  switch (operation_->status()) {
    case MotionStatus::kRunning:
      return BT::NodeStatus::RUNNING;
    case MotionStatus::kSucceeded:
      return report(*this, Failure::kNone);
    default:
      return report(*this, known(operation_->failure()));
  }
}

void StoneLeaf::onHalted()
{
  if (operation_) {
    operation_->cancel();
  }
}

FailedBecause::FailedBecause(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config)
{
  // A misspelt reason would silently never match: refuse it with the tree.
  const auto & ports = config.input_ports;
  const auto reason = ports.find("reason");
  const auto written = reason == ports.end() ? std::string() : reason->second;
  if (!isBlackboardPointer(written) && (!failure_named(written) || written == "none")) {
    throw BT::RuntimeError(
      name, ": reason must be blocked, timeout, refused, stopped, lost or fault, not [",
      written, "]");
  }
}

BT::PortsList FailedBecause::providedPorts()
{
  return {
    BT::InputPort<std::string>("reason", "blocked, timeout, refused, stopped, lost or fault"),
    BT::InputPort<std::string>("failure", kFailureEntry, "what the last move reported"),
  };
}

BT::NodeStatus FailedBecause::tick()
{
  const auto failure = getInput<std::string>("failure");
  // Nothing has moved yet: nothing has failed.
  if (!failure) {
    return BT::NodeStatus::FAILURE;
  }
  return failure.value() == required_input<std::string>(*this, "reason") ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

SetFlag::SetFlag(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config)
{
  require_flag_ports(name, config);
}

BT::PortsList SetFlag::providedPorts()
{
  return {
    BT::InputPort<std::string>("flag", "name of the flag"),
    BT::InputPort<bool>("value", true, "true raises it, false lowers it"),
  };
}

BT::NodeStatus SetFlag::tick()
{
  const auto raised = required_input<bool>(*this, "value");
  config().blackboard->rootBlackboard()->set(flag_entry(*this), raised);
  return BT::NodeStatus::SUCCESS;
}

FlagIs::FlagIs(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config)
{
  require_flag_ports(name, config);
}

BT::PortsList FlagIs::providedPorts()
{
  return {
    BT::InputPort<std::string>("flag", "name of the flag"),
    BT::InputPort<bool>("value", true, "true: raised; false: lowered or never set"),
  };
}

BT::NodeStatus FlagIs::tick()
{
  const auto entry = config().blackboard->rootBlackboard()->getAnyLocked(flag_entry(*this));
  const bool raised = entry && !entry->empty() && entry->cast<bool>();
  return raised == required_input<bool>(*this, "value") ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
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
  factory.registerNodeType<StoneLeaf>("TakeStones", robot, StoneMove::kTake);
  factory.registerNodeType<StoneLeaf>("PutStones", robot, StoneMove::kPut);
  factory.registerNodeType<Wait>("Wait", robot);
  factory.registerNodeType<TimeRemainingAbove>("TimeRemainingAbove", robot);
  factory.registerNodeType<IsSide>("IsSide", robot);
  factory.registerNodeType<FailedBecause>("FailedBecause");
  factory.registerNodeType<SetFlag>("SetFlag");
  factory.registerNodeType<FlagIs>("FlagIs");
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
      if (written.empty() && dynamic_cast<Recalibrate *>(node) != nullptr) {
        // No place: the nearest edge, chosen in the match (ADR-055).
        return;
      }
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

namespace
{

template<typename Leaf>
std::vector<std::string> flags_of(BT::Tree & tree)
{
  std::vector<std::string> flags;
  tree.applyVisitor(
    [&](BT::TreeNode * node) {
      if (dynamic_cast<Leaf *>(node) != nullptr) {
        flags.push_back(written_port(static_cast<const BT::TreeNode *>(node)->config(), "flag"));
      }
    });
  return flags;
}

}  // namespace

std::vector<std::string> flags_written(BT::Tree & tree) {return flags_of<SetFlag>(tree);}

std::vector<std::string> flags_read(BT::Tree & tree) {return flags_of<FlagIs>(tree);}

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

std::vector<std::string> construction_moves_without_put(
  BT::Tree & tree, const ActuatorTable & actuators)
{
  std::vector<std::string> found;
  for (const auto & subtree : tree.subtrees) {
    bool construction = false;
    bool puts = false;
    for (const auto & node : subtree->nodes) {
      if (dynamic_cast<MoveActuator *>(node.get()) != nullptr) {
        const auto & ports = static_cast<const BT::TreeNode *>(node.get())->config().input_ports;
        auto written = [&](const char * port) {
            const auto port_found = ports.find(port);
            return port_found == ports.end() ? std::string() : port_found->second;
          };
        construction = construction ||
          actuators.construction(written("actuator"), written("position"));
      }
      const auto * leaf = dynamic_cast<StoneLeaf *>(node.get());
      puts = puts || (leaf != nullptr && leaf->move() == StoneMove::kPut);
    }
    if (construction && !puts) {
      found.push_back(subtree->tree_ID);
    }
  }
  return found;
}

std::vector<std::string> unknown_paces(BT::Tree & tree, const std::vector<std::string> & paces)
{
  std::vector<std::string> unknown;
  tree.applyVisitor(
    [&](BT::TreeNode * node) {
      if (dynamic_cast<NavigateTo *>(node) == nullptr &&
      dynamic_cast<Translate *>(node) == nullptr && dynamic_cast<Rotate *>(node) == nullptr)
      {
        return;
      }
      const auto & ports = static_cast<const BT::TreeNode *>(node)->config().input_ports;
      const auto found = ports.find("pace");
      const auto pace = found == ports.end() ? std::string() : found->second;
      if (!pace.empty() && std::find(paces.begin(), paces.end(), pace) == paces.end()) {
        unknown.push_back(pace);
      }
    });
  return unknown;
}

std::vector<std::string> misplaced_stone_moves(
  BT::Tree & tree, const PointTable & points, bool parameters)
{
  std::vector<std::string> found;
  tree.applyVisitor(
    [&](BT::TreeNode * node) {
      const auto * leaf = dynamic_cast<StoneLeaf *>(node);
      if (leaf == nullptr) {
        return;
      }
      const auto & ports = static_cast<const BT::TreeNode *>(node)->config().input_ports;
      const auto port = ports.find("place");
      const auto written = port == ports.end() ? std::string() : port->second;
      if (!parameters && BT::TreeNode::isBlackboardPointer(written)) {
        return;
      }
      const auto resolved = node->getInput<std::string>("place");
      const auto place = resolved ? resolved.value() : written;
      const auto role = points.role(place);
      const bool take = leaf->move() == StoneMove::kTake;
      bool served = role == "tower" || role == "wall";
      if (take) {
        // The Graal is taken like a stone (ADR-060).
        served = role == "quarry" || role == "grail";
      }
      if (!points.contains(place)) {
        found.push_back((place.empty() ? "<missing place>" : place) + " (unknown place)");
      } else if (!served) {
        found.push_back(
          place + " (" + (role.empty() ? "serves no element" : "a " + role) +
          (take ? ", not a quarry or the Graal" : ", not a tower or a wall") + ")");
      }
    });
  return found;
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

std::vector<std::string> conflicting_resources(BT::Tree & tree)
{
  std::set<std::string> conflicts;
  std::function<std::set<std::string>(BT::TreeNode *)> visit =
    [&](BT::TreeNode * node) -> std::set<std::string> {
      if (dynamic_cast<MotionLeaf *>(node)) {
        return {"motion"};
      }
      if (dynamic_cast<MoveActuator *>(node)) {
        return {"actuator/" + required_input<std::string>(*node, "actuator")};
      }
      // Every record of stones goes through the one game channel: a second
      // one in parallel would be refused at run time.
      if (dynamic_cast<StoneLeaf *>(node)) {
        return {"game"};
      }
      if (auto * control = dynamic_cast<BT::ControlNode *>(node)) {
        std::set<std::string> resources;
        const bool parallel = node->registrationName() == "Parallel" ||
          node->registrationName() == "ParallelAll";
        for (auto * child : control->children()) {
          for (const auto & resource : visit(child)) {
            if (!resources.insert(resource).second && parallel) {
              conflicts.insert(resource);
            }
          }
        }
        return resources;
      }
      if (auto * decorator = dynamic_cast<BT::DecoratorNode *>(node)) {
        return visit(decorator->child());
      }
      return {};
    };
  visit(tree.rootNode());
  return {conflicts.begin(), conflicts.end()};
}

}  // namespace galileo_strategy
