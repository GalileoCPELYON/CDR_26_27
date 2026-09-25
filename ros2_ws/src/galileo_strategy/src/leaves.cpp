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

NavigateTo::NavigateTo(const std::string & name, const BT::NodeConfig & config, Robot * robot)
: BT::StatefulActionNode(name, config), robot_(robot) {}

BT::PortsList NavigateTo::providedPorts()
{
  return {BT::InputPort<std::string>("target", "named place of the theme")};
}

BT::NodeStatus NavigateTo::onStart()
{
  const auto target = required_input<std::string>(*this, "target");
  const auto pose = robot_->points().find(robot_->side(), target);
  if (!pose || !robot_->start_navigation(*pose)) {
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateTo::onRunning()
{
  switch (robot_->navigation_status()) {
    case NavigationStatus::kRunning:
      return BT::NodeStatus::RUNNING;
    case NavigationStatus::kSucceeded:
      return BT::NodeStatus::SUCCESS;
    default:
      // A blank, refused, blocked or preempted route is a failure the tree
      // handles, never an arrival (ADR-023).
      return BT::NodeStatus::FAILURE;
  }
}

void NavigateTo::onHalted()
{
  robot_->cancel_navigation();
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
  factory.registerNodeType<Wait>("Wait", robot);
  factory.registerNodeType<TimeRemainingAbove>("TimeRemainingAbove", robot);
  factory.registerNodeType<IsSide>("IsSide", robot);
}

std::vector<std::string> navigation_targets(BT::Tree & tree)
{
  std::vector<std::string> targets;
  tree.applyVisitor(
    [&](BT::TreeNode * node) {
      if (dynamic_cast<NavigateTo *>(node) == nullptr) {
        return;
      }
      // A place a sequence reads from its parameters resolves through the
      // blackboard; one no caller gives stays as written, e.g. "{place}".
      const auto resolved = node->getInput<std::string>("target");
      if (resolved) {
        targets.push_back(resolved.value());
        return;
      }
      const auto & ports = static_cast<const BT::TreeNode *>(node)->config().input_ports;
      const auto target = ports.find("target");
      targets.push_back(target == ports.end() ? std::string() : target->second);
    });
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

}  // namespace galileo_strategy
