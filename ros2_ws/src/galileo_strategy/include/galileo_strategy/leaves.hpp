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

#ifndef GALILEO_STRATEGY__LEAVES_HPP_
#define GALILEO_STRATEGY__LEAVES_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{

// Theme-agnostic leaves (ADR-006). Trees written for a theme only combine
// them; they never reach ROS, the HAL or a coordinate directly.

// Drive to a named place of the theme, on the robot's side.
class NavigateTo : public BT::StatefulActionNode
{
public:
  NavigateTo(const std::string & name, const BT::NodeConfig & config, Robot * robot);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  Robot * robot_;
};

// Wait a number of seconds of match time.
class Wait : public BT::StatefulActionNode
{
public:
  Wait(const std::string & name, const BT::NodeConfig & config, Robot * robot);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  Robot * robot_;
  double deadline_ = 0.0;
};

// Succeed while more than `seconds` of match remain.
class TimeRemainingAbove : public BT::ConditionNode
{
public:
  TimeRemainingAbove(const std::string & name, const BT::NodeConfig & config, Robot * robot);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  Robot * robot_;
};

// Succeed when the robot plays `side` ("yellow" or "blue").
class IsSide : public BT::ConditionNode
{
public:
  IsSide(const std::string & name, const BT::NodeConfig & config, Robot * robot);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  Robot * robot_;
};

void register_leaves(BT::BehaviorTreeFactory & factory, Robot * robot);

// Places a tree names that the table does not know, so that a typo fails at
// startup and not in front of the referee.
std::vector<std::string> unknown_targets(BT::Tree & tree, const PointTable & points);

// Places the tree's NavigateTo leaves name, sequences included, in the order
// the tree visits them: what the operator screen draws as the route.
std::vector<std::string> navigation_targets(BT::Tree & tree);

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__LEAVES_HPP_
