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

// Root blackboard entry every motion and actuator leaf writes on ending:
// "none" after a success, the failure word otherwise. The "@" puts it on the
// match tree's blackboard, so a failure inside a sequence reaches its caller.
constexpr const char * kFailureEntry = "{@failure}";
// Theme-agnostic leaves (ADR-006). Trees written for a theme only combine
// them; they never reach ROS, the HAL or a coordinate directly.

// One motion of the robot, followed to its verdict: running while it runs,
// success only on a confirmed success (ADR-023), canceled when halted.
class MotionLeaf : public BT::StatefulActionNode
{
public:
  MotionLeaf(const std::string & name, const BT::NodeConfig & config, Robot * robot);
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

protected:
  // Owns the motion; null when admission was refused.
  virtual OperationPtr begin() = 0;
  // Every motion leaf reports why it failed on its `reason` output.
  static BT::PortsList with_reason(BT::PortsList ports);
  // A leaf that drives the base also takes the pace it drives at (ADR-062).
  static BT::PortsList with_pace(BT::PortsList ports);
  std::string pace() const;
  Robot * robot_;
  OperationPtr operation_;
};

// Drive to a named place of the theme, on the robot's side.
class NavigateTo : public MotionLeaf
{
public:
  using MotionLeaf::MotionLeaf;
  static BT::PortsList providedPorts();

protected:
  OperationPtr begin() override;
};

// Move straight by a signed distance, heading kept (ADR-032).
class Translate : public MotionLeaf
{
public:
  using MotionLeaf::MotionLeaf;
  static BT::PortsList providedPorts();

protected:
  OperationPtr begin() override;
};

// Turn on the spot by an angle written for yellow: blue, its mirror image,
// turns the other way.
class Rotate : public MotionLeaf
{
public:
  using MotionLeaf::MotionLeaf;
  static BT::PortsList providedPorts();

protected:
  OperationPtr begin() override;
};

// Recalibrate from a named place that names its edge (ADR-032), or, without
// a target, against the nearest edge the robot can dock (ADR-055). Fails on
// a contact galileo_localization judged unbelievable, which it has undone.
class Recalibrate : public MotionLeaf
{
public:
  using MotionLeaf::MotionLeaf;
  static BT::PortsList providedPorts();

protected:
  OperationPtr begin() override;
};

// Move an actuator of robot.yaml to one of its named positions (ADR-033):
// success once reached (closed loop) or commanded for its whole travel (open
// loop). It leaves motion alone, so a Parallel node can drive and move it.
class MoveActuator : public BT::StatefulActionNode
{
public:
  MoveActuator(const std::string & name, const BT::NodeConfig & config, Robot * robot);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  Robot * robot_;
  OperationPtr operation_;
};

// Tell the believed table (ADR-042) that the robot took `count` stones from
// the quarry a place serves, or put them on its tower or wall: to write once
// the action succeeded. Refused when the place serves no element of that
// role, or when the believed table cannot allow it (an empty quarry, empty
// hands); the refusal is its reason, like a motion's.
class StoneLeaf : public BT::StatefulActionNode
{
public:
  StoneLeaf(
    const std::string & name, const BT::NodeConfig & config, Robot * robot, StoneMove move);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;
  StoneMove move() const {return move_;}

private:
  Robot * robot_;
  StoneMove move_;
  OperationPtr operation_;
};

// Wait a number of seconds of match time.
// Succeeds when the last motion or actuator move failed for `reason`; fails
// when it did not, or when nothing has moved yet (ADR-035).
class FailedBecause : public BT::ConditionNode
{
public:
  FailedBecause(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Match memory (ADR-036): a named flag on the match tree's blackboard, so a
// sequence can tell its caller what it achieved, e.g. "holding". A flag never
// set reads as lowered.
class SetFlag : public BT::SyncActionNode
{
public:
  SetFlag(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

// Succeeds when the flag is raised (value="true") or lowered (value="false").
class FlagIs : public BT::ConditionNode
{
public:
  FlagIs(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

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

// Places whose stones a tree takes or puts that serve no element of the
// right role: takes from quarries, puts on towers and walls. Written
// "place (why)". Without `parameters`, places a sequence receives from its
// caller are left to the caller's own check.
std::vector<std::string> misplaced_stone_moves(
  BT::Tree & tree, const PointTable & points, bool parameters = true);

// Places a tree names that the table does not know, so that a typo fails at
// startup and not in front of the referee.
std::vector<std::string> unknown_targets(BT::Tree & tree, const PointTable & points);

// Places a tree recalibrates from that name no edge to recalibrate against.
// Without `parameters`, places a sequence receives from its caller are left
// to the caller's own check.
std::vector<std::string> targets_without_wall(
  BT::Tree & tree, const PointTable & points, bool parameters = true);

// Actuator moves a tree names that robot.yaml does not describe, written
// "actuator.position". Both are literals: a sequence parameter is a place.
std::vector<std::string> unknown_actuator_moves(BT::Tree & tree, const ActuatorTable & actuators);

// Sequences of a tree, the main tree included, that move an actuator to a
// construction position without putting stones anywhere, written by their
// ID: such a position belongs over the tower or the wall the same sequence
// puts its stones on (ADR-072).
std::vector<std::string> construction_moves_without_put(
  BT::Tree & tree, const ActuatorTable & actuators);

// Paces the motion leaves of a tree name that robot.yaml does not describe
// (ADR-062). A literal too: a sequence parameter is a place.
std::vector<std::string> unknown_paces(BT::Tree & tree, const std::vector<std::string> & paces);

// Places the tree drives to (NavigateTo, and Recalibrate's approach when
// it names one), sequences included, in the order the tree visits them: what
// the operator screen draws as the route.
std::vector<std::string> navigation_targets(BT::Tree & tree);

// Resources two parallel branches may command at the same time.
std::vector<std::string> conflicting_resources(BT::Tree & tree);

// Flags the tree's SetFlag leaves write, and those its FlagIs leaves read.
std::vector<std::string> flags_written(BT::Tree & tree);
std::vector<std::string> flags_read(BT::Tree & tree);

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__LEAVES_HPP_
