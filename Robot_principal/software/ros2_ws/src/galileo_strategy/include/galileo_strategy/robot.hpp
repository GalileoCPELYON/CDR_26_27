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

#ifndef GALILEO_STRATEGY__ROBOT_HPP_
#define GALILEO_STRATEGY__ROBOT_HPP_

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace galileo_strategy
{

// Values are the side constants of CalibrateStart and MatchState.
enum class Side { kYellow = 0, kBlue = 1 };

struct Pose
{
  double x;
  double y;
  double theta;
};

// In the walls arrays, a place that names no edge: NO_WALL of galileo_config.
constexpr int kNoWall = -1;

// Named places of a theme, for both colours. Mirroring happens once, in
// galileo_config, before the values reach this table (ADR-006). A place may
// also name the edge to recalibrate against from it (ADR-032), mirrored too,
// and the element of the map it serves (ADR-040): its name on each colour's
// table, and its role there (quarry, tower, wall...).
class PointTable
{
public:
  // Build from the parallel arrays galileo_config generates; throws
  // std::invalid_argument on any length mismatch, duplicate name or unknown
  // edge. Without walls, no place names an edge; without elements, none
  // serves one ("" in the arrays for a place that does not).
  PointTable(
    const std::vector<std::string> & names,
    const std::map<Side, std::vector<Pose>> & poses,
    const std::map<Side, std::vector<int>> & walls = {},
    const std::map<Side, std::vector<std::string>> & elements = {},
    const std::vector<std::string> & roles = {});

  std::optional<Pose> find(Side side, const std::string & name) const;
  // Recalibrate wall constant of the place's edge, if it names one.
  std::optional<int> wall(Side side, const std::string & name) const;
  // Map element the place serves on that colour's table, if any.
  std::optional<std::string> element(Side side, const std::string & name) const;
  // Role of that element, "" when the place serves none.
  std::string role(const std::string & name) const;
  bool contains(const std::string & name) const;
  // Names in the order the theme lists them.
  const std::vector<std::string> & names() const {return names_;}

private:
  std::vector<std::string> names_;
  std::map<Side, std::map<std::string, Pose>> poses_;
  std::map<Side, std::map<std::string, int>> walls_;
  std::map<Side, std::map<std::string, std::string>> elements_;
  std::map<std::string, std::string> roles_;
};

// What the robot declares it did with stones (ADR-042).
enum class StoneMove { kTake, kPut };

// Actuators of robot.yaml and their named positions (ADR-033): what a tree
// may name, checked at startup like its places.
class ActuatorTable
{
public:
  ActuatorTable() = default;
  // Throws std::invalid_argument on an actuator without positions, one
  // naming a position twice, or a construction position it does not have.
  // Construction positions take held stones past 350 mm, which the rules
  // allow over a construction zone only (ADR-072).
  explicit ActuatorTable(
    const std::map<std::string, std::vector<std::string>> & positions,
    const std::map<std::string, std::vector<std::string>> & construction = {});

  bool contains(const std::string & actuator) const;
  bool contains(const std::string & actuator, const std::string & position) const;
  bool construction(const std::string & actuator, const std::string & position) const;

private:
  std::map<std::string, std::vector<std::string>> positions_;
  std::map<std::string, std::vector<std::string>> construction_;
};

enum class MotionStatus { kIdle, kRunning, kSucceeded, kFailed };

// Why a motion or an actuator move failed, in the terms a strategy decides
// with (ADR-035); the HAL's codes are finer than any tree needs.
enum class Failure
{
  kNone,  // it did not fail
  kBlocked,  // something is in the way: wait, try again, or go elsewhere
  kTimeout,  // it took longer than its budget
  kRefused,  // it could not even start: unreachable, unknown or rejected
  kStopped,  // the match, the emergency stop or a newer order stopped it
  kLost,  // the robot is not where it believes: recalibrate first
  kFault,  // something below the strategy broke
};

// A leaf owns its command, including its terminal result and cancellation.
// Another command on the same resource can never overwrite this verdict.
class Operation
{
public:
  virtual ~Operation() = default;
  virtual MotionStatus status() const = 0;
  virtual Failure failure() const = 0;
  virtual void cancel() = 0;
};
using OperationPtr = std::shared_ptr<Operation>;

// Everything the leaves may ask of the robot. The ROS node implements it; the
// tests use a fake, so no leaf ever depends on a transport.
class Robot
{
public:
  virtual ~Robot() = default;
  // Match clock: ROS time, simulated in simulation.
  virtual double match_time() const = 0;
  virtual double remaining() const = 0;
  virtual Side side() const = 0;
  virtual const PointTable & points() const = 0;
  // One motion at a time. A null operation means admission was refused.
  // A successor may wait for a canceled predecessor to confirm its stop.
  // `pace` names a pace of robot.yaml, empty for the full profile (ADR-062).
  virtual OperationPtr start_navigation(const Pose & target, const std::string & pace) = 0;
  // Straight, heading kept: + forward, - backward (ADR-032); a contact
  // approach may end against what lies ahead (ADR-044).
  virtual OperationPtr start_translation(
    double distance, bool contact, const std::string & pace) = 0;
  // On the spot, relative to the current heading, counterclockwise positive.
  virtual OperationPtr start_rotation(double angle, const std::string & pace) = 0;
  // The paces of robot.yaml a motion may name, checked at startup.
  virtual const std::vector<std::string> & paces() const = 0;
  // Reach `approach`, dock `wall`, and keep the contact only if believable.
  virtual OperationPtr start_recalibration(const Pose & approach, int wall) = 0;
  // The same against the nearest edge that can be docked, navigation's
  // choice (ADR-055); refused if none can, or while carrying.
  virtual OperationPtr start_nearest_recalibration() = 0;
  // Actuators may run alongside motion; a conflicting command is refused.
  virtual const ActuatorTable & actuators() const = 0;
  virtual OperationPtr start_actuator(
    const std::string & actuator,
    const std::string & position) = 0;
  // Tell galileo_game that stones were taken from, or put on, a map element
  // of this colour's table; refused if the believed table forbids it.
  virtual OperationPtr start_stone_move(
    StoneMove move, const std::string & element, int count) = 0;
};

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__ROBOT_HPP_
