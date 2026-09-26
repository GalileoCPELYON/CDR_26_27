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
// also name the edge to recalibrate against from it (ADR-032), mirrored too.
class PointTable
{
public:
  // Build from the parallel arrays galileo_config generates; throws
  // std::invalid_argument on any length mismatch, duplicate name or unknown
  // edge. Without walls, no place names an edge.
  PointTable(
    const std::vector<std::string> & names,
    const std::map<Side, std::vector<Pose>> & poses,
    const std::map<Side, std::vector<int>> & walls = {});

  std::optional<Pose> find(Side side, const std::string & name) const;
  // Recalibrate wall constant of the place's edge, if it names one.
  std::optional<int> wall(Side side, const std::string & name) const;
  bool contains(const std::string & name) const;
  // Names in the order the theme lists them.
  const std::vector<std::string> & names() const {return names_;}

private:
  std::vector<std::string> names_;
  std::map<Side, std::map<std::string, Pose>> poses_;
  std::map<Side, std::map<std::string, int>> walls_;
};

// Actuators of robot.yaml and their named positions (ADR-033): what a tree
// may name, checked at startup like its places.
class ActuatorTable
{
public:
  ActuatorTable() = default;
  // Throws std::invalid_argument on an actuator without positions, or one
  // naming a position twice.
  explicit ActuatorTable(const std::map<std::string, std::vector<std::string>> & positions);

  bool contains(const std::string & actuator) const;
  bool contains(const std::string & actuator, const std::string & position) const;

private:
  std::map<std::string, std::vector<std::string>> positions_;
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
  // One motion at a time, whichever kind: each start returns false when it
  // could not even be sent, and a new start replaces the one before.
  virtual bool start_navigation(const Pose & target) = 0;
  // Straight, heading kept: + forward, - backward (ADR-032).
  virtual bool start_translation(double distance) = 0;
  // On the spot, relative to the current heading, counterclockwise positive.
  virtual bool start_rotation(double angle) = 0;
  // Reach `approach`, dock `wall`, and keep the contact only if believable.
  virtual bool start_recalibration(const Pose & approach, int wall) = 0;
  virtual MotionStatus motion_status() const = 0;
  // Why the last motion failed; kNone unless motion_status() is kFailed.
  virtual Failure motion_failure() const = 0;
  virtual void cancel_motion() = 0;
  // Actuators move alongside motion, each on its own: a new start on one
  // replaces its previous move and leaves the others alone (ADR-033).
  virtual const ActuatorTable & actuators() const = 0;
  virtual bool start_actuator(const std::string & actuator, const std::string & position) = 0;
  virtual MotionStatus actuator_status(const std::string & actuator) const = 0;
  virtual Failure actuator_failure(const std::string & actuator) const = 0;
  virtual void cancel_actuator(const std::string & actuator) = 0;
};

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__ROBOT_HPP_
