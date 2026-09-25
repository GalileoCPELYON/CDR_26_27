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

// Named places of a theme, for both colours. Mirroring happens once, in
// galileo_config, before the values reach this table (ADR-006).
class PointTable
{
public:
  // Build from the parallel arrays galileo_config generates; throws
  // std::invalid_argument on any length mismatch or duplicate name.
  PointTable(
    const std::vector<std::string> & names,
    const std::map<Side, std::vector<Pose>> & poses);

  std::optional<Pose> find(Side side, const std::string & name) const;
  bool contains(const std::string & name) const;
  // Names in the order the theme lists them.
  const std::vector<std::string> & names() const {return names_;}

private:
  std::vector<std::string> names_;
  std::map<Side, std::map<std::string, Pose>> poses_;
};

enum class NavigationStatus { kIdle, kRunning, kSucceeded, kFailed };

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
  // Starts one route; returns false when it could not even be sent.
  virtual bool start_navigation(const Pose & target) = 0;
  virtual NavigationStatus navigation_status() const = 0;
  virtual void cancel_navigation() = 0;
};

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__ROBOT_HPP_
