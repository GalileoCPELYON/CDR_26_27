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

#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{

PointTable::PointTable(
  const std::vector<std::string> & names,
  const std::map<Side, std::vector<Pose>> & poses,
  const std::map<Side, std::vector<int>> & walls)
: names_(names)
{
  for (const auto side : {Side::kYellow, Side::kBlue}) {
    const auto found = poses.find(side);
    if (found == poses.end() || found->second.size() != names.size()) {
      throw std::invalid_argument("every point needs a pose for both sides");
    }
    auto & table = poses_[side];
    for (std::size_t index = 0; index < names.size(); ++index) {
      if (!table.emplace(names[index], found->second[index]).second) {
        throw std::invalid_argument("duplicate point name: " + names[index]);
      }
    }
    const auto edges = walls.find(side);
    if (edges == walls.end()) {
      continue;
    }
    if (edges->second.size() != names.size()) {
      throw std::invalid_argument("every point needs a wall entry, kNoWall for none");
    }
    for (std::size_t index = 0; index < names.size(); ++index) {
      const auto wall = edges->second[index];
      // Recalibrate wall constants: north, south, east, west.
      if (wall < kNoWall || wall > 3) {
        throw std::invalid_argument("unknown wall for point " + names[index]);
      }
      if (wall != kNoWall) {
        walls_[side][names[index]] = wall;
      }
    }
  }
}

std::optional<int> PointTable::wall(Side side, const std::string & name) const
{
  const auto table = walls_.find(side);
  if (table == walls_.end()) {
    return std::nullopt;
  }
  const auto found = table->second.find(name);
  if (found == table->second.end()) {
    return std::nullopt;
  }
  return found->second;
}

std::optional<Pose> PointTable::find(Side side, const std::string & name) const
{
  const auto & table = poses_.at(side);
  const auto found = table.find(name);
  if (found == table.end()) {
    return std::nullopt;
  }
  return found->second;
}

bool PointTable::contains(const std::string & name) const
{
  return poses_.at(Side::kYellow).count(name) > 0;
}

}  // namespace galileo_strategy
