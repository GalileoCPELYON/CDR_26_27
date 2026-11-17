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
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{

ActuatorTable::ActuatorTable(
  const std::map<std::string, std::vector<std::string>> & positions,
  const std::map<std::string, std::vector<std::string>> & construction)
: positions_(positions), construction_(construction)
{
  for (const auto & [actuator, names] : construction_) {
    for (const auto & name : names) {
      if (!contains(actuator, name)) {
        throw std::invalid_argument(
                "construction position " + actuator + "." + name + " is not a position");
      }
    }
  }
  for (const auto & [actuator, names] : positions_) {
    if (names.empty()) {
      throw std::invalid_argument("actuator " + actuator + " has no position");
    }
    if (std::set<std::string>(names.begin(), names.end()).size() != names.size()) {
      throw std::invalid_argument("actuator " + actuator + " names a position twice");
    }
  }
}

bool ActuatorTable::contains(const std::string & actuator) const
{
  return positions_.count(actuator) > 0;
}

bool ActuatorTable::contains(const std::string & actuator, const std::string & position) const
{
  const auto found = positions_.find(actuator);
  return found != positions_.end() &&
         std::find(found->second.begin(), found->second.end(), position) != found->second.end();
}

bool ActuatorTable::construction(const std::string & actuator, const std::string & position) const
{
  const auto found = construction_.find(actuator);
  return found != construction_.end() &&
         std::find(found->second.begin(), found->second.end(), position) != found->second.end();
}

}  // namespace galileo_strategy
