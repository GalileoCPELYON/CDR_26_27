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
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include "galileo_interfaces/action/move_actuator.hpp"
#include "galileo_interfaces/msg/motion_outcome.hpp"
#include "galileo_strategy/failures.hpp"

namespace galileo_strategy
{

namespace
{

constexpr std::array<std::pair<Failure, const char *>, 7> kNames{{
  {Failure::kNone, "none"},
  {Failure::kBlocked, "blocked"},
  {Failure::kTimeout, "timeout"},
  {Failure::kRefused, "refused"},
  {Failure::kStopped, "stopped"},
  {Failure::kLost, "lost"},
  {Failure::kFault, "fault"},
}};

}  // namespace

std::string failure_name(Failure failure)
{
  for (const auto & [value, name] : kNames) {
    if (value == failure) {
      return name;
    }
  }
  return "fault";
}

std::optional<Failure> failure_named(const std::string & name)
{
  for (const auto & [value, word] : kNames) {
    if (name == word) {
      return value;
    }
  }
  return std::nullopt;
}

Failure motion_failure_of(std::uint8_t outcome)
{
  using galileo_interfaces::msg::MotionOutcome;
  switch (outcome) {
    case MotionOutcome::SUCCEEDED:
      return Failure::kNone;
    // A stall, a preemption by perception, or a contact that is not the wall
    // (a stall too early, or one the start rule finds inconsistent): all say
    // that something stands in the way.
    case MotionOutcome::BLOCKED:
    case MotionOutcome::PREEMPTED:
    case MotionOutcome::CONTACT_UNCONFIRMED:
    case MotionOutcome::CALIBRATION_INCONSISTENT:
      return Failure::kBlocked;
    case MotionOutcome::TIMEOUT:
      return Failure::kTimeout;
    // Refused before moving: by the HAL, or by navigation for want of a
    // route clear of the initial stones.
    case MotionOutcome::HAL_REJECTED:
    case MotionOutcome::NO_ROUTE:
      return Failure::kRefused;
    case MotionOutcome::CANCELED:
    case MotionOutcome::ESTOPPED:
    case MotionOutcome::AUTHORITY_LOST:
      return Failure::kStopped;
    // The wall was not where the robot believed it: its pose is off by more
    // than the whole docking margin.
    case MotionOutcome::NO_CONTACT:
      return Failure::kLost;
    default:
      return Failure::kFault;
  }
}

Failure actuator_failure_of(std::uint8_t code)
{
  using Result = galileo_interfaces::action::MoveActuator::Result;
  switch (code) {
    case Result::REACHED:
    case Result::COMMANDED:
      return Failure::kNone;
    case Result::BLOCKED:
      return Failure::kBlocked;
    case Result::REFUSED:
      return Failure::kRefused;
    case Result::INTERRUPTED:
    case Result::PREEMPTED:
    case Result::CANCELED:
      return Failure::kStopped;
    default:
      return Failure::kFault;
  }
}

}  // namespace galileo_strategy
