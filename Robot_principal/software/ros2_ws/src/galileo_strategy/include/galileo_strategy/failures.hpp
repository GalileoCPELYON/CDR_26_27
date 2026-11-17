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
#ifndef GALILEO_STRATEGY__FAILURES_HPP_
#define GALILEO_STRATEGY__FAILURES_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{

// The word a tree reads and writes for each failure: none, blocked, timeout,
// refused, stopped, lost, fault.
std::string failure_name(Failure failure);
std::optional<Failure> failure_named(const std::string & name);

// Read a MotionOutcome code the way a strategy decides. kNone only for
// SUCCEEDED: every other code, UNKNOWN first, is a failure (ADR-023).
Failure motion_failure_of(std::uint8_t outcome);

// Read a MoveActuator result code: kNone only for REACHED and COMMANDED.
Failure actuator_failure_of(std::uint8_t code);

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__FAILURES_HPP_
