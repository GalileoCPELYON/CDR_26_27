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

#ifndef GALILEO_STRATEGY__OPERATIONS_HPP_
#define GALILEO_STRATEGY__OPERATIONS_HPP_

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{

struct ActionBudgets
{
  double acceptance;
  double result;
  double cancellation;
};

// Transport-independent lifecycle, advanced on steady time. A terminal local
// failure does not release a resource whose remote stop remains unconfirmed.
class ActionRun : public Operation, public std::enable_shared_from_this<ActionRun>
{
public:
  using Clock = std::function<double()>;
  using Start = std::function<void(const std::shared_ptr<ActionRun> &)>;
  ActionRun(Clock clock, ActionBudgets budgets, Start start);
  MotionStatus status() const override {return status_;}
  Failure failure() const override {return failure_;}
  void cancel() override;
  void dispatch();
  // True once, when an unconfirmed stop outlives its budget: the resource
  // stays held until a late result arrives.
  bool poll();
  void accepted(std::function<void()> cancel);
  void complete(Failure failure);
  void transport_error();
  bool settled() const {return settled_;}
  bool stopping() const {return stopping_;}

private:
  void stop(Failure reason);
  void send_cancel();
  Clock clock_;
  ActionBudgets budgets_;
  Start start_;
  std::function<void()> cancel_;
  MotionStatus status_ = MotionStatus::kRunning;
  Failure failure_ = Failure::kNone;
  Failure stop_reason_ = Failure::kStopped;
  bool sent_ = false;
  bool accepted_ = false;
  bool stopping_ = false;
  bool settled_ = false;
  double deadline_ = 0.0;
  double stop_deadline_ = 0.0;
};

// One motion channel and one channel per actuator. Only a canceled operation
// may have a queued successor; concurrent owners are refused, not preempted.
class Operations
{
public:
  Operations(ActionRun::Clock clock, ActionBudgets budgets);
  OperationPtr start(const std::string & resource, ActionRun::Start send);
  // Resources that have just entered quarantine, for the node to say so.
  std::vector<std::string> poll();
  void cancel_all();
  bool settled() const;
  bool finished() const;

private:
  struct Channel
  {
    std::shared_ptr<ActionRun> active;
    std::shared_ptr<ActionRun> queued;
  };
  ActionRun::Clock clock_;
  ActionBudgets budgets_;
  std::map<std::string, Channel> channels_;
};

}  // namespace galileo_strategy

#endif  // GALILEO_STRATEGY__OPERATIONS_HPP_
