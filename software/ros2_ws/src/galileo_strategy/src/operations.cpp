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

#include <cmath>
#include <stdexcept>
#include <utility>

#include "galileo_strategy/operations.hpp"

namespace galileo_strategy
{

ActionRun::ActionRun(Clock clock, ActionBudgets budgets, Start start)
: clock_(std::move(clock)), budgets_(budgets), start_(std::move(start)) {}

void ActionRun::dispatch()
{
  if (sent_ || settled_) {
    return;
  }
  sent_ = true;
  deadline_ = clock_() + budgets_.acceptance;
  auto start = std::move(start_);
  try {
    start(shared_from_this());
  } catch (const std::exception &) {
    transport_error();
  }
}

void ActionRun::accepted(std::function<void()> cancel)
{
  if (settled_ || accepted_) {
    return;
  }
  accepted_ = true;
  cancel_ = std::move(cancel);
  deadline_ = clock_() + budgets_.result;
  if (stopping_) {
    send_cancel();
  }
}

void ActionRun::send_cancel()
{
  // Send once. An acknowledgement only accepts a request: only a terminal
  // result proves the operation has stopped and releases its resource.
  if (cancel_) {
    auto cancel = std::move(cancel_);
    try {
      cancel();
    } catch (const std::exception &) {
      // Keep waiting within the stop budget, then quarantine the resource.
    }
  }
}

void ActionRun::stop(Failure reason)
{
  if (settled_ || stopping_) {
    return;
  }
  stopping_ = true;
  stop_reason_ = reason;
  stop_deadline_ = clock_() + budgets_.cancellation;
  if (!sent_) {
    start_ = nullptr;
    complete(reason);
  } else {
    send_cancel();
  }
}

void ActionRun::cancel()
{
  stop(Failure::kStopped);
}

void ActionRun::transport_error()
{
  stop(Failure::kFault);
}

void ActionRun::complete(Failure failure)
{
  if (settled_) {
    return;
  }
  settled_ = true;
  cancel_ = nullptr;
  start_ = nullptr;
  // A late result releases the channel but cannot turn a reported timeout
  // or unconfirmed stop into a success.
  if (status_ == MotionStatus::kRunning) {
    failure_ = stopping_ ? stop_reason_ : failure;
    status_ = failure_ == Failure::kNone ? MotionStatus::kSucceeded : MotionStatus::kFailed;
  }
}

bool ActionRun::poll()
{
  if (settled_ || !sent_) {
    return false;
  }
  if (!stopping_ && clock_() >= deadline_) {
    stop(accepted_ ? Failure::kTimeout : Failure::kFault);
  }
  if (stopping_ && status_ == MotionStatus::kRunning && clock_() >= stop_deadline_) {
    failure_ = Failure::kFault;
    status_ = MotionStatus::kFailed;
    return true;
  }
  return false;
}

Operations::Operations(ActionRun::Clock clock, ActionBudgets budgets)
: clock_(std::move(clock)), budgets_(budgets)
{
  for (const auto value : {budgets.acceptance, budgets.result, budgets.cancellation}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("action budgets must be finite and positive");
    }
  }
}

OperationPtr Operations::start(const std::string & resource, ActionRun::Start send)
{
  auto & channel = channels_[resource];
  if (channel.queued) {
    return nullptr;
  }
  auto operation = std::make_shared<ActionRun>(clock_, budgets_, std::move(send));
  if (channel.active && !channel.active->settled()) {
    if (!channel.active->stopping() || channel.active->status() != MotionStatus::kRunning ||
      channel.queued)
    {
      return nullptr;
    }
    channel.queued = operation;
  } else {
    channel.active = operation;
    operation->dispatch();
  }
  return operation;
}

std::vector<std::string> Operations::poll()
{
  std::vector<std::string> quarantined;
  for (auto & [resource, channel] : channels_) {
    if (channel.active && channel.active->poll()) {
      quarantined.push_back(resource);
    }
    if (channel.queued) {
      if (channel.queued->settled()) {
        channel.queued.reset();
      } else if (!channel.active || channel.active->settled()) {
        channel.active = std::move(channel.queued);
        channel.active->dispatch();
      } else if (channel.active->status() != MotionStatus::kRunning) {
        channel.queued->transport_error();
        channel.queued.reset();
      }
    }
  }
  return quarantined;
}

void Operations::cancel_all()
{
  for (auto & [resource, channel] : channels_) {
    if (channel.queued) {
      channel.queued->cancel();
    }
    if (channel.active) {
      channel.active->cancel();
    }
  }
}

bool Operations::settled() const
{
  for (const auto & [resource, channel] : channels_) {
    if ((channel.active && !channel.active->settled()) ||
      (channel.queued && !channel.queued->settled()))
    {
      return false;
    }
  }
  return true;
}

bool Operations::finished() const
{
  for (const auto & [resource, channel] : channels_) {
    if ((channel.active && channel.active->status() == MotionStatus::kRunning) ||
      (channel.queued && channel.queued->status() == MotionStatus::kRunning))
    {
      return false;
    }
  }
  return true;
}

}  // namespace galileo_strategy
