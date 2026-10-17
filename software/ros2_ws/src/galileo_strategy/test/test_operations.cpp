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

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "galileo_strategy/operations.hpp"

namespace galileo_strategy
{
namespace
{

struct Harness
{
  double now = 0.0;
  int cancels = 0;
  Operations operations{[this]() {return now;}, {1.0, 10.0, 2.0}};
  std::vector<std::shared_ptr<ActionRun>> sent;

  OperationPtr start(const std::string & resource = "motion")
  {
    return operations.start(resource, [this](const auto & run) {sent.push_back(run);});
  }

  void accept(std::size_t index = 0)
  {
    sent.at(index)->accepted([this]() {++cancels;});
  }

  std::vector<std::string> advance(double seconds)
  {
    now += seconds;
    return operations.poll();
  }
};

TEST(Operations, ConflictingCommandsDoNotReplaceAnOperation)
{
  Harness h;
  auto first = h.start("actuator/arm");
  EXPECT_EQ(h.start("actuator/arm"), nullptr);
  ASSERT_EQ(h.sent.size(), 1u);
  h.sent[0]->complete(Failure::kNone);
  auto next = h.start("actuator/arm");
  first->cancel();
  EXPECT_EQ(first->status(), MotionStatus::kSucceeded);
  EXPECT_EQ(next->status(), MotionStatus::kRunning);
  EXPECT_EQ(h.cancels, 0);
}

TEST(Operations, IndependentResourcesRunTogether)
{
  Harness h;
  auto motion = h.start();
  auto arm = h.start("actuator/arm");
  ASSERT_EQ(h.sent.size(), 2u);
  h.accept(0);
  h.accept(1);
  arm->cancel();
  EXPECT_EQ(h.cancels, 1);
  h.sent[1]->complete(Failure::kStopped);
  EXPECT_EQ(motion->status(), MotionStatus::kRunning);
  EXPECT_EQ(arm->failure(), Failure::kStopped);
}

TEST(Operations, AQueuedSuccessorWaitsForATerminalResult)
{
  Harness h;
  auto first = h.start();
  h.accept();
  first->cancel();
  auto next = h.start();
  ASSERT_NE(next, nullptr);
  EXPECT_EQ(h.start(), nullptr);
  h.advance(0.5);
  EXPECT_EQ(h.sent.size(), 1u);
  EXPECT_FALSE(h.operations.settled());
  EXPECT_FALSE(h.operations.finished());
  h.sent[0]->complete(Failure::kStopped);
  h.operations.poll();
  ASSERT_EQ(h.sent.size(), 2u);
  EXPECT_EQ(first->failure(), Failure::kStopped);
  h.sent[1]->complete(Failure::kNone);
  EXPECT_EQ(next->status(), MotionStatus::kSucceeded);
  EXPECT_EQ(first->status(), MotionStatus::kFailed);
}

TEST(Operations, LostStopFailsWithinBudgetAndQuarantinesTheResource)
{
  Harness h;
  auto first = h.start();
  h.accept();
  first->cancel();
  auto queued = h.start();
  EXPECT_TRUE(h.advance(1.0).empty());
  // Said once, when the stop outlives its budget, not at every tick.
  EXPECT_EQ(h.advance(1.1), std::vector<std::string>{"motion"});
  EXPECT_TRUE(h.advance(0.1).empty());
  EXPECT_EQ(first->failure(), Failure::kFault);
  EXPECT_EQ(queued->failure(), Failure::kFault);
  EXPECT_TRUE(h.operations.finished());
  EXPECT_FALSE(h.operations.settled());
  EXPECT_EQ(h.start(), nullptr);
  EXPECT_EQ(h.sent.size(), 1u);
  // Even a late success cannot rewrite the failure already reported.
  h.sent[0]->complete(Failure::kNone);
  EXPECT_TRUE(h.operations.settled());
  EXPECT_EQ(first->failure(), Failure::kFault);
  EXPECT_NE(h.start(), nullptr);
}

TEST(Operations, LateAcceptanceIsCanceledEvenAfterTheLocalFailure)
{
  Harness h;
  auto first = h.start();
  h.advance(1.1);
  h.advance(2.1);
  EXPECT_EQ(first->status(), MotionStatus::kFailed);
  EXPECT_EQ(h.start(), nullptr);
  h.accept();
  EXPECT_EQ(h.cancels, 1);
  h.sent[0]->complete(Failure::kStopped);
  EXPECT_TRUE(h.operations.settled());
  EXPECT_EQ(first->failure(), Failure::kFault);
}

TEST(Operations, LostResultTriggersCancellationThenReportsTimeout)
{
  Harness h;
  auto first = h.start();
  h.accept();
  h.advance(10.1);
  EXPECT_EQ(h.cancels, 1);
  EXPECT_EQ(first->status(), MotionStatus::kRunning);
  h.sent[0]->complete(Failure::kStopped);
  EXPECT_EQ(first->failure(), Failure::kTimeout);
  EXPECT_TRUE(h.operations.settled());
}

TEST(Operations, CancelAllNeverDispatchesAQueuedGoal)
{
  Harness h;
  auto first = h.start();
  h.accept();
  first->cancel();
  auto queued = h.start();
  h.operations.cancel_all();
  h.sent[0]->complete(Failure::kStopped);
  h.operations.poll();
  EXPECT_EQ(queued->failure(), Failure::kStopped);
  EXPECT_EQ(h.sent.size(), 1u);
  EXPECT_TRUE(h.operations.settled());
}

TEST(Operations, TransportExceptionsAreBoundedAndDoNotReleaseUnknownGoals)
{
  Harness h;
  auto operation = h.operations.start("motion", [](const auto &) {
        throw std::runtime_error("transport failed after dispatch");
    });
  h.advance(2.1);
  EXPECT_EQ(operation->failure(), Failure::kFault);
  EXPECT_FALSE(h.operations.settled());
  EXPECT_EQ(h.start(), nullptr);
}

TEST(Operations, RejectsInvalidBudgets)
{
  EXPECT_THROW(Operations([]() {return 0.0;}, {0.0, 1.0, 1.0}), std::invalid_argument);
}

}  // namespace
}  // namespace galileo_strategy
