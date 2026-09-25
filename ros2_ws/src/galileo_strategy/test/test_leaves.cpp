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

#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "galileo_strategy/leaves.hpp"
#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{
namespace
{

PointTable demo_points()
{
  return PointTable(
    {"start", "tour_a"},
    {{Side::kYellow, {{0.25, 1.0, 0.0}, {0.9, 1.4, 0.0}}},
      {Side::kBlue, {{2.75, 1.0, 3.14}, {2.1, 1.4, 3.14}}}});
}

class FakeRobot : public Robot
{
public:
  double match_time() const override {return clock;}
  double remaining() const override {return 100.0 - clock;}
  Side side() const override {return playing;}
  const PointTable & points() const override {return table;}
  bool start_navigation(const Pose & target) override
  {
    sent.push_back(target);
    status = accept ? NavigationStatus::kRunning : NavigationStatus::kIdle;
    return accept;
  }
  NavigationStatus navigation_status() const override {return status;}
  void cancel_navigation() override
  {
    ++cancels;
    status = NavigationStatus::kIdle;
  }

  double clock = 0.0;
  Side playing = Side::kYellow;
  PointTable table = demo_points();
  bool accept = true;
  NavigationStatus status = NavigationStatus::kIdle;
  std::vector<Pose> sent;
  int cancels = 0;
};

BT::Tree tree_from(const std::string & body, FakeRobot & robot, BT::BehaviorTreeFactory & factory)
{
  register_leaves(factory, &robot);
  return factory.createTreeFromText(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Main\">" + body +
    "</BehaviorTree></root>");
}

TEST(PointTable, RejectsMismatchedAndDuplicateNames)
{
  EXPECT_THROW(
    PointTable({"a"}, {{Side::kYellow, {{0, 0, 0}}}, {Side::kBlue, {}}}),
    std::invalid_argument);
  EXPECT_THROW(
    PointTable({"a", "a"}, {{Side::kYellow, {{0, 0, 0}, {0, 0, 0}}},
      {Side::kBlue, {{0, 0, 0}, {0, 0, 0}}}}),
    std::invalid_argument);
}

TEST(NavigateTo, SendsThePoseOfItsSideAndFollowsTheRoute)
{
  FakeRobot robot;
  robot.playing = Side::kBlue;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<NavigateTo target=\"tour_a\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.sent.size(), 1u);
  EXPECT_DOUBLE_EQ(robot.sent[0].x, 2.1);
  robot.status = NavigationStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST(NavigateTo, FailsOnAnyRouteThatDidNotArrive)
{
  for (const auto outcome : {NavigationStatus::kFailed, NavigationStatus::kIdle}) {
    FakeRobot robot;
    BT::BehaviorTreeFactory factory;
    auto tree = tree_from("<NavigateTo target=\"tour_a\"/>", robot, factory);
    tree.tickOnce();
    robot.status = outcome;
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  }
  FakeRobot refused;
  refused.accept = false;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<NavigateTo target=\"tour_a\"/>", refused, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(NavigateTo, HaltingCancelsTheRoute)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<NavigateTo target=\"tour_a\"/>", robot, factory);
  tree.tickOnce();
  tree.haltTree();
  EXPECT_EQ(robot.cancels, 1);
}

TEST(Wait, CountsMatchTime)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<Wait seconds=\"2.5\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.clock = 2.4;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.clock = 2.5;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST(TimeRemainingAbove, ComparesWithTheMatchClock)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<TimeRemainingAbove seconds=\"25\"/>", robot, factory);
  robot.clock = 74.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  robot.clock = 75.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(IsSide, MatchesTheSideAndRejectsNonsense)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto blue = tree_from("<IsSide side=\"blue\"/>", robot, factory);
  EXPECT_EQ(blue.tickOnce(), BT::NodeStatus::FAILURE);
  robot.playing = Side::kBlue;
  EXPECT_EQ(blue.tickOnce(), BT::NodeStatus::SUCCESS);
  BT::BehaviorTreeFactory other;
  auto green = tree_from("<IsSide side=\"green\"/>", robot, other);
  EXPECT_THROW(green.tickOnce(), BT::RuntimeError);
}

TEST(UnknownTargets, NamesEveryPlaceTheTableLacks)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><NavigateTo target=\"tour_a\"/><NavigateTo target=\"tuor_b\"/></Sequence>",
    robot, factory);
  EXPECT_EQ(unknown_targets(tree, robot.table), std::vector<std::string>{"tuor_b"});
}

TEST(NavigationTargets, ListsPlacesInVisitOrder)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><NavigateTo target=\"tour_a\"/><Wait seconds=\"1\"/>"
    "<NavigateTo target=\"start\"/><NavigateTo target=\"tour_a\"/></Sequence>",
    robot, factory);
  EXPECT_EQ(
    navigation_targets(tree), (std::vector<std::string>{"tour_a", "start", "tour_a"}));
  EXPECT_EQ(robot.table.names(), (std::vector<std::string>{"start", "tour_a"}));
}

TEST(ReturnHome, TheTourGivesWayToTheThroneRoomWhenTimeRunsShort)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence>"
    "  <Fallback>"
    "    <ReactiveSequence>"
    "      <TimeRemainingAbove seconds=\"25\"/>"
    "      <NavigateTo target=\"tour_a\"/>"
    "    </ReactiveSequence>"
    "    <AlwaysSuccess/>"
    "  </Fallback>"
    "  <NavigateTo target=\"start\"/>"
    "</Sequence>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.clock = 80.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(robot.cancels, 1);
  ASSERT_EQ(robot.sent.size(), 2u);
  EXPECT_DOUBLE_EQ(robot.sent[1].x, 0.25);
}

TEST(Themes, EveryTreeLoadsWithTheLeaves)
{
  // Place names are checked against points.yaml by test_themes.py; here the
  // engine proves every node type and port of every theme exists.
  int trees = 0;
  for (const auto & theme : std::filesystem::directory_iterator(GALILEO_STRATEGY_THEMES)) {
    FakeRobot robot;
    BT::BehaviorTreeFactory factory;
    register_leaves(factory, &robot);
    EXPECT_NO_THROW(
        {
          const auto tree = factory.createTreeFromFile(theme.path() / "tree.xml");
          EXPECT_NE(tree.rootNode(), nullptr);
    }) << theme.path();
    ++trees;
  }
  EXPECT_GT(trees, 0);
}

}  // namespace
}  // namespace galileo_strategy
