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

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "galileo_interfaces/action/move_actuator.hpp"
#include "galileo_interfaces/msg/motion_outcome.hpp"
#include "galileo_strategy/failures.hpp"
#include "galileo_strategy/leaves.hpp"
#include "galileo_strategy/playbook.hpp"
#include "galileo_strategy/robot.hpp"

namespace galileo_strategy
{
namespace
{

PointTable demo_points()
{
  // Recalibrate wall constants: 3 is west, mirrored to 2, east.
  return PointTable(
    {"start", "tour_a", "recal"},
    {{Side::kYellow, {{0.25, 1.0, 0.0}, {0.9, 1.4, 0.0}, {0.4, 1.0, 3.14}}},
      {Side::kBlue, {{2.75, 1.0, 3.14}, {2.1, 1.4, 3.14}, {2.6, 1.0, 0.0}}}},
    {{Side::kYellow, {kNoWall, kNoWall, 3}}, {Side::kBlue, {kNoWall, kNoWall, 2}}});
}

class FakeOperation : public Operation
{
public:
  MotionStatus status() const override {return state;}
  Failure failure() const override {return reason;}
  void cancel() override
  {
    state = MotionStatus::kFailed;
    reason = Failure::kStopped;
    on_cancel();
  }
  MotionStatus state = MotionStatus::kRunning;
  Failure reason = Failure::kNone;
  std::function<void()> on_cancel = []() {};
};

class FakeRobot : public Robot
{
public:
  double match_time() const override {return clock;}
  double remaining() const override {return 100.0 - clock;}
  Side side() const override {return playing;}
  const PointTable & points() const override {return table;}
  OperationPtr start_navigation(const Pose & target, const std::string & pace) override
  {
    sent.push_back(target);
    paces_asked.push_back(pace);
    return started();
  }
  OperationPtr start_translation(double distance, bool contact, const std::string & pace) override
  {
    moves.push_back({contact ? "contact" : "translate", distance});
    paces_asked.push_back(pace);
    return started();
  }
  OperationPtr start_rotation(double angle, const std::string & pace) override
  {
    moves.push_back({"rotate", angle});
    paces_asked.push_back(pace);
    return started();
  }
  const std::vector<std::string> & paces() const override {return pace_names;}
  OperationPtr start_recalibration(const Pose & approach, int wall) override
  {
    sent.push_back(approach);
    walls.push_back(wall);
    return started();
  }
  OperationPtr start_nearest_recalibration() override
  {
    ++nearest;
    return started();
  }
  const ActuatorTable & actuators() const override {return actuator_table;}
  OperationPtr start_actuator(const std::string & actuator, const std::string & position) override
  {
    actuator_moves.push_back({actuator, position});
    if (!accept) {
      return nullptr;
    }
    auto operation = std::make_shared<FakeOperation>();
    operation->on_cancel = [this, actuator]() {actuator_cancels.push_back(actuator);};
    actuator_operations[actuator] = operation;
    return operation;
  }

  double clock = 0.0;
  Side playing = Side::kYellow;
  PointTable table = demo_points();
  bool accept = true;
  std::shared_ptr<FakeOperation> motion;
  std::vector<Pose> sent;
  std::vector<std::pair<std::string, double>> moves;
  std::vector<int> walls;
  int nearest = 0;
  int cancels = 0;
  ActuatorTable actuator_table{{{"arm", {"up", "down"}}, {"vacuum", {"idle", "suction"}}}};
  std::vector<std::pair<std::string, std::string>> actuator_moves;
  std::map<std::string, std::shared_ptr<FakeOperation>> actuator_operations;
  std::vector<std::string> actuator_cancels;
  std::vector<std::string> pace_names{"approach"};
  std::vector<std::string> paces_asked;
  std::vector<std::tuple<StoneMove, std::string, int>> stone_moves;
  std::shared_ptr<FakeOperation> stone_operation;

  OperationPtr start_stone_move(StoneMove move, const std::string & element, int count) override
  {
    stone_moves.emplace_back(move, element, count);
    if (!accept) {
      return nullptr;
    }
    stone_operation = std::make_shared<FakeOperation>();
    return stone_operation;
  }

private:
  OperationPtr started()
  {
    if (!accept) {
      return nullptr;
    }
    motion = std::make_shared<FakeOperation>();
    motion->on_cancel = [this]() {++cancels;};
    return motion;
  }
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
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST(NavigateTo, FailsOnAnyRouteThatDidNotArrive)
{
  for (const auto outcome : {MotionStatus::kFailed, MotionStatus::kIdle}) {
    FakeRobot robot;
    BT::BehaviorTreeFactory factory;
    auto tree = tree_from("<NavigateTo target=\"tour_a\"/>", robot, factory);
    tree.tickOnce();
    robot.motion->state = outcome;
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
  EXPECT_EQ(robot.table.names(), (std::vector<std::string>{"start", "tour_a", "recal"}));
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

TEST(ReturnHome, AFailedStepIsSkippedAndTheTourGoesOn)
{
  // The shape galileo_strategy_editor writes: an opponent in the way of one
  // place must not end the whole tour.
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence>"
    "  <Fallback>"
    "    <ReactiveSequence>"
    "      <TimeRemainingAbove seconds=\"25\"/>"
    "      <Sequence name=\"tour\">"
    "        <ForceSuccess><NavigateTo target=\"tour_a\"/></ForceSuccess>"
    "        <ForceSuccess><NavigateTo target=\"recal\"/></ForceSuccess>"
    "      </Sequence>"
    "    </ReactiveSequence>"
    "    <AlwaysSuccess/>"
    "  </Fallback>"
    "  <NavigateTo target=\"start\"/>"
    "</Sequence>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.motion->state = MotionStatus::kFailed;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.sent.size(), 2u) << "the next place, not home";
  EXPECT_DOUBLE_EQ(robot.sent[1].x, 0.4);
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.sent.size(), 3u);
  EXPECT_DOUBLE_EQ(robot.sent[2].x, 0.25) << "then home";
}

TEST(PointTable, KeepsTheEdgeOfEachSideAndRejectsNonsense)
{
  const auto table = demo_points();
  EXPECT_EQ(table.wall(Side::kYellow, "recal"), 3);
  EXPECT_EQ(table.wall(Side::kBlue, "recal"), 2);
  EXPECT_FALSE(table.wall(Side::kYellow, "tour_a"));
  EXPECT_THROW(
    PointTable(
      {"a"}, {{Side::kYellow, {{0, 0, 0}}}, {Side::kBlue, {{0, 0, 0}}}},
      {{Side::kYellow, {7}}}),
    std::invalid_argument);
}

TEST(Translate, SendsItsDistanceOnEitherSide)
{
  FakeRobot robot;
  robot.playing = Side::kBlue;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<Translate distance=\"-0.1\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.moves.size(), 1u);
  EXPECT_DOUBLE_EQ(robot.moves[0].second, -0.1);
  EXPECT_EQ(robot.moves[0].first, "translate");
  robot.motion->state = MotionStatus::kFailed;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(Translate, AsksForAContactApproachOnlyWhenTold)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<Translate distance=\"0.085\" contact=\"true\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.moves.size(), 1u);
  EXPECT_EQ(robot.moves[0], (std::pair<std::string, double>{"contact", 0.085}));
}

TEST(MotionLeaf, AsksForItsPaceOrTheFullProfile)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><NavigateTo target=\"tour_a\"/>"
    "<Translate distance=\"0.1\" contact=\"true\" pace=\"approach\"/>"
    "<Rotate angle=\"0.5\" pace=\"approach\"/></Sequence>", robot, factory);
  for (int step = 0; step < 3; ++step) {
    tree.tickOnce();
    robot.motion->state = MotionStatus::kSucceeded;
  }
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(robot.paces_asked, (std::vector<std::string>{"", "approach", "approach"}));
}

TEST(Rotate, BlueTurnsTheOtherWay)
{
  for (const auto side : {Side::kYellow, Side::kBlue}) {
    FakeRobot robot;
    robot.playing = side;
    BT::BehaviorTreeFactory factory;
    auto tree = tree_from("<Rotate angle=\"1.5\"/>", robot, factory);
    tree.tickOnce();
    ASSERT_EQ(robot.moves.size(), 1u);
    EXPECT_DOUBLE_EQ(robot.moves[0].second, side == Side::kBlue ? -1.5 : 1.5);
    robot.motion->state = MotionStatus::kSucceeded;
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  }
}

TEST(Recalibrate, DocksTheMirroredEdgeFromItsPlaceAndCancelsWhenHalted)
{
  FakeRobot robot;
  robot.playing = Side::kBlue;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<Recalibrate target=\"recal\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.walls, std::vector<int>{2});
  EXPECT_DOUBLE_EQ(robot.sent[0].x, 2.6);
  tree.haltTree();
  EXPECT_EQ(robot.cancels, 1);
}

TEST(Recalibrate, APlaceWithoutEdgeFails)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<Recalibrate target=\"tour_a\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(targets_without_wall(tree, robot.table), std::vector<std::string>{"tour_a"});
}

TEST(Recalibrate, WithoutATargetDocksTheNearestEdge)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><Recalibrate/><NavigateTo target=\"tour_a\"/></Sequence>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(robot.nearest, 1);
  EXPECT_TRUE(robot.walls.empty());
  // Nothing to check at load, nothing to draw: no place is named.
  EXPECT_TRUE(unknown_targets(tree, robot.table).empty());
  EXPECT_TRUE(targets_without_wall(tree, robot.table).empty());
  EXPECT_EQ(navigation_targets(tree), std::vector<std::string>{"tour_a"});
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
}

TEST(Recalibrate, WithoutADockableEdgeFailsRefused)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Fallback><Recalibrate/><FailedBecause reason=\"refused\"/></Fallback>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kRefused;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

// Writes XML files for one test and removes them after it.
class Files
{
public:
  Files()
  : folder_(std::filesystem::temp_directory_path() /
      ("galileo_strategy_" + std::to_string(counter_++)))
  {
    std::filesystem::create_directories(folder_);
  }
  ~Files() {std::filesystem::remove_all(folder_);}

  std::string write(const std::string & name, const std::string & trees)
  {
    const auto path = folder_ / name;
    std::ofstream(path) << "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\">" <<
      trees << "</root>";
    return path.string();
  }

private:
  static inline int counter_ = 0;
  std::filesystem::path folder_;
};

const char kGoAndBack[] =
  "<BehaviorTree ID=\"GoAndBack\"><Sequence>"
  "<NavigateTo target=\"{place}\"/><NavigateTo target=\"start\"/>"
  "</Sequence></BehaviorTree>"
  "<TreeNodesModel><SubTree ID=\"GoAndBack\"><input_port name=\"place\"/></SubTree>"
  "</TreeNodesModel>";

std::string main_tree(const std::string & body)
{
  return "<BehaviorTree ID=\"Main\">" + body + "</BehaviorTree>";
}

TEST(ReadSequences, NamesEachSubtreeWithItsDeclaredParameters)
{
  Files files;
  const auto sequences = read_sequences(
    files.write("go.xml", kGoAndBack + main_tree("<AlwaysSuccess/>")));
  ASSERT_EQ(sequences.size(), 2u);
  EXPECT_EQ(sequences[0].name, "GoAndBack");
  EXPECT_EQ(sequences[0].parameters, std::vector<std::string>{"place"});
  EXPECT_TRUE(sequences[1].parameters.empty());
}

TEST(ReadSequences, RejectsWhatIsNotAPlaceParameterOfAKnownSubtree)
{
  Files files;
  EXPECT_THROW(
    read_sequences(files.write(
      "out.xml", main_tree("<AlwaysSuccess/>") +
      "<TreeNodesModel><SubTree ID=\"Main\"><output_port name=\"x\"/></SubTree>"
      "</TreeNodesModel>")),
    std::invalid_argument);
  EXPECT_THROW(
    read_sequences(files.write(
      "orphan.xml", main_tree("<AlwaysSuccess/>") +
      "<TreeNodesModel><SubTree ID=\"Ghost\"/></TreeNodesModel>")),
    std::invalid_argument);
  EXPECT_THROW(read_sequences(files.write("broken.xml", "<BehaviorTree")), std::invalid_argument);
}

TEST(Playbook, PlaysASequenceAloneAtTheGivenPlaceOfItsSide)
{
  Files files;
  FakeRobot robot;
  robot.playing = Side::kBlue;
  Playbook playbook(
    &robot, files.write("tree.xml", main_tree("<AlwaysSuccess/>")),
    {files.write("go.xml", kGoAndBack)}, demo_points());
  ASSERT_EQ(playbook.sequences().size(), 1u);
  auto tree = playbook.sequence_tree("GoAndBack", {{"place", "tour_a"}});
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(robot.sent.size(), 2u);
  EXPECT_DOUBLE_EQ(robot.sent[0].x, 2.1);
  EXPECT_DOUBLE_EQ(robot.sent[1].x, 2.75);
}

TEST(Playbook, RefusesToPlayWithoutExactlyItsKnownPlaces)
{
  Files files;
  FakeRobot robot;
  Playbook playbook(
    &robot, files.write("tree.xml", main_tree("<AlwaysSuccess/>")),
    {files.write("go.xml", kGoAndBack)}, demo_points());
  EXPECT_THROW(playbook.sequence_tree("GoAndBack", {}), std::invalid_argument);
  EXPECT_THROW(
    playbook.sequence_tree("GoAndBack", {{"place", "tuor_a"}}), std::invalid_argument);
  EXPECT_THROW(
    playbook.sequence_tree("GoAndBack", {{"place", "tour_a"}, {"speed", "start"}}),
    std::invalid_argument);
  EXPECT_THROW(playbook.sequence_tree("Main", {}), std::invalid_argument);
  EXPECT_THROW(playbook.sequence_tree("Nothing", {}), std::invalid_argument);
}

TEST(Playbook, TheMatchTreeCallsSequencesAndShowsTheirPlacesOnTheRoute)
{
  Files files;
  FakeRobot robot;
  Playbook playbook(
    &robot, files.write(
      "tree.xml", main_tree(
        "<Sequence><SubTree ID=\"GoAndBack\" place=\"tour_a\"/>"
        "<NavigateTo target=\"tour_a\"/></Sequence>")),
    {files.write("go.xml", kGoAndBack)}, demo_points());
  EXPECT_EQ(playbook.route(), (std::vector<std::string>{"tour_a", "start", "tour_a"}));
  auto tree = playbook.match_tree();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.sent.size(), 1u);
  EXPECT_DOUBLE_EQ(robot.sent[0].x, 0.9);
}

TEST(Playbook, APlaceTriedAgainIsOneVisitOnTheRoute)
{
  Files files;
  FakeRobot robot;
  Playbook playbook(
    &robot, files.write(
      "tree.xml", main_tree(
        "<Sequence><Fallback><NavigateTo target=\"tour_a\"/>"
        "<Sequence><FailedBecause reason=\"blocked\"/><NavigateTo target=\"tour_a\"/>"
        "</Sequence><NavigateTo target=\"recal\"/></Fallback>"
        "<NavigateTo target=\"recal\"/><NavigateTo target=\"start\"/></Sequence>")),
    {}, demo_points());
  EXPECT_EQ(playbook.route(), (std::vector<std::string>{"tour_a", "recal", "start"}));
}

TEST(Playbook, AParameterIsCheckedForAWallWhereItIsGiven)
{
  Files files;
  FakeRobot robot;
  const auto dock = files.write(
    "dock.xml",
    "<BehaviorTree ID=\"Dock\"><Recalibrate target=\"{place}\"/></BehaviorTree>"
    "<TreeNodesModel><SubTree ID=\"Dock\"><input_port name=\"place\"/></SubTree>"
    "</TreeNodesModel>");
  Playbook playbook(
    &robot, files.write("tree.xml", main_tree("<AlwaysSuccess/>")), {dock}, demo_points());
  EXPECT_THROW(playbook.sequence_tree("Dock", {{"place", "tour_a"}}), std::invalid_argument);
  EXPECT_NO_THROW(playbook.sequence_tree("Dock", {{"place", "recal"}}));
  EXPECT_ANY_THROW(
    Playbook(
      &robot, files.write("bad.xml", main_tree("<SubTree ID=\"Dock\" place=\"start\"/>")),
      {dock}, demo_points()));
}

TEST(Playbook, EveryMistakeStopsTheStartup)
{
  Files files;
  FakeRobot robot;
  const auto go = files.write("go.xml", kGoAndBack);
  const auto plain = files.write("tree.xml", main_tree("<AlwaysSuccess/>"));
  const auto build = [&](const std::string & tree, const std::vector<std::string> & sequences) {
      Playbook(&robot, tree, sequences, demo_points());
    };
  // A place the table lacks, given by the match tree or named by a sequence.
  EXPECT_ANY_THROW(
    build(
      files.write("typo.xml", main_tree("<SubTree ID=\"GoAndBack\" place=\"tuor_a\"/>")),
      {go}));
  EXPECT_ANY_THROW(
    build(
      plain, {files.write(
          "literal.xml",
          "<BehaviorTree ID=\"Lost\"><NavigateTo target=\"nowhere\"/></BehaviorTree>")}));
  // A parameter the tree forgets, or one the sequence reads undeclared.
  EXPECT_ANY_THROW(
    build(files.write("forgot.xml", main_tree("<SubTree ID=\"GoAndBack\"/>")), {go}));
  EXPECT_ANY_THROW(
    build(
      plain, {files.write(
          "undeclared.xml",
          "<BehaviorTree ID=\"Stray\"><NavigateTo target=\"{there}\"/></BehaviorTree>")}));
  // Recalibrating from a place that names no edge.
  EXPECT_ANY_THROW(
    build(files.write("edge.xml", main_tree("<Recalibrate target=\"tour_a\"/>")), {}));
  // One name, one sequence.
  EXPECT_ANY_THROW(build(plain, {go, files.write("again.xml", kGoAndBack)}));
  EXPECT_ANY_THROW(
    build(files.write("clash.xml", main_tree("<AlwaysSuccess/>") + kGoAndBack), {go}));
}

TEST(ActuatorTable, KnowsEachActuatorByItsPositionsAndRejectsNonsense)
{
  const ActuatorTable table({{"arm", {"up", "down"}}});
  EXPECT_TRUE(table.contains("arm") && table.contains("arm", "down"));
  EXPECT_FALSE(table.contains("arm", "middle") || table.contains("gripper", "down"));
  EXPECT_THROW(ActuatorTable({{"arm", {}}}), std::invalid_argument);
  EXPECT_THROW(ActuatorTable({{"arm", {"up", "up"}}}), std::invalid_argument);
}

TEST(MoveActuator, MovesTheActuatorAndFollowsItsVerdict)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<MoveActuator actuator=\"arm\" position=\"down\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.actuator_moves.size(), 1u);
  EXPECT_EQ(robot.actuator_moves[0], (std::pair<std::string, std::string>{"arm", "down"}));
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.actuator_operations["arm"]->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(robot.cancels, 0) << "an actuator never touches the motion";
}

TEST(MoveActuator, FailsWhenRefusedOrNotReached)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<MoveActuator actuator=\"arm\" position=\"down\"/>", robot, factory);
  robot.accept = false;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  robot.accept = true;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.actuator_operations["arm"]->state = MotionStatus::kFailed;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(MoveActuator, RunsAlongsideAMotionAndHaltingCancelsOnlyItself)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Parallel success_count=\"2\" failure_count=\"1\">"
    "<NavigateTo target=\"tour_a\"/><MoveActuator actuator=\"arm\" position=\"down\"/>"
    "</Parallel>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(robot.sent.size(), 1u);
  EXPECT_EQ(robot.actuator_moves.size(), 1u);
  tree.haltTree();
  EXPECT_EQ(robot.actuator_cancels, std::vector<std::string>{"arm"});
  EXPECT_EQ(robot.cancels, 1);
}

// A quarry and a tower, served by places named after them (ADR-040).
PointTable stone_points()
{
  return PointTable(
    {"start", "quarry_center_south", "tower_south"},
    {{Side::kYellow, {{0.25, 1.0, 0.0}, {1.26, 0.5, 0.0}, {0.75, 0.4, 3.14}}},
      {Side::kBlue, {{2.75, 1.0, 3.14}, {1.74, 0.5, 3.14}, {2.25, 0.4, 0.0}}}},
    {},
    {{Side::kYellow, {"", "quarry_center_south", "yellow_tower_south"}},
      {Side::kBlue, {"", "quarry_center_south", "blue_tower_south"}}},
    {"", "quarry", "tower"});
}

TEST(PointTable, KnowsTheElementEachPlaceServesOnEachSide)
{
  const auto table = stone_points();
  EXPECT_EQ(table.element(Side::kBlue, "tower_south"), "blue_tower_south");
  EXPECT_EQ(table.role("tower_south"), "tower");
  EXPECT_FALSE(table.element(Side::kYellow, "start"));
  EXPECT_EQ(table.role("start"), "");
  // An element on one side only, or a role without an element, is refused.
  EXPECT_THROW(
    PointTable(
      {"a"}, {{Side::kYellow, {{1, 1, 0}}}, {Side::kBlue, {{2, 1, 0}}}}, {},
      {{Side::kYellow, {"x"}}, {Side::kBlue, {""}}}, {"quarry"}),
    std::invalid_argument);
}

TEST(StoneLeaf, RecordsOnTheElementOfItsSideAndFollowsTheVerdict)
{
  FakeRobot robot;
  robot.table = stone_points();
  robot.playing = Side::kBlue;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><TakeStones place=\"quarry_center_south\" count=\"3\"/>"
    "<PutStones place=\"tower_south\"/></Sequence>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  robot.stone_operation->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.stone_moves.size(), 2u);
  EXPECT_EQ(robot.stone_moves[0], std::make_tuple(StoneMove::kTake, "quarry_center_south", 3));
  EXPECT_EQ(robot.stone_moves[1], std::make_tuple(StoneMove::kPut, "blue_tower_south", 1));
  // The believed table refuses: the tree reads it as any refusal.
  robot.stone_operation->state = MotionStatus::kFailed;
  robot.stone_operation->reason = Failure::kRefused;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.rootBlackboard()->get<std::string>("failure"), "refused");
}

TEST(StoneLeaf, APlaceServingNoElementIsRefusedWithoutAsking)
{
  FakeRobot robot;
  robot.table = stone_points();
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<TakeStones place=\"start\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(robot.stone_moves.empty());
}

TEST(Playbook, StonesMoveOnlyFromQuarriesAndOntoTowersOrWalls)
{
  Files files;
  FakeRobot robot;
  const auto build = [&](const std::string & body) {
      Playbook(&robot, files.write("tree.xml", main_tree(body)), {}, stone_points());
    };
  EXPECT_NO_THROW(build(
      "<Sequence><TakeStones place=\"quarry_center_south\"/>"
      "<PutStones place=\"tower_south\"/></Sequence>"));
  EXPECT_THROW(build("<TakeStones place=\"tower_south\"/>"), std::invalid_argument);
  EXPECT_THROW(build("<PutStones place=\"quarry_center_south\"/>"), std::invalid_argument);
  EXPECT_THROW(build("<PutStones place=\"start\"/>"), std::invalid_argument);
  EXPECT_THROW(build("<PutStones place=\"nowhere\"/>"), std::invalid_argument);
  // One record of stones at a time: the game channel takes no second one.
  EXPECT_THROW(
    build(
      "<Parallel success_count=\"2\" failure_count=\"1\">"
      "<TakeStones place=\"quarry_center_south\"/><PutStones place=\"tower_south\"/>"
      "</Parallel>"),
    std::invalid_argument);
}

TEST(Playbook, AnActuatorMoveRobotYamlDoesNotDescribeStopsTheStartup)
{
  Files files;
  FakeRobot robot;
  const auto build = [&](const std::string & body) {
      Playbook(&robot, files.write("tree.xml", main_tree(body)), {}, demo_points());
    };
  EXPECT_NO_THROW(build("<MoveActuator actuator=\"vacuum\" position=\"suction\"/>"));
  EXPECT_ANY_THROW(build("<MoveActuator actuator=\"arm\" position=\"middle\"/>"));
  EXPECT_ANY_THROW(build("<MoveActuator actuator=\"gripper\" position=\"down\"/>"));
  // A sequence parameter is a place: it never names an actuator position.
  EXPECT_ANY_THROW(
    Playbook(
      &robot, files.write("plain.xml", main_tree("<AlwaysSuccess/>")),
      {files.write(
          "grab.xml",
          "<BehaviorTree ID=\"Grab\"><MoveActuator actuator=\"arm\" position=\"{p}\"/>"
          "</BehaviorTree><TreeNodesModel><SubTree ID=\"Grab\"><input_port name=\"p\"/>"
          "</SubTree></TreeNodesModel>")},
      demo_points()));
}

TEST(Playbook, AConstructionPositionOnlyServesASequenceThatPutsStones)
{
  Files files;
  FakeRobot robot;
  robot.actuator_table = ActuatorTable(
    {{"arm", {"up", "down"}}, {"vacuum", {"idle", "suction"}}}, {{"arm", {"up"}}});
  const auto build = [&](const std::string & body, const std::vector<std::string> & sequences) {
      Playbook(&robot, files.write("tree.xml", main_tree(body)), sequences, stone_points());
    };
  EXPECT_NO_THROW(build("<MoveActuator actuator=\"arm\" position=\"down\"/>", {}));
  EXPECT_NO_THROW(
    build(
      "<Sequence><MoveActuator actuator=\"arm\" position=\"up\"/>"
      "<PutStones place=\"tower_south\"/></Sequence>", {}));
  EXPECT_THROW(
    build("<MoveActuator actuator=\"arm\" position=\"up\"/>", {}), std::invalid_argument);
  // The stones are put by the same sequence, not by whoever calls it.
  const auto raise = files.write(
    "raise.xml",
    "<BehaviorTree ID=\"Raise\"><MoveActuator actuator=\"arm\" position=\"up\"/>"
    "</BehaviorTree>");
  EXPECT_THROW(
    build(
      "<Sequence><SubTree ID=\"Raise\"/><PutStones place=\"tower_south\"/></Sequence>",
      {raise}),
    std::invalid_argument);
  EXPECT_THROW(
    ActuatorTable({{"arm", {"up"}}}, {{"arm", {"top"}}}), std::invalid_argument);
}

TEST(Playbook, APaceRobotYamlDoesNotDescribeStopsTheStartup)
{
  Files files;
  FakeRobot robot;
  const auto build = [&](const std::string & body) {
      Playbook(&robot, files.write("tree.xml", main_tree(body)), {}, demo_points());
    };
  EXPECT_NO_THROW(build("<Translate distance=\"0.1\" pace=\"approach\"/>"));
  EXPECT_ANY_THROW(build("<Translate distance=\"0.1\" pace=\"aproach\"/>"));
  EXPECT_ANY_THROW(build("<NavigateTo target=\"tour_a\" pace=\"fast\"/>"));
  EXPECT_ANY_THROW(build("<Rotate angle=\"1\" pace=\"slow\"/>"));
}

TEST(Themes, EveryTreeAndSequenceLoadsWithTheLeaves)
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
          const auto sequences = theme.path() / "sequences";
          if (std::filesystem::is_directory(sequences)) {
            for (const auto & file : std::filesystem::directory_iterator(sequences)) {
              factory.registerBehaviorTreeFromFile(file.path());
              for (const auto & sequence : read_sequences(file.path())) {
                auto blackboard = BT::Blackboard::create();
                for (const auto & parameter : sequence.parameters) {
                  blackboard->set(parameter, std::string("start"));
                }
                EXPECT_NE(factory.createTree(sequence.name, blackboard).rootNode(), nullptr);
              }
            }
          }
          const auto tree = factory.createTreeFromFile(theme.path() / "tree.xml");
          EXPECT_NE(tree.rootNode(), nullptr);
    }) << theme.path();
    ++trees;
  }
  EXPECT_GT(trees, 0);
}

std::string last_failure(BT::Tree & tree)
{
  return tree.rootBlackboard()->get<std::string>("failure");
}

TEST(Failures, EveryMotionOutcomeReadsAsAStrategyDecides)
{
  using galileo_interfaces::msg::MotionOutcome;
  const std::vector<std::pair<std::uint8_t, Failure>> expected{
    {MotionOutcome::UNKNOWN, Failure::kFault},
    {MotionOutcome::SUCCEEDED, Failure::kNone},
    {MotionOutcome::CANCELED, Failure::kStopped},
    {MotionOutcome::BLOCKED, Failure::kBlocked},
    {MotionOutcome::TIMEOUT, Failure::kTimeout},
    {MotionOutcome::ESTOPPED, Failure::kStopped},
    {MotionOutcome::ODOM_STALE, Failure::kFault},
    {MotionOutcome::INTERNAL_ERROR, Failure::kFault},
    {MotionOutcome::PREEMPTED, Failure::kBlocked},
    {MotionOutcome::NO_CONTACT, Failure::kLost},
    {MotionOutcome::HAL_REJECTED, Failure::kRefused},
    {MotionOutcome::NO_ROUTE, Failure::kRefused},
    {MotionOutcome::AUTHORITY_LOST, Failure::kStopped},
    {MotionOutcome::TRANSPORT_LOST, Failure::kFault},
    {MotionOutcome::CONTACT_UNCONFIRMED, Failure::kBlocked},
    {MotionOutcome::POSE_CHANGED, Failure::kFault},
    // Only SUCCEEDED ends a strategy motion: an inference reaching this far
    // was not judged by galileo_localization.
    {MotionOutcome::CONTACT_INFERRED, Failure::kFault},
    {MotionOutcome::CALIBRATION_INCONSISTENT, Failure::kBlocked},
    {200, Failure::kFault},
  };
  for (const auto & [code, failure] : expected) {
    EXPECT_EQ(motion_failure_of(code), failure) << static_cast<int>(code);
  }
}

TEST(Failures, EveryActuatorResultReadsAsAStrategyDecides)
{
  using Result = galileo_interfaces::action::MoveActuator::Result;
  EXPECT_EQ(actuator_failure_of(Result::REACHED), Failure::kNone);
  EXPECT_EQ(actuator_failure_of(Result::COMMANDED), Failure::kNone);
  EXPECT_EQ(actuator_failure_of(Result::BLOCKED), Failure::kBlocked);
  EXPECT_EQ(actuator_failure_of(Result::REFUSED), Failure::kRefused);
  for (const auto code : {Result::INTERRUPTED, Result::PREEMPTED, Result::CANCELED}) {
    EXPECT_EQ(actuator_failure_of(code), Failure::kStopped);
  }
  EXPECT_EQ(actuator_failure_of(0), Failure::kFault);
}

TEST(Failures, EachWordNamesOneFailureBothWays)
{
  for (const auto failure : {Failure::kNone, Failure::kBlocked, Failure::kTimeout,
      Failure::kRefused, Failure::kStopped, Failure::kLost, Failure::kFault})
  {
    EXPECT_EQ(failure_named(failure_name(failure)), failure);
  }
  EXPECT_FALSE(failure_named("stuck"));
}

TEST(MotionLeaf, ReportsWhyItEndedOnTheMatchBlackboard)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<NavigateTo target=\"tour_a\"/>", robot, factory);
  tree.tickOnce();
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kBlocked;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(last_failure(tree), "blocked");
  tree.tickOnce();
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(last_failure(tree), "none");
  // A failure whose cause went missing is never read as none.
  tree.tickOnce();
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kNone;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(last_failure(tree), "fault");
}

TEST(MotionLeaf, AMotionThatCannotStartIsRefusedAndTheReasonCanGoElsewhere)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><NavigateTo target=\"nowhere\" reason=\"{why}\"/></Sequence>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.rootBlackboard()->get<std::string>("why"), "refused");
  EXPECT_FALSE(tree.rootBlackboard()->getAnyLocked("failure"));
}

TEST(MoveActuator, ReportsWhyItEnded)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<MoveActuator actuator=\"arm\" position=\"down\"/>", robot, factory);
  tree.tickOnce();
  robot.actuator_operations["arm"]->state = MotionStatus::kFailed;
  robot.actuator_operations["arm"]->reason = Failure::kBlocked;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(last_failure(tree), "blocked");
}

TEST(FailedBecause, MatchesOnlyTheReasonOfTheLastFailure)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence><ForceSuccess><NavigateTo target=\"tour_a\"/></ForceSuccess>"
    "<FailedBecause reason=\"blocked\"/></Sequence>", robot, factory);
  tree.tickOnce();
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kTimeout;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  tree.tickOnce();
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kBlocked;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  tree.tickOnce();
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE) << "a success clears the failure";
}

TEST(FailedBecause, NothingHasFailedBeforeTheFirstMove)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from("<FailedBecause reason=\"blocked\"/>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(FailedBecause, AMisspeltReasonStopsTheTreeFromLoading)
{
  for (const auto * reason : {"stuck", "none", ""}) {
    FakeRobot robot;
    BT::BehaviorTreeFactory factory;
    EXPECT_ANY_THROW(
      tree_from("<FailedBecause reason=\"" + std::string(reason) + "\"/>", robot, factory))
      << reason;
  }
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  EXPECT_ANY_THROW(tree_from("<FailedBecause/>", robot, factory));
}

TEST(FailedBecause, ABlockedPlaceIsTriedAgainARefusedOneIsNot)
{
  // What a theme writes to wait for an opponent to pass, once.
  const std::string retry =
    "<Fallback>"
    "  <NavigateTo target=\"tour_a\"/>"
    "  <Sequence>"
    "    <FailedBecause reason=\"blocked\"/>"
    "    <Wait seconds=\"1\"/>"
    "    <NavigateTo target=\"tour_a\"/>"
    "  </Sequence>"
    "</Fallback>";
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(retry, robot, factory);
  tree.tickOnce();
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kBlocked;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING) << "waiting for the way to clear";
  robot.clock = 1.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(robot.sent.size(), 2u);
  robot.motion->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);

  FakeRobot refused;
  refused.accept = false;
  BT::BehaviorTreeFactory other;
  auto again = tree_from(retry, refused, other);
  EXPECT_EQ(again.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(refused.sent.size(), 1u) << "an unreachable place is not tried twice";
}

TEST(FailedBecause, AFailureInsideASequenceReachesItsCaller)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  register_leaves(factory, &robot);
  auto tree = factory.createTreeFromText(
    "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\">"
    "<BehaviorTree ID=\"Main\"><Sequence>"
    "  <ForceSuccess><SubTree ID=\"Go\" place=\"tour_a\"/></ForceSuccess>"
    "  <FailedBecause reason=\"timeout\"/>"
    "</Sequence></BehaviorTree>"
    "<BehaviorTree ID=\"Go\"><NavigateTo target=\"{place}\"/></BehaviorTree>"
    "</root>");
  tree.tickOnce();
  robot.motion->state = MotionStatus::kFailed;
  robot.motion->reason = Failure::kTimeout;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST(Flags, ARaisedFlagIsSeenLoweredOrNeverSetIsNot)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto tree = tree_from(
    "<Sequence>"
    "  <Inverter><FlagIs flag=\"holding\"/></Inverter>"
    "  <FlagIs flag=\"holding\" value=\"false\"/>"
    "  <SetFlag flag=\"holding\"/>"
    "  <FlagIs flag=\"holding\"/>"
    "  <SetFlag flag=\"holding\" value=\"false\"/>"
    "  <FlagIs flag=\"holding\" value=\"false\"/>"
    "</Sequence>", robot, factory);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(tree.rootBlackboard()->get<bool>("flag_holding"));
}

TEST(Flags, AFlagRaisedInsideASequenceIsSeenByItsCaller)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  register_leaves(factory, &robot);
  auto tree = factory.createTreeFromText(
    "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\">"
    "<BehaviorTree ID=\"Main\"><Sequence>"
    "  <SubTree ID=\"Grab\"/><FlagIs flag=\"holding\"/>"
    "</Sequence></BehaviorTree>"
    "<BehaviorTree ID=\"Grab\"><SetFlag flag=\"holding\"/></BehaviorTree>"
    "</root>");
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(flags_written(tree), std::vector<std::string>{"holding"});
  EXPECT_EQ(flags_read(tree), std::vector<std::string>{"holding"});
}

TEST(Flags, ABadNameOrValueStopsTheTreeFromLoading)
{
  for (const std::string body : {
        "<SetFlag flag=\"Holding\"/>", "<SetFlag/>", "<FlagIs flag=\"{place}\"/>",
        "<SetFlag flag=\"holding\" value=\"yes\"/>"})
  {
    FakeRobot robot;
    BT::BehaviorTreeFactory factory;
    EXPECT_ANY_THROW(tree_from(body, robot, factory)) << body;
  }
}

TEST(Playbook, AFlagReadThatNothingSetsStopsTheStartup)
{
  FakeRobot robot;
  Files files;
  const auto grab = files.write(
    "grab.xml", "<BehaviorTree ID=\"Grab\"><SetFlag flag=\"holding\"/></BehaviorTree>");
  EXPECT_NO_THROW(
    Playbook(
      &robot, files.write(
        "good.xml", main_tree(
          "<Sequence><SubTree ID=\"Grab\"/><FlagIs flag=\"holding\"/></Sequence>")),
      {grab}, demo_points()));
  EXPECT_ANY_THROW(
    Playbook(
      &robot, files.write(
        "typo.xml", main_tree("<Sequence><SubTree ID=\"Grab\"/><FlagIs flag=\"holdin\"/>"
        "</Sequence>")),
      {grab}, demo_points()));
}

TEST(MoveActuator, EachLeafKeepsItsOwnResultAndCancellation)
{
  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
  auto first = tree_from("<MoveActuator actuator=\"arm\" position=\"up\"/>", robot, factory);
  auto second = factory.createTreeFromText(
    "<root BTCPP_format=\"4\">" + main_tree(
      "<MoveActuator actuator=\"arm\" position=\"down\"/>") + "</root>");
  EXPECT_EQ(first.tickOnce(), BT::NodeStatus::RUNNING);
  const auto original = robot.actuator_operations.at("arm");
  EXPECT_EQ(second.tickOnce(), BT::NodeStatus::RUNNING);
  robot.actuator_operations.at("arm")->state = MotionStatus::kSucceeded;
  EXPECT_EQ(first.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(second.tickOnce(), BT::NodeStatus::SUCCESS);
  first.haltTree();
  EXPECT_EQ(original->reason, Failure::kStopped);
  EXPECT_EQ(robot.actuator_operations.at("arm")->state, MotionStatus::kSucceeded);
}

// The places of the walls theme its match tree names (points.yaml), each
// serving its element; the poses do not matter to the tree.
PointTable walls_points()
{
  const std::vector<std::string> names{
    "start", "quarry_south_outer", "wall_south_diagonal", "quarry_south_inner",
    "quarry_center_south", "wall_front", "quarry_north_outer", "wall_north",
    "quarry_north_inner", "quarry_center_north", "wall_north_diagonal", "grail",
    "home_loaded", "courtyard_recalibration", "place_1"};
  std::map<Side, std::vector<std::string>> elements;
  std::vector<std::string> roles;
  for (const auto & name : names) {
    const bool quarry = name.rfind("quarry_", 0) == 0;
    const bool team = name.rfind("wall_", 0) == 0 || name == "grail";
    elements[Side::kYellow].push_back(quarry ? name : team ? "yellow_" + name : "");
    elements[Side::kBlue].push_back(quarry ? name : team ? "blue_" + name : "");
    roles.push_back(quarry ? "quarry" : name == "grail" ? "grail" : team ? "wall" : "");
  }
  std::vector<Pose> yellow, blue;
  std::vector<int> walls;
  for (std::size_t i = 0; i < names.size(); ++i) {
    yellow.push_back({0.25 + 0.1 * static_cast<double>(i), 1.0, 0.0});
    blue.push_back({2.75 - 0.1 * static_cast<double>(i), 1.0, 3.14});
    // The recalibration before the Graal docks the west edge (yellow side).
    walls.push_back(names[i] == "courtyard_recalibration" ? 3 : kNoWall);
  }
  return PointTable(
    names, {{Side::kYellow, yellow}, {Side::kBlue, blue}},
    {{Side::kYellow, walls}, {Side::kBlue, walls}}, elements, roles);
}

TEST(Themes, WallsComesHomeWithTheLiftRaisedWhenTimeStopsAWallSetDown)
{
  // The time limit falls with the stack set down on the wall zone and the
  // rows still sucking: turning would drag it and end blocked, so the lift
  // raises it before the robot drives home.
  FakeRobot robot;
  robot.table = walls_points();
  robot.actuator_table = ActuatorTable{{
    {"lift", {"down", "carry"}}, {"vacuum_low", {"suction", "release"}},
    {"vacuum_middle", {"suction", "release"}}, {"vacuum_high", {"suction", "release"}},
    {"grail_lift", {"down", "up"}}}};
  const std::filesystem::path theme = std::filesystem::path(GALILEO_STRATEGY_THEMES) / "walls";
  std::vector<std::string> sequences;
  for (const auto & file : std::filesystem::directory_iterator(theme / "sequences")) {
    sequences.push_back(file.path().string());
  }
  Playbook playbook(&robot, (theme / "tree.xml").string(), sequences, robot.table);
  auto tree = playbook.match_tree();
  const auto lowered = [&robot]() {
      return std::count(
        robot.actuator_moves.begin(), robot.actuator_moves.end(),
        std::make_pair(std::string("lift"), std::string("down")));
    };
  // Every move succeeds until the second lowering, the first wall's: the
  // first took the stack.
  for (int ticks = 0; lowered() < 2; ++ticks) {
    ASSERT_LT(ticks, 200) << "the first wall is never set down";
    ASSERT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    for (auto * operation : {robot.motion.get(), robot.stone_operation.get()}) {
      if (operation) {
        operation->state = MotionStatus::kSucceeded;
      }
    }
    for (auto & [actuator, operation] : robot.actuator_operations) {
      if (lowered() < 2 || actuator != "lift") {
        operation->state = MotionStatus::kSucceeded;
      }
    }
    robot.clock += 0.5;
  }
  const auto visited = robot.sent.size();
  robot.clock = 86.0;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(robot.actuator_cancels, std::vector<std::string>{"lift"});
  EXPECT_EQ(
    robot.actuator_moves.back(), std::make_pair(std::string("lift"), std::string("carry")));
  EXPECT_EQ(robot.sent.size(), visited) << "home only once the stack is lifted";
  for (const auto & move : robot.actuator_moves) {
    EXPECT_NE(move.second, "release") << "the stack is never let go off its wall";
  }
  robot.actuator_operations.at("lift")->state = MotionStatus::kSucceeded;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_EQ(robot.sent.size(), visited + 1);
  EXPECT_DOUBLE_EQ(robot.sent.back().x, 0.25);
}

TEST(Themes, WallsSetsTheGrailOnTheRoofWhenItComesHomeEmptyHanded)
{
  // Every step succeeds: the tour ends with the stack set down on the north
  // wall, and the robot comes home by the Graal (ADR-060).
  FakeRobot robot;
  robot.table = walls_points();
  robot.actuator_table = ActuatorTable{{
    {"lift", {"down", "carry"}}, {"vacuum_low", {"suction", "release"}},
    {"vacuum_middle", {"suction", "release"}}, {"vacuum_high", {"suction", "release"}},
    {"grail_lift", {"down", "up"}}}};
  const std::filesystem::path theme = std::filesystem::path(GALILEO_STRATEGY_THEMES) / "walls";
  std::vector<std::string> sequences;
  for (const auto & file : std::filesystem::directory_iterator(theme / "sequences")) {
    sequences.push_back(file.path().string());
  }
  Playbook playbook(&robot, (theme / "tree.xml").string(), sequences, robot.table);
  auto tree = playbook.match_tree();
  auto status = BT::NodeStatus::RUNNING;
  for (int ticks = 0; status == BT::NodeStatus::RUNNING; ++ticks) {
    ASSERT_LT(ticks, 400) << "the match tree never ends";
    status = tree.tickOnce();
    for (auto * operation : {robot.motion.get(), robot.stone_operation.get()}) {
      if (operation) {
        operation->state = MotionStatus::kSucceeded;
      }
    }
    for (auto & [actuator, operation] : robot.actuator_operations) {
      operation->state = MotionStatus::kSucceeded;
    }
    robot.clock += 0.1;
  }
  ASSERT_EQ(status, BT::NodeStatus::SUCCESS);
  // Backed onto the Graal into contact, lifted past the pawls, lowered,
  // then declared taken: the robot stays where it took it.
  EXPECT_EQ(robot.moves.back(), std::make_pair(std::string("contact"), -0.185));
  const auto & moves = robot.actuator_moves;
  ASSERT_GE(moves.size(), 2U);
  EXPECT_EQ(moves[moves.size() - 2], std::make_pair(std::string("grail_lift"), std::string("up")));
  EXPECT_EQ(moves.back(), std::make_pair(std::string("grail_lift"), std::string("down")));
  ASSERT_FALSE(robot.stone_moves.empty());
  EXPECT_EQ(
    robot.stone_moves.back(), std::make_tuple(StoneMove::kTake, std::string("yellow_grail"), 1));
  const auto grail = robot.table.find(Side::kYellow, "grail");
  ASSERT_TRUE(grail);
  EXPECT_DOUBLE_EQ(robot.sent.back().x, grail->x);
}

TEST(Themes, WallsNeverTakesAStackWhileItsPumpsStillHoldOne)
{
  // The lift stays down after the first take, the pumps running: the stack
  // is held all the same. The tour must set it down on a wall, never drive
  // into another quarry with it, retries and alternatives included.
  FakeRobot robot;
  robot.table = walls_points();
  robot.actuator_table = ActuatorTable{{
    {"lift", {"down", "carry"}}, {"vacuum_low", {"suction", "release"}},
    {"vacuum_middle", {"suction", "release"}}, {"vacuum_high", {"suction", "release"}},
    {"grail_lift", {"down", "up"}}}};
  const std::filesystem::path theme = std::filesystem::path(GALILEO_STRATEGY_THEMES) / "walls";
  std::vector<std::string> sequences;
  for (const auto & file : std::filesystem::directory_iterator(theme / "sequences")) {
    sequences.push_back(file.path().string());
  }
  Playbook playbook(&robot, (theme / "tree.xml").string(), sequences, robot.table);
  auto tree = playbook.match_tree();
  const auto pumps_on = [&robot]() {
      for (auto move = robot.actuator_moves.rbegin(); move != robot.actuator_moves.rend(); ++move) {
        if (move->first == "vacuum_low") {
          return move->second == "suction";
        }
      }
      return false;
    };
  const auto approaches = [&robot]() {
      return std::count_if(
        robot.moves.begin(), robot.moves.end(),
        [](const auto & move) {return move.first == "contact" && move.second > 0.0;});
    };
  bool stuck = false;
  auto status = BT::NodeStatus::RUNNING;
  for (int ticks = 0; status == BT::NodeStatus::RUNNING; ++ticks) {
    ASSERT_LT(ticks, 400) << "the match tree never ends";
    const bool holding = pumps_on();
    const auto before = approaches();
    status = tree.tickOnce();
    EXPECT_FALSE(holding && approaches() > before)
      << "a quarry approached with a stack still held, tick " << ticks;
    for (auto * operation : {robot.motion.get(), robot.stone_operation.get()}) {
      if (operation) {
        operation->state = MotionStatus::kSucceeded;
      }
    }
    for (auto & [actuator, operation] : robot.actuator_operations) {
      if (operation->state != MotionStatus::kRunning) {
        continue;
      }
      if (!stuck && actuator == "lift" && robot.actuator_moves.back().second == "carry") {
        stuck = true;
        operation->state = MotionStatus::kFailed;
        operation->reason = Failure::kBlocked;
      } else {
        operation->state = MotionStatus::kSucceeded;
      }
    }
    robot.clock += 0.1;
  }
  ASSERT_TRUE(stuck);
  EXPECT_NE(
    std::find(
      robot.actuator_moves.begin(), robot.actuator_moves.end(),
      std::make_pair(std::string("vacuum_low"), std::string("release"))),
    robot.actuator_moves.end()) << "the stack held is set down on a wall";
}

TEST(Playbook, RejectsConflictingParallelResourcesIncludingNestedBranches)
{
  Files files;
  FakeRobot robot;
  const auto build = [&](const std::string & body) {
      Playbook(&robot, files.write("tree.xml", main_tree(body)), {}, demo_points());
    };
  EXPECT_ANY_THROW(build(
      "<Parallel success_count=\"2\" failure_count=\"1\">"
      "<MoveActuator actuator=\"arm\" position=\"up\"/>"
      "<Sequence><Wait seconds=\"1\"/><MoveActuator actuator=\"arm\" position=\"down\"/>"
      "</Sequence></Parallel>"));
  EXPECT_ANY_THROW(build(
      "<Parallel success_count=\"2\" failure_count=\"1\">"
      "<NavigateTo target=\"tour_a\"/><Translate distance=\"0.1\"/></Parallel>"));
  EXPECT_NO_THROW(build(
      "<Parallel success_count=\"2\" failure_count=\"1\">"
      "<NavigateTo target=\"tour_a\"/><MoveActuator actuator=\"arm\" position=\"up\"/>"
      "</Parallel>"));
}

}  // namespace
}  // namespace galileo_strategy
