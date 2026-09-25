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

// Strategy engine: ticks a theme's behavior tree while the match runs.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "galileo_interfaces/action/calibrate_start.hpp"
#include "galileo_interfaces/action/navigate_to.hpp"
#include "galileo_interfaces/msg/match_state.hpp"
#include "galileo_interfaces/msg/motion_outcome.hpp"
#include "galileo_strategy/leaves.hpp"
#include "galileo_strategy/robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace galileo_strategy
{

using galileo_interfaces::action::CalibrateStart;
using NavigateAction = galileo_interfaces::action::NavigateTo;
using galileo_interfaces::msg::MatchState;
using galileo_interfaces::msg::MotionOutcome;
using NavigateGoal = rclcpp_action::ClientGoalHandle<NavigateAction>;

namespace
{

PointTable load_points(rclcpp::Node & node)
{
  const auto names = node.declare_parameter<std::vector<std::string>>(
    "points.names", std::vector<std::string>{});
  std::map<Side, std::vector<Pose>> poses;
  for (const auto & [side, key] : {std::pair{Side::kYellow, "yellow"},
      std::pair{Side::kBlue, "blue"}})
  {
    const auto prefix = std::string("points.") + key + ".";
    const auto x = node.declare_parameter<std::vector<double>>(
      prefix + "x", std::vector<double>{});
    const auto y = node.declare_parameter<std::vector<double>>(
      prefix + "y", std::vector<double>{});
    const auto theta = node.declare_parameter<std::vector<double>>(
      prefix + "theta", std::vector<double>{});
    if (x.size() != names.size() || y.size() != names.size() ||
      theta.size() != names.size())
    {
      throw std::invalid_argument(prefix + "* must list one value per point name");
    }
    for (std::size_t index = 0; index < names.size(); ++index) {
      poses[side].push_back({x[index], y[index], theta[index]});
    }
  }
  return PointTable(names, poses);
}

double seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

}  // namespace

class Strategy : public rclcpp::Node, public Robot
{
public:
  Strategy()
  : rclcpp::Node("strategy"),
    points_(load_points(*this)),
    tree_file_(declare_parameter<std::string>("tree_file", ""))
  {
    const auto tick_period = declare_parameter<double>("tick_period", 0.1);
    if (!std::isfinite(tick_period) || tick_period <= 0.0) {
      throw std::invalid_argument("tick_period must be finite and positive");
    }
    register_leaves(factory_, this);
    // Built once now so that a malformed tree or a misspelt place stops the
    // bringup, not the robot in the middle of a match.
    auto tree = factory_.createTreeFromFile(tree_file_);
    const auto unknown = unknown_targets(tree, points_);
    if (!unknown.empty()) {
      std::string names;
      for (const auto & name : unknown) {
        names += (names.empty() ? "" : ", ") + name;
      }
      throw std::invalid_argument(tree_file_ + " names unknown places: " + names);
    }
    navigate_ = rclcpp_action::create_client<NavigateAction>(this, "navigation/navigate_to");
    match_sub_ = create_subscription<MatchState>(
      "match/state", rclcpp::QoS(1).reliable().transient_local(),
      [this](MatchState::ConstSharedPtr message) {match_ = *message;});
    // Ticking on the node's single thread: action replies are applied
    // between ticks, never during one.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(tick_period), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "Strategy ready with %s", tree_file_.c_str());
  }

  double match_time() const override {return get_clock()->now().seconds();}

  double remaining() const override
  {
    if (!match_) {
      return 0.0;
    }
    return std::max(0.0, match_->duration - (match_time() - seconds(match_->started_at)));
  }

  Side side() const override {return side_;}

  const PointTable & points() const override {return points_;}

  bool start_navigation(const Pose & target) override
  {
    if (!navigate_->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "navigation is not available");
      return false;
    }
    NavigateAction::Goal goal;
    goal.target.x = target.x;
    goal.target.y = target.y;
    goal.target.theta = target.theta;
    const auto generation = ++generation_;
    status_ = NavigationStatus::kRunning;
    rclcpp_action::Client<NavigateAction>::SendGoalOptions options;
    options.goal_response_callback =
      [this, generation](const NavigateGoal::SharedPtr & handle) {
        if (generation != generation_) {
          return;
        }
        if (!handle) {
          status_ = NavigationStatus::kFailed;
          return;
        }
        handle_ = handle;
      };
    options.result_callback =
      [this, generation](const NavigateGoal::WrappedResult & result) {
        if (generation != generation_) {
          return;
        }
        // Success only when both authorities agree (ADR-023).
        const bool arrived = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
          result.result && result.result->outcome.code == MotionOutcome::SUCCEEDED;
        status_ = arrived ? NavigationStatus::kSucceeded : NavigationStatus::kFailed;
        handle_.reset();
      };
    navigate_->async_send_goal(goal, options);
    return true;
  }

  NavigationStatus navigation_status() const override {return status_;}

  void cancel_navigation() override
  {
    ++generation_;
    status_ = NavigationStatus::kIdle;
    if (handle_) {
      navigate_->async_cancel_goal(handle_);
      handle_.reset();
    }
  }

private:
  void tick()
  {
    const bool running = match_ && match_->state == MatchState::RUNNING;
    if (!running) {
      if (tree_) {
        // The match froze the robot already; stop asking it to move.
        tree_->haltTree();
        tree_.reset();
        RCLCPP_INFO(get_logger(), "Match over: tree halted");
      }
      finished_ = false;
      return;
    }
    if (finished_) {
      return;
    }
    if (!tree_) {
      side_ = match_->side == CalibrateStart::Goal::SIDE_BLUE ? Side::kBlue : Side::kYellow;
      tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromFile(tree_file_));
      RCLCPP_INFO(get_logger(), "Match started: ticking %s", tree_file_.c_str());
    }
    const auto status = tree_->tickOnce();
    if (status != BT::NodeStatus::RUNNING) {
      finished_ = true;
      RCLCPP_INFO(
        get_logger(), "Tree finished with %s; waiting for the end of the match",
        BT::toStr(status).c_str());
    }
  }

  PointTable points_;
  std::string tree_file_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  bool finished_ = false;
  Side side_ = Side::kYellow;
  std::optional<MatchState> match_;
  rclcpp_action::Client<NavigateAction>::SharedPtr navigate_;
  NavigateGoal::SharedPtr handle_;
  NavigationStatus status_ = NavigationStatus::kIdle;
  unsigned generation_ = 0;
  rclcpp::Subscription<MatchState>::SharedPtr match_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace galileo_strategy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<galileo_strategy::Strategy>());
  rclcpp::shutdown();
  return 0;
}
