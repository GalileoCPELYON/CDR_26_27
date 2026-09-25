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

// Strategy engine: ticks the chosen theme's behavior tree while the match runs.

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
#include "galileo_interfaces/msg/pose2_d.hpp"
#include "galileo_interfaces/msg/strategy_state.hpp"
#include "galileo_interfaces/srv/select_strategy.hpp"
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
using galileo_interfaces::msg::StrategyState;
using galileo_interfaces::srv::SelectStrategy;
using NavigateGoal = rclcpp_action::ClientGoalHandle<NavigateAction>;

namespace
{

struct Theme
{
  std::string tree_file;
  PointTable points;
  // Places the tree visits, in order: shown on the operator screen.
  std::vector<std::string> route;
};

PointTable load_points(rclcpp::Node & node, const std::string & root)
{
  const auto names = node.declare_parameter<std::vector<std::string>>(
    root + "names", std::vector<std::string>{});
  std::map<Side, std::vector<Pose>> poses;
  for (const auto & [side, key] : {std::pair{Side::kYellow, "yellow"},
      std::pair{Side::kBlue, "blue"}})
  {
    const auto prefix = root + key + ".";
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

// Every theme the bringup offers, each with its own places (ADR-030).
std::map<std::string, Theme> load_themes(rclcpp::Node & node)
{
  std::map<std::string, Theme> themes;
  for (const auto & name : node.declare_parameter<std::vector<std::string>>(
      "themes.names", std::vector<std::string>{}))
  {
    const auto root = "themes." + name + ".";
    themes.emplace(
      name, Theme{
          node.declare_parameter<std::string>(root + "tree_file", ""),
          load_points(node, root + "points."), {}});
  }
  if (themes.empty()) {
    throw std::invalid_argument("themes.names must list at least one theme");
  }
  return themes;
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
    themes_(load_themes(*this)),
    theme_(declare_parameter<std::string>("theme", themes_.begin()->first))
  {
    if (themes_.count(theme_) == 0) {
      throw std::invalid_argument("theme " + theme_ + " is not offered");
    }
    const auto tick_period = declare_parameter<double>("tick_period", 0.1);
    if (!std::isfinite(tick_period) || tick_period <= 0.0) {
      throw std::invalid_argument("tick_period must be finite and positive");
    }
    register_leaves(factory_, this);
    // Every theme is built once now, so that a malformed tree or a misspelt
    // place stops the bringup, not the robot after the operator picked it.
    for (auto & [name, theme] : themes_) {
      auto tree = factory_.createTreeFromFile(theme.tree_file);
      theme.route = navigation_targets(tree);
      const auto unknown = unknown_targets(tree, theme.points);
      if (!unknown.empty()) {
        std::string names;
        for (const auto & place : unknown) {
          names += (names.empty() ? "" : ", ") + place;
        }
        throw std::invalid_argument(theme.tree_file + " names unknown places: " + names);
      }
    }
    state_pub_ = create_publisher<StrategyState>(
      "strategy/state", rclcpp::QoS(1).reliable().transient_local());
    select_srv_ = create_service<SelectStrategy>(
      "strategy/select",
      [this](
        const SelectStrategy::Request::SharedPtr request,
        SelectStrategy::Response::SharedPtr response) {select(*request, *response);});
    navigate_ = rclcpp_action::create_client<NavigateAction>(this, "navigation/navigate_to");
    match_sub_ = create_subscription<MatchState>(
      "match/state", rclcpp::QoS(1).reliable().transient_local(),
      [this](MatchState::ConstSharedPtr message) {match_ = *message;});
    // Ticking on the node's single thread: action replies are applied
    // between ticks, never during one.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(tick_period), [this]() {tick();});
    publish_state();
    RCLCPP_INFO(
      get_logger(), "Strategy ready: %zu themes, playing %s", themes_.size(), theme_.c_str());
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

  const PointTable & points() const override {return themes_.at(theme_).points;}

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
  void select(const SelectStrategy::Request & request, SelectStrategy::Response & response)
  {
    // Once armed the robot is not touched (rules H.1): neither is its plan.
    if (!match_ || match_->state != MatchState::PREPARING) {
      response.accepted = false;
      response.detail = "the strategy only changes while preparing the match";
    } else if (themes_.count(request.theme) == 0) {
      response.accepted = false;
      response.detail = "unknown theme " + request.theme;
    } else {
      theme_ = request.theme;
      response.accepted = true;
      response.detail = "playing " + theme_;
      publish_state();
      RCLCPP_INFO(get_logger(), "Strategy set to %s", theme_.c_str());
    }
  }

  void publish_state()
  {
    StrategyState message;
    for (const auto & [name, theme] : themes_) {
      message.themes.push_back(name);
    }
    message.theme = theme_;
    const auto & chosen = themes_.at(theme_);
    message.route = chosen.route;
    for (const auto & place : chosen.points.names()) {
      message.place_names.push_back(place);
      for (const auto side : {Side::kYellow, Side::kBlue}) {
        const auto pose = chosen.points.find(side, place).value();
        galileo_interfaces::msg::Pose2D wire;
        wire.x = pose.x;
        wire.y = pose.y;
        wire.theta = pose.theta;
        (side == Side::kYellow ? message.yellow_places : message.blue_places).push_back(wire);
      }
    }
    state_pub_->publish(message);
  }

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
      tree_ = std::make_unique<BT::Tree>(
        factory_.createTreeFromFile(themes_.at(theme_).tree_file));
      RCLCPP_INFO(get_logger(), "Match started: playing %s", theme_.c_str());
    }
    const auto status = tree_->tickOnce();
    if (status != BT::NodeStatus::RUNNING) {
      finished_ = true;
      RCLCPP_INFO(
        get_logger(), "Tree finished with %s; waiting for the end of the match",
        BT::toStr(status).c_str());
    }
  }

  std::map<std::string, Theme> themes_;
  std::string theme_;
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
  rclcpp::Publisher<StrategyState>::SharedPtr state_pub_;
  rclcpp::Service<SelectStrategy>::SharedPtr select_srv_;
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
