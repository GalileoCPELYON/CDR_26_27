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
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "galileo_interfaces/action/calibrate_start.hpp"
#include "galileo_interfaces/action/move_actuator.hpp"
#include "galileo_interfaces/action/navigate_rotate.hpp"
#include "galileo_interfaces/action/navigate_to.hpp"
#include "galileo_interfaces/action/navigate_translate.hpp"
#include "galileo_interfaces/action/recalibrate_at.hpp"
#include "galileo_interfaces/action/run_sequence.hpp"
#include "galileo_interfaces/msg/match_state.hpp"
#include "galileo_interfaces/msg/pose2_d.hpp"
#include "galileo_interfaces/msg/sequence_info.hpp"
#include "galileo_interfaces/msg/strategy_state.hpp"
#include "galileo_interfaces/srv/select_strategy.hpp"
#include "galileo_strategy/failures.hpp"
#include "galileo_strategy/playbook.hpp"
#include "galileo_strategy/robot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace galileo_strategy
{

using galileo_interfaces::action::CalibrateStart;
using galileo_interfaces::action::MoveActuator;
using NavigateAction = galileo_interfaces::action::NavigateTo;
using TranslateAction = galileo_interfaces::action::NavigateTranslate;
using RotateAction = galileo_interfaces::action::NavigateRotate;
using RecalibrateAction = galileo_interfaces::action::RecalibrateAt;
using galileo_interfaces::action::RunSequence;
using galileo_interfaces::msg::MatchState;
using galileo_interfaces::msg::StrategyState;
using galileo_interfaces::srv::SelectStrategy;
using SequenceGoal = rclcpp_action::ServerGoalHandle<RunSequence>;

namespace
{

PointTable load_points(rclcpp::Node & node, const std::string & root)
{
  const auto names = node.declare_parameter<std::vector<std::string>>(
    root + "names", std::vector<std::string>{});
  std::map<Side, std::vector<Pose>> poses;
  std::map<Side, std::vector<int>> walls;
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
    // A theme without any edge to recalibrate against may leave walls out.
    const auto edges = node.declare_parameter<std::vector<int64_t>>(
      prefix + "wall", std::vector<int64_t>(names.size(), kNoWall));
    walls[side].assign(edges.begin(), edges.end());
  }
  return PointTable(names, poses, walls);
}

// The actuators of robot.yaml, as galileo_config lists them; a robot without
// any leaves the names out.
ActuatorTable load_actuators(rclcpp::Node & node)
{
  std::map<std::string, std::vector<std::string>> positions;
  for (const auto & name : node.declare_parameter<std::vector<std::string>>(
      "actuators.names", std::vector<std::string>{}))
  {
    positions[name] = node.declare_parameter<std::vector<std::string>>(
      "actuators." + name + ".position_names", std::vector<std::string>{});
  }
  return ActuatorTable(positions);
}

// Every theme the bringup offers, each with its own places and sequences,
// all checked now: a malformed tree or a misspelt place stops the bringup,
// not the robot after the operator picked it (ADR-030, ADR-031).
std::map<std::string, std::unique_ptr<Playbook>> load_themes(rclcpp::Node & node, Robot * robot)
{
  std::map<std::string, std::unique_ptr<Playbook>> themes;
  for (const auto & name : node.declare_parameter<std::vector<std::string>>(
      "themes.names", std::vector<std::string>{}))
  {
    const auto root = "themes." + name + ".";
    themes.emplace(
      name, std::make_unique<Playbook>(
        robot, node.declare_parameter<std::string>(root + "tree_file", ""),
        node.declare_parameter<std::vector<std::string>>(
          root + "sequence_files", std::vector<std::string>{}),
        load_points(node, root + "points.")));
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
    // Before the themes: each one checks its actuator moves against them.
    actuators_(load_actuators(*this)),
    themes_(load_themes(*this, this)),
    theme_(declare_parameter<std::string>("theme", themes_.begin()->first))
  {
    if (themes_.count(theme_) == 0) {
      throw std::invalid_argument("theme " + theme_ + " is not offered");
    }
    const auto tick_period = declare_parameter<double>("tick_period", 0.1);
    if (!std::isfinite(tick_period) || tick_period <= 0.0) {
      throw std::invalid_argument("tick_period must be finite and positive");
    }
    state_pub_ = create_publisher<StrategyState>(
      "strategy/state", rclcpp::QoS(1).reliable().transient_local());
    select_srv_ = create_service<SelectStrategy>(
      "strategy/select",
      [this](
        const SelectStrategy::Request::SharedPtr request,
        SelectStrategy::Response::SharedPtr response) {select(*request, *response);});
    run_sequence_ = rclcpp_action::create_server<RunSequence>(
      this, "strategy/run_sequence",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const RunSequence::Goal>) {
        // Accepted to be answered: a refusal carries its reason in the result.
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<SequenceGoal>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<SequenceGoal> goal) {start_sequence(goal);});
    navigate_ = rclcpp_action::create_client<NavigateAction>(this, "navigation/navigate_to");
    translate_ = rclcpp_action::create_client<TranslateAction>(this, "navigation/translate");
    rotate_ = rclcpp_action::create_client<RotateAction>(this, "navigation/rotate");
    recalibrate_ = rclcpp_action::create_client<RecalibrateAction>(
      this, "localization/recalibrate");
    move_actuator_ = rclcpp_action::create_client<MoveActuator>(this, "actuators/move");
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
    // Before the start the whole match lies ahead: a sequence played while
    // preparing sees the time it would have at the start cord.
    if (match_->state == MatchState::PREPARING) {
      return match_->duration;
    }
    return std::max(0.0, match_->duration - (match_time() - seconds(match_->started_at)));
  }

  Side side() const override {return side_;}

  const PointTable & points() const override {return themes_.at(theme_)->points();}

  bool start_navigation(const Pose & target) override
  {
    NavigateAction::Goal goal;
    goal.target.x = target.x;
    goal.target.y = target.y;
    goal.target.theta = target.theta;
    return send<NavigateAction>(navigate_, goal, "navigation");
  }

  bool start_translation(double distance) override
  {
    TranslateAction::Goal goal;
    goal.distance = static_cast<float>(distance);
    return send<TranslateAction>(translate_, goal, "navigation translation");
  }

  bool start_rotation(double angle) override
  {
    RotateAction::Goal goal;
    goal.angle = static_cast<float>(angle);
    return send<RotateAction>(rotate_, goal, "navigation rotation");
  }

  bool start_recalibration(const Pose & approach, int wall) override
  {
    RecalibrateAction::Goal goal;
    goal.approach.x = approach.x;
    goal.approach.y = approach.y;
    goal.approach.theta = approach.theta;
    goal.wall = static_cast<std::uint8_t>(wall);
    return send<RecalibrateAction>(recalibrate_, goal, "recalibration");
  }

  MotionStatus motion_status() const override {return status_;}

  Failure motion_failure() const override {return failure_;}

  void cancel_motion() override
  {
    ++generation_;
    status_ = MotionStatus::kIdle;
    failure_ = Failure::kNone;
    if (cancel_) {
      cancel_();
      cancel_ = nullptr;
    }
  }

  const ActuatorTable & actuators() const override {return actuators_;}

  bool start_actuator(const std::string & actuator, const std::string & position) override
  {
    using GoalHandle = rclcpp_action::ClientGoalHandle<MoveActuator>;
    if (!move_actuator_->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "actuators are not available");
      return false;
    }
    auto & move = moves_[actuator];
    // The HAL preempts the previous move on this actuator: nothing to cancel.
    const auto generation = ++move.generation;
    move.status = MotionStatus::kRunning;
    move.failure = Failure::kNone;
    move.cancel = nullptr;
    MoveActuator::Goal goal;
    goal.actuator = actuator;
    goal.position = position;
    rclcpp_action::Client<MoveActuator>::SendGoalOptions options;
    options.goal_response_callback =
      [this, actuator, generation](const GoalHandle::SharedPtr & handle) {
        auto & move = moves_[actuator];
        if (generation != move.generation) {
          if (handle) {
            move_actuator_->async_cancel_goal(handle);
          }
          return;
        }
        if (!handle) {
          move.status = MotionStatus::kFailed;
          move.failure = Failure::kRefused;
          return;
        }
        move.cancel = [this, handle]() {move_actuator_->async_cancel_goal(handle);};
      };
    options.result_callback =
      [this, actuator, generation](const GoalHandle::WrappedResult & result) {
        auto & move = moves_[actuator];
        if (generation != move.generation) {
          return;
        }
        // Reached, or commanded in open loop, and both authorities agree (ADR-023).
        move.failure = result.result ?
          agreed(result.code, actuator_failure_of(result.result->code)) : Failure::kFault;
        if (move.failure != Failure::kNone) {
          RCLCPP_WARN(
            get_logger(), "%s failed (%s): %s", actuator.c_str(),
            failure_name(move.failure).c_str(),
            result.result ? result.result->detail.c_str() : "no result");
        }
        move.status = move.failure == Failure::kNone ?
          MotionStatus::kSucceeded : MotionStatus::kFailed;
        move.cancel = nullptr;
      };
    move_actuator_->async_send_goal(goal, options);
    return true;
  }

  MotionStatus actuator_status(const std::string & actuator) const override
  {
    const auto found = moves_.find(actuator);
    return found == moves_.end() ? MotionStatus::kIdle : found->second.status;
  }

  Failure actuator_failure(const std::string & actuator) const override
  {
    const auto found = moves_.find(actuator);
    return found == moves_.end() ? Failure::kNone : found->second.failure;
  }

  void cancel_actuator(const std::string & actuator) override
  {
    auto & move = moves_[actuator];
    ++move.generation;
    move.status = MotionStatus::kIdle;
    move.failure = Failure::kNone;
    if (move.cancel) {
      move.cancel();
      move.cancel = nullptr;
    }
  }

private:
  // One actuator's move, followed like a motion: a newer move or a cancel
  // makes every later reply about it stale.
  struct ActuatorMove
  {
    MotionStatus status = MotionStatus::kIdle;
    Failure failure = Failure::kNone;
    unsigned generation = 0;
    std::function<void()> cancel;
  };

  // A success the ROS status contradicts is no success (ADR-023).
  static Failure agreed(rclcpp_action::ResultCode status, Failure failure)
  {
    const bool succeeded = status == rclcpp_action::ResultCode::SUCCEEDED;
    return failure == Failure::kNone && !succeeded ? Failure::kFault : failure;
  }

  // Sends one motion and follows it; a newer motion or a cancel makes every
  // later reply about it stale.
  template<typename ActionT>
  bool send(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal, const char * what)
  {
    using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
    if (!client->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "%s is not available", what);
      return false;
    }
    const auto generation = ++generation_;
    status_ = MotionStatus::kRunning;
    failure_ = Failure::kNone;
    cancel_ = nullptr;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
    options.goal_response_callback =
      [this, generation, client](const typename GoalHandle::SharedPtr & handle) {
        if (generation != generation_) {
          // Halted before the server answered: stop what it just accepted.
          if (handle) {
            client->async_cancel_goal(handle);
          }
          return;
        }
        if (!handle) {
          status_ = MotionStatus::kFailed;
          failure_ = Failure::kRefused;
          return;
        }
        cancel_ = [client, handle]() {client->async_cancel_goal(handle);};
      };
    options.result_callback =
      [this, generation, what](const typename GoalHandle::WrappedResult & result) {
        if (generation != generation_) {
          return;
        }
        // Success only when both authorities agree (ADR-023).
        failure_ = result.result ?
          agreed(result.code, motion_failure_of(result.result->outcome.code)) : Failure::kFault;
        if (failure_ != Failure::kNone) {
          RCLCPP_WARN(
            get_logger(), "%s failed (%s): %s", what, failure_name(failure_).c_str(),
            result.result ? result.result->outcome.detail.c_str() : "no result");
        }
        status_ = failure_ == Failure::kNone ? MotionStatus::kSucceeded : MotionStatus::kFailed;
        cancel_ = nullptr;
      };
    client->async_send_goal(goal, options);
    return true;
  }

  void select(const SelectStrategy::Request & request, SelectStrategy::Response & response)
  {
    // Once armed the robot is not touched (rules H.1): neither is its plan.
    if (!match_ || match_->state != MatchState::PREPARING) {
      response.accepted = false;
      response.detail = "the strategy only changes while preparing the match";
    } else if (sequence_) {
      response.accepted = false;
      response.detail = "a sequence is playing";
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
    const auto & chosen = *themes_.at(theme_);
    message.route = chosen.route();
    for (const auto & sequence : chosen.sequences()) {
      galileo_interfaces::msg::SequenceInfo info;
      info.name = sequence.name;
      info.parameters = sequence.parameters;
      message.sequences.push_back(info);
    }
    for (const auto & place : chosen.points().names()) {
      message.place_names.push_back(place);
      for (const auto side : {Side::kYellow, Side::kBlue}) {
        const auto pose = chosen.points().find(side, place).value();
        galileo_interfaces::msg::Pose2D wire;
        wire.x = pose.x;
        wire.y = pose.y;
        wire.theta = pose.theta;
        (side == Side::kYellow ? message.yellow_places : message.blue_places).push_back(wire);
      }
    }
    state_pub_->publish(message);
  }

  void start_sequence(const std::shared_ptr<SequenceGoal> & goal)
  {
    const auto & request = *goal->get_goal();
    auto refuse = [&goal](const std::string & detail) {
        auto result = std::make_shared<RunSequence::Result>();
        result->code = RunSequence::Result::REFUSED;
        result->detail = detail;
        goal->abort(result);
      };
    // Only while preparing: once armed the robot is not touched (rules H.1),
    // and during the match the match tree alone drives it.
    if (!match_ || match_->state != MatchState::PREPARING) {
      refuse("sequences only play while preparing the match");
      return;
    }
    if (sequence_) {
      refuse("another sequence is playing");
      return;
    }
    if (request.parameters.size() != request.places.size()) {
      refuse("one place per parameter");
      return;
    }
    std::map<std::string, std::string> places;
    for (std::size_t index = 0; index < request.parameters.size(); ++index) {
      if (!places.emplace(request.parameters[index], request.places[index]).second) {
        refuse("parameter " + request.parameters[index] + " given twice");
        return;
      }
    }
    try {
      sequence_tree_ = std::make_unique<BT::Tree>(
        themes_.at(theme_)->sequence_tree(request.sequence, places));
    } catch (const std::invalid_argument & error) {
      refuse(error.what());
      return;
    }
    side_ = match_->side == CalibrateStart::Goal::SIDE_BLUE ? Side::kBlue : Side::kYellow;
    sequence_ = goal;
    RCLCPP_INFO(get_logger(), "Playing sequence %s", request.sequence.c_str());
  }

  void end_sequence(std::uint8_t code, const std::string & detail)
  {
    auto result = std::make_shared<RunSequence::Result>();
    result->code = code;
    result->detail = detail;
    if (code == RunSequence::Result::SUCCEEDED) {
      sequence_->succeed(result);
    } else if (code == RunSequence::Result::CANCELED) {
      sequence_->canceled(result);
    } else {
      sequence_->abort(result);
    }
    RCLCPP_INFO(get_logger(), "Sequence over: %s", detail.c_str());
    sequence_tree_.reset();
    sequence_.reset();
  }

  void tick_sequence()
  {
    if (!match_ || match_->state != MatchState::PREPARING) {
      sequence_tree_->haltTree();
      end_sequence(RunSequence::Result::INTERRUPTED, "the match left preparation");
      return;
    }
    if (sequence_->is_canceling()) {
      sequence_tree_->haltTree();
      end_sequence(RunSequence::Result::CANCELED, "canceled");
      return;
    }
    const auto status = sequence_tree_->tickOnce();
    if (status == BT::NodeStatus::SUCCESS) {
      end_sequence(RunSequence::Result::SUCCEEDED, "done");
    } else if (status != BT::NodeStatus::RUNNING) {
      end_sequence(RunSequence::Result::FAILED, "the sequence failed");
    }
  }

  void tick()
  {
    if (sequence_) {
      tick_sequence();
      return;
    }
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
      tree_ = std::make_unique<BT::Tree>(themes_.at(theme_)->match_tree());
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

  ActuatorTable actuators_;
  std::map<std::string, std::unique_ptr<Playbook>> themes_;
  std::string theme_;
  std::unique_ptr<BT::Tree> tree_;
  // The one sequence the operator plays while preparing, if any.
  std::shared_ptr<SequenceGoal> sequence_;
  std::unique_ptr<BT::Tree> sequence_tree_;
  bool finished_ = false;
  Side side_ = Side::kYellow;
  std::optional<MatchState> match_;
  rclcpp_action::Server<RunSequence>::SharedPtr run_sequence_;
  rclcpp_action::Client<NavigateAction>::SharedPtr navigate_;
  rclcpp_action::Client<TranslateAction>::SharedPtr translate_;
  rclcpp_action::Client<RotateAction>::SharedPtr rotate_;
  rclcpp_action::Client<RecalibrateAction>::SharedPtr recalibrate_;
  rclcpp_action::Client<MoveActuator>::SharedPtr move_actuator_;
  std::map<std::string, ActuatorMove> moves_;
  // Cancels the motion the server accepted, once it has.
  std::function<void()> cancel_;
  MotionStatus status_ = MotionStatus::kIdle;
  Failure failure_ = Failure::kNone;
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
