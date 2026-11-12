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
#include <iostream>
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
#include "galileo_interfaces/srv/move_stones.hpp"
#include "galileo_interfaces/srv/select_strategy.hpp"
#include "galileo_strategy/failures.hpp"
#include "galileo_strategy/operations.hpp"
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
using galileo_interfaces::srv::MoveStones;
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
  std::map<Side, std::vector<std::string>> elements;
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
    // The map element each place serves, on this colour's table (ADR-040).
    elements[side] = node.declare_parameter<std::vector<std::string>>(
      prefix + "at", std::vector<std::string>(names.size()));
  }
  return PointTable(
    names, poses, walls, elements,
    node.declare_parameter<std::vector<std::string>>(
      root + "at_role", std::vector<std::string>(names.size())));
}

// The actuators of robot.yaml, as galileo_config lists them, and the groups
// the HAL moves as one, such as a row of suction circuits (ADR-068); a robot
// without any leaves the names out.
ActuatorTable load_actuators(rclcpp::Node & node)
{
  std::map<std::string, std::vector<std::string>> positions;
  for (const auto & name : node.declare_parameter<std::vector<std::string>>(
      "actuators.names", std::vector<std::string>{}))
  {
    positions[name] = node.declare_parameter<std::vector<std::string>>(
      "actuators." + name + ".position_names", std::vector<std::string>{});
  }
  for (const auto & group : node.declare_parameter<std::vector<std::string>>(
      "actuator_groups.names", std::vector<std::string>{}))
  {
    positions[group] = node.declare_parameter<std::vector<std::string>>(
      "actuator_groups." + group + ".position_names", std::vector<std::string>{});
  }
  // The lift positions that take held stones past 350 mm (ADR-072).
  std::map<std::string, std::vector<std::string>> construction;
  const auto lift = node.declare_parameter<std::string>("gripper.lift", "");
  const auto lift_positions = node.declare_parameter<std::vector<std::string>>(
    "gripper.construction_lift", std::vector<std::string>{});
  if (!lift.empty() && !lift_positions.empty()) {
    construction[lift] = lift_positions;
  }
  return ActuatorTable(positions, construction);
}

// The paces of robot.yaml (ADR-062), as galileo_config lists them; a robot
// without any leaves the names out.
std::vector<std::string> load_paces(rclcpp::Node & node)
{
  return node.declare_parameter<std::vector<std::string>>(
    "paces.names", std::vector<std::string>{});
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
  explicit Strategy(bool validate_only = false)
  : rclcpp::Node(
      "strategy", rclcpp::NodeOptions().start_parameter_services(!validate_only)
      .start_parameter_event_publisher(!validate_only).enable_rosout(!validate_only)),
    // Before the themes: each one checks its actuator moves against them.
    actuators_(load_actuators(*this)),
    paces_(load_paces(*this)),
    themes_(load_themes(*this, this)),
    theme_(declare_parameter<std::string>("theme", themes_.begin()->first)),
    operations_(steady_seconds, {
      declare_parameter<double>("action.acceptance_timeout", 2.0),
      declare_parameter<double>("action.result_timeout", 95.0),
      declare_parameter<double>("action.cancel_timeout", 5.0)})
  {
    if (themes_.count(theme_) == 0) {
      throw std::invalid_argument("theme " + theme_ + " is not offered");
    }
    if (validate_only) {
      return;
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
    move_stones_ = create_client<MoveStones>("game/move_stones");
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

  OperationPtr start_navigation(const Pose & target, const std::string & pace) override
  {
    NavigateAction::Goal goal;
    goal.target.x = target.x;
    goal.target.y = target.y;
    goal.target.theta = target.theta;
    goal.pace = pace;
    return send_motion<NavigateAction>(navigate_, goal);
  }

  OperationPtr start_translation(double distance, bool contact, const std::string & pace) override
  {
    TranslateAction::Goal goal;
    goal.distance = static_cast<float>(distance);
    goal.contact = contact;
    goal.pace = pace;
    return send_motion<TranslateAction>(translate_, goal);
  }

  OperationPtr start_rotation(double angle, const std::string & pace) override
  {
    RotateAction::Goal goal;
    goal.angle = static_cast<float>(angle);
    goal.pace = pace;
    return send_motion<RotateAction>(rotate_, goal);
  }

  OperationPtr start_recalibration(const Pose & approach, int wall) override
  {
    RecalibrateAction::Goal goal;
    goal.approach.x = approach.x;
    goal.approach.y = approach.y;
    goal.approach.theta = approach.theta;
    goal.mode = RecalibrateAction::Goal::MODE_AT_PLACE;
    goal.wall = static_cast<std::uint8_t>(wall);
    return send_motion<RecalibrateAction>(recalibrate_, goal);
  }

  OperationPtr start_nearest_recalibration() override
  {
    RecalibrateAction::Goal goal;
    goal.mode = RecalibrateAction::Goal::MODE_NEAREST_WALL;
    return send_motion<RecalibrateAction>(recalibrate_, goal);
  }

  const ActuatorTable & actuators() const override {return actuators_;}

  const std::vector<std::string> & paces() const override {return paces_;}

  OperationPtr start_actuator(
    const std::string & actuator, const std::string & position) override
  {
    MoveActuator::Goal goal;
    goal.actuator = actuator;
    goal.position = position;
    return send<MoveActuator>(
      move_actuator_, goal, "actuator/" + actuator,
      [](const MoveActuator::Result & result) {return actuator_failure_of(result.code);},
      [](const MoveActuator::Result & result) {return result.detail;});
  }

  OperationPtr start_stone_move(
    StoneMove move, const std::string & element, int count) override
  {
    if (!move_stones_ || !move_stones_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "game/move_stones is not available");
      return nullptr;
    }
    auto request = std::make_shared<MoveStones::Request>();
    request->kind = move == StoneMove::kTake ? MoveStones::Request::TAKE : MoveStones::Request::PUT;
    request->element = element;
    request->count = static_cast<std::uint8_t>(std::clamp(count, 0, 255));
    const auto client = move_stones_;
    const auto logger = get_logger();
    // Its own resource: a record never waits for a motion, nor stops one.
    return operations_.start(
      "game", [client, request, logger](const auto & operation) {
        if (!client->service_is_ready()) {
          operation->complete(Failure::kRefused);
          return;
        }
        // A record cannot be withdrawn once sent: nothing to cancel.
        operation->accepted([]() {});
        client->async_send_request(
          request, [operation, logger](rclcpp::Client<MoveStones>::SharedFuture reply) {
            const auto response = reply.get();
            if (!response->accepted) {
              RCLCPP_WARN(logger, "Stones not recorded: %s", response->detail.c_str());
            }
            operation->complete(response->accepted ? Failure::kNone : Failure::kRefused);
          });
      });
  }

private:
  static double steady_seconds()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  template<typename ActionT>
  OperationPtr send_motion(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal)
  {
    return send<ActionT>(
      client, goal, "motion",
      [](const typename ActionT::Result & result) {
        return motion_failure_of(result.outcome.code);
      },
      [](const typename ActionT::Result & result) {return result.outcome.detail;});
  }

  // `detail` says why, in the server's words, when the verdict is a failure.
  template<typename ActionT, typename Verdict, typename Detail>
  OperationPtr send(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal, const std::string & resource, Verdict verdict,
    Detail detail)
  {
    using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
    if (!client->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "%s is not available", resource.c_str());
      return nullptr;
    }
    const auto logger = get_logger();
    return operations_.start(
      resource, [client, goal, verdict, detail, logger, resource](const auto & operation) {
        // A queued successor may start several ticks after its leaf did.
        if (!client->action_server_is_ready()) {
          operation->complete(Failure::kRefused);
          return;
        }
        typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
        options.goal_response_callback =
        [operation, client, logger, resource](const typename GoalHandle::SharedPtr & handle) {
          if (!handle) {
            RCLCPP_WARN(logger, "%s failed (refused): goal rejected", resource.c_str());
            operation->complete(Failure::kRefused);
            return;
          }
          // Also cancels an acceptance arriving after the local deadline.
          operation->accepted([client, handle]() {client->async_cancel_goal(handle);});
        };
        options.result_callback =
        [operation, verdict, detail, logger,
        resource](const typename GoalHandle::WrappedResult & result) {
          auto failure = result.result ? verdict(*result.result) : Failure::kFault;
          if (failure == Failure::kNone && result.code != rclcpp_action::ResultCode::SUCCEEDED) {
            failure = Failure::kFault;
          }
          if (failure != Failure::kNone) {
            const std::string why = result.result ? detail(*result.result) : "no result";
            RCLCPP_WARN(
              logger, "%s failed (%s): %s", resource.c_str(), failure_name(failure).c_str(),
              why.c_str());
          }
          operation->complete(failure);
        };
        client->async_send_goal(goal, options);
      });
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
    if (sequence_ || !operations_.settled()) {
      refuse("another operation is playing or its stop is unconfirmed");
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
    sequence_ending_.reset();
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

  void stop_sequence(std::uint8_t code, const std::string & detail)
  {
    sequence_tree_->haltTree();
    operations_.cancel_all();
    sequence_ending_ = std::make_pair(code, detail);
  }

  void tick_sequence()
  {
    if (sequence_ending_) {
      if (operations_.finished()) {
        const auto [code, detail] = *sequence_ending_;
        sequence_ending_.reset();
        if (operations_.settled()) {
          end_sequence(code, detail);
        } else {
          end_sequence(RunSequence::Result::FAILED, detail + "; delegated stop unconfirmed");
        }
      }
      return;
    }
    if (!match_ || match_->state != MatchState::PREPARING) {
      stop_sequence(RunSequence::Result::INTERRUPTED, "the match left preparation");
      return;
    }
    if (sequence_->is_canceling()) {
      stop_sequence(RunSequence::Result::CANCELED, "canceled");
      return;
    }
    const auto status = sequence_tree_->tickOnce();
    if (status == BT::NodeStatus::SUCCESS) {
      stop_sequence(RunSequence::Result::SUCCEEDED, "done");
    } else if (status != BT::NodeStatus::RUNNING) {
      stop_sequence(RunSequence::Result::FAILED, "the sequence failed");
    }
  }

  void tick()
  {
    for (const auto & resource : operations_.poll()) {
      RCLCPP_ERROR(
        get_logger(), "%s: stop unconfirmed within its budget; held until its result arrives",
        resource.c_str());
    }
    if (sequence_) {
      tick_sequence();
      return;
    }
    const bool running = match_ && match_->state == MatchState::RUNNING;
    if (!running) {
      if (tree_) {
        // The match froze the robot already; stop asking it to move.
        tree_->haltTree();
        operations_.cancel_all();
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
  std::vector<std::string> paces_;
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
  rclcpp::Client<MoveStones>::SharedPtr move_stones_;
  Operations operations_;
  std::optional<std::pair<std::uint8_t, std::string>> sequence_ending_;
  rclcpp::Subscription<MatchState>::SharedPtr match_sub_;
  rclcpp::Publisher<StrategyState>::SharedPtr state_pub_;
  rclcpp::Service<SelectStrategy>::SharedPtr select_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace galileo_strategy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const bool validate_only = std::any_of(argv + 1, argv + argc, [](const char * argument) {
          return std::string(argument) == "--validate-only";
      });
    auto node = std::make_shared<galileo_strategy::Strategy>(validate_only);
    if (!validate_only) {
      rclcpp::spin(node);
    }
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
