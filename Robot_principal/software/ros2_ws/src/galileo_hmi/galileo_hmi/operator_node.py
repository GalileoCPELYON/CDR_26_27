# Copyright 2026 Équipe Galileo
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS side of the operator screen: public interfaces only, no display logic."""

from __future__ import annotations

from dataclasses import replace
import threading
import time
from typing import Any, Dict, Optional, Tuple

from action_msgs.msg import GoalStatus
from galileo_config import installed_config_paths, load_project_config, ProjectConfig
from galileo_hmi.screen_model import (
    ActuatorReading,
    MatchAction,
    MatchInfo,
    MatchPhase,
    MOVE_COMMANDED,
    MOVE_REACHED,
    OUTCOME_SUCCEEDED,
    Phase,
    Place,
    Placement,
    RobotState,
    RUN_SUCCEEDED,
    ScanSnapshot,
    SequenceState,
    Side,
    SIDE_NAMES,
    ToolState,
)
from galileo_interfaces.action import CalibrateStart, MoveActuator, RunSequence
from galileo_interfaces.msg import (
    ActuatorStates,
    HalStatus,
    LoadState,
    LocalizationState,
    MatchState,
    StrategyState,
)
from galileo_interfaces.srv import (
    EmergencyStop,
    SelectStrategy,
    SetMatchSide,
    SimPlaceRobot,
    SimSetStartCord,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


# How long a reset waits for the canceled sequence to report its end: the
# sequence itself bounds each delegated step, then settles within a few
# seconds.
RESET_TIMEOUT = 10.0
# One answer of the match, or one actuator's whole travel, while preparing
# the table again.
CALL_TIMEOUT = 5.0
MOVE_TIMEOUT = 15.0
# A scan older than a few revolutions no longer shows what is around.
SCAN_MAX_AGE = 0.5
# The HAL publishes its actuators at 10 Hz: older, the board or HAL is gone.
ACTUATORS_MAX_AGE = 0.5


class OperatorNode(Node):
    """Keep the latest public state and forward the operator's requests."""

    def __init__(self) -> None:
        super().__init__('operator_screen')
        self.declare_parameter('fullscreen', False)
        self.declare_parameter('side', 'yellow')
        # Empty paths mean the installed authoritative configuration.
        self.declare_parameter('field_config', '')
        self.declare_parameter('robot_config', '')
        # Optional picture of the table surface; without it the view draws the
        # table from field.yaml alone. Only a bringup that owns one passes it.
        self.declare_parameter('table_image', '')
        self._lock = threading.Lock()
        self._robot = RobotState()
        self._sequence = SequenceState()
        self._goal: Any = None
        # A cancel asked before the goal is accepted, applied on acceptance.
        self._cancel_pending = False
        # One reset at a time: repeated presses join the one under way.
        self._resetting = False
        # The robot's load as the HAL last said it: the hands lift an empty robot only.
        self._load_state: int = LoadState.UNKNOWN
        self._scan: Optional[ScanSnapshot] = None
        self._match: Optional[MatchState] = None
        self._strategy: Optional[StrategyState] = None
        self._scan_received = 0.0
        self._actuators: Tuple[ActuatorReading, ...] = ()
        self._actuators_received = 0.0
        self._tools = ToolState()
        self._run: Any = None
        # Only the latest move speaks: jogging preempts the ones before.
        self._move_serial = 0
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(HalStatus, 'hal/status', self._on_status, state_qos)
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, state_qos,
        )
        self.create_subscription(Bool, 'emergency_stop/active', self._on_estop, state_qos)
        self.create_subscription(LoadState, 'robot/load', self._on_load, state_qos)
        # Display only: nothing here perceives, avoids or decides (ADR-026).
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        # galileo_match holds the side and the cycle; the screen only asks.
        self.create_subscription(MatchState, 'match/state', self._on_match, state_qos)
        self._set_side = self.create_client(SetMatchSide, 'match/set_side')
        # galileo_strategy holds the theme the same way.
        self.create_subscription(StrategyState, 'strategy/state', self._on_strategy, state_qos)
        self._select_strategy = self.create_client(SelectStrategy, 'strategy/select')
        # Tools: a sequence of the theme played alone, an actuator moved.
        self._run_sequence = ActionClient(self, RunSequence, 'strategy/run_sequence')
        self._move = ActionClient(self, MoveActuator, 'actuators/move')
        self.create_subscription(
            ActuatorStates, 'actuators/state', self._on_actuators,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._arm = self.create_client(Trigger, 'match/arm')
        self._new_match = self.create_client(Trigger, 'match/reset')
        self._disarm = self.create_client(Trigger, 'match/disarm')
        # Simulation only, like sim/place_robot: the hand on the start cord.
        self._start_cord = self.create_client(SimSetStartCord, 'sim/start_cord')
        self._calibrate = ActionClient(self, CalibrateStart, 'localization/calibrate_start')
        self._estop = self.create_client(EmergencyStop, 'emergency_stop')
        # After a dialogue with the HAL it could not reconcile, navigation
        # refuses every route until asked to check the HAL is idle again.
        self._recover = self.create_client(Trigger, 'navigation/recover')
        # Served only by the simulation (the operator's hands in Gazebo). On
        # the real robot it never answers, and the operator moves the robot.
        self._place = self.create_client(SimPlaceRobot, 'sim/place_robot')

    @property
    def fullscreen(self) -> bool:
        """Return whether the window must cover the whole screen."""
        return bool(self.get_parameter('fullscreen').value)

    @property
    def initial_side(self) -> Side:
        """Return the colour the screen starts on."""
        return Side.BLUE if str(self.get_parameter('side').value) == 'blue' else Side.YELLOW

    @property
    def table_image(self) -> str:
        """Return the picture drawn under the robot, or an empty path."""
        return str(self.get_parameter('table_image').value)

    def project_config(self) -> ProjectConfig:
        """Load the field and robot geometry the table view draws."""
        field, robot = installed_config_paths()
        return load_project_config(
            str(self.get_parameter('field_config').value) or field,
            str(self.get_parameter('robot_config').value) or robot,
        )

    def robot_state(self) -> RobotState:
        """Return a coherent snapshot of the robot as last reported."""
        with self._lock:
            robot = self._robot
            fresh = time.monotonic() - self._scan_received <= SCAN_MAX_AGE
            scan = self._scan if fresh else None
            match = self._match
            strategy = self._strategy
            live = time.monotonic() - self._actuators_received <= ACTUATORS_MAX_AGE
            actuators = self._actuators if live else ()
        return replace(
            robot, calibration_available=self._calibrate.server_is_ready(), scan=scan,
            actuators=actuators,
            match=self._match_info(match),
            sim_start_cord=self._start_cord.service_is_ready(),
            **self._strategy_fields(strategy),
        )

    @staticmethod
    def _strategy_fields(message: Optional[StrategyState]) -> Dict[str, Any]:
        if message is None:
            return {}

        def places(poses: Any) -> Tuple[Place, ...]:
            return tuple(
                (str(name), (pose.x, pose.y, pose.theta))
                for name, pose in zip(message.place_names, poses)
            )

        return {
            'strategies': tuple(message.themes),
            'strategy': str(message.theme),
            'yellow_places': places(message.yellow_places),
            'blue_places': places(message.blue_places),
            'route': tuple(message.route),
            'sequences': tuple(
                (str(info.name), tuple(info.parameters)) for info in message.sequences
            ),
        }

    def _match_info(self, message: Optional[MatchState]) -> Optional[MatchInfo]:
        if message is None:
            return None
        try:
            phase = MatchPhase(int(message.state))
            side = Side(int(message.side))
        except ValueError:
            return None
        remaining = float(message.duration)
        if phase is MatchPhase.RUNNING:
            # Same ROS clock as the match: simulated time in simulation.
            started = message.started_at.sec + message.started_at.nanosec * 1e-9
            elapsed = self.get_clock().now().nanoseconds * 1e-9 - started
            remaining = max(0.0, remaining - elapsed)
        elif phase is MatchPhase.FINISHED:
            remaining = 0.0
        return MatchInfo(
            phase=phase, side=side, remaining=remaining,
            end_reason=int(message.end_reason), blockers=tuple(message.arm_blockers),
        )

    def _on_strategy(self, message: StrategyState) -> None:
        with self._lock:
            self._strategy = message

    def select_strategy(self, theme: str) -> None:
        """Ask galileo_strategy to play another theme; it decides."""
        if not self._select_strategy.service_is_ready():
            return
        request = SelectStrategy.Request()
        request.theme = theme
        self._select_strategy.call_async(request).add_done_callback(
            lambda future: self._report(future, 'Stratégie refusée'),
        )

    def _on_match(self, message: MatchState) -> None:
        with self._lock:
            self._match = message

    def sequence_state(self) -> SequenceState:
        """Return a snapshot of the last sequence launched from this screen."""
        with self._lock:
            return self._sequence

    def _on_status(self, message: HalStatus) -> None:
        with self._lock:
            self._robot = replace(
                self._robot,
                hal_state=int(message.state),
                hal_detail=str(message.detail),
                inhibit_causes=tuple(message.inhibit_causes),
                session_id=str(message.session_id),
            )

    def _on_localization(self, message: LocalizationState) -> None:
        with self._lock:
            self._robot = replace(
                self._robot,
                pose=(message.pose.x, message.pose.y, message.pose.theta),
                bounds=(message.error_bound_x, message.error_bound_y,
                        message.error_bound_theta),
                pose_valid=bool(message.valid),
            )

    def _on_load(self, message: LoadState) -> None:
        self._load_state = int(message.state)
        if message.state not in (LoadState.EMPTY, LoadState.CARRYING):
            return
        footprint = tuple((float(point.x), float(point.y)) for point in message.footprint.points)
        with self._lock:
            self._robot = replace(self._robot, footprint=footprint or None)

    def _on_scan(self, message: LaserScan) -> None:
        scan = ScanSnapshot(
            angle_min=float(message.angle_min),
            angle_increment=float(message.angle_increment),
            range_min=float(message.range_min),
            range_max=float(message.range_max),
            ranges=tuple(message.ranges),
        )
        with self._lock:
            self._scan = scan
            self._scan_received = time.monotonic()

    def _on_estop(self, message: Bool) -> None:
        with self._lock:
            self._robot = replace(self._robot, estop_active=bool(message.data))

    def start_sequence(self, side: Side, placement: Placement) -> None:
        """Send one start sequence; progress arrives through the callbacks."""
        goal = CalibrateStart.Goal()
        goal.side = int(side)
        goal.placement = int(placement)
        with self._lock:
            if self._sequence.phase in (Phase.SENDING, Phase.RUNNING):
                return
            session = self._robot.session_id
            self._sequence = SequenceState(phase=Phase.SENDING, session_id=session)
            self._cancel_pending = False
        future = self._calibrate.send_goal_async(goal, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def select_side(self, side: Side) -> None:
        """Change team: the whole table is prepared again for that colour."""
        self.reset(side)

    def match_action(self, action: MatchAction) -> None:
        """Forward the contextual match button; the match decides."""
        if action is MatchAction.ARM and self._arm.service_is_ready():
            self._arm.call_async(Trigger.Request()).add_done_callback(
                lambda future: self._report(future, 'Armement refusé'),
            )
        elif action is MatchAction.PULL_CORD:
            self._set_cord(inserted=False)
        elif action is MatchAction.NEW_MATCH and self._new_match.service_is_ready():
            self._new_match.call_async(Trigger.Request()).add_done_callback(
                self._on_new_match,
            )

    def recover_navigation(self) -> None:
        """Ask navigation to rearm; it does so only once the HAL is idle."""
        if not self._recover.service_is_ready():
            self._notify('Réarmement de la navigation : service indisponible')
            return
        self._recover.call_async(Trigger.Request()).add_done_callback(self._on_recovered)

    def _on_recovered(self, future: Any) -> None:
        if self._on_match_reply(future, 'Réarmement de la navigation refusé'):
            self._notify('Navigation réarmée.')

    def _set_cord(self, inserted: bool) -> None:
        if not self._start_cord.service_is_ready():
            # Real robot: a real cord is pulled, never from the screen.
            return
        request = SimSetStartCord.Request()
        request.inserted = inserted
        self._start_cord.call_async(request)

    def _on_new_match(self, future: Any) -> None:
        if self._on_match_reply(future, 'Nouveau match refusé'):
            # The robot drove a whole match since its last start sequence:
            # that sequence no longer vouches for the pose.
            with self._lock:
                self._sequence = SequenceState()
            # The team puts the cord back while preparing the next match.
            self._set_cord(inserted=True)

    def _report(self, future: Any, refusal: str) -> None:
        """Say a refusal on the screen; a done callback returns nothing."""
        self._on_match_reply(future, refusal)

    def _on_match_reply(self, future: Any, refusal: str) -> bool:
        response = future.result()
        accepted = response is not None and bool(
            getattr(response, 'success', getattr(response, 'accepted', False)),
        )
        if not accepted:
            detail = 'pas de réponse' if response is None else str(
                getattr(response, 'message', getattr(response, 'detail', '')),
            )
            self._notify(f'{refusal} : {detail}')
        return accepted

    def reset(self, side: Side) -> None:
        """Stop the sequence, put the robot back near its corner, clear the screen."""
        with self._lock:
            if self._resetting:
                return
            self._resetting = True
        self.cancel_sequence()
        threading.Thread(target=self._finish_reset, args=(side,), daemon=True).start()

    def _finish_reset(self, side: Side) -> None:
        try:
            deadline = time.monotonic() + RESET_TIMEOUT
            while time.monotonic() < deadline:
                with self._lock:
                    busy = self._sequence.phase in (Phase.SENDING, Phase.RUNNING)
                if not busy:
                    break
                time.sleep(0.1)
            else:
                self._notify('Réinitialisation : la séquence ne s’est pas arrêtée à temps.')
                return
            with self._lock:
                self._sequence = SequenceState()
            self._prepare_table(side)
        finally:
            with self._lock:
                self._resetting = False

    def _prepare_table(self, side: Side) -> None:
        """
        Prepare the table for a match of ``side``, as the team does by hand.

        A finished match gives way to a new one, an armed one is disarmed;
        the colour is set; every actuator goes back to its initial position,
        the pumps first; in simulation, the operator's hands then put the
        robot near its corner, the stones and the Graal back for that colour.
        """
        state = self._match.state if self._match is not None else MatchState.UNKNOWN
        if state == MatchState.FINISHED:
            if not self._call(self._new_match, Trigger.Request(), 'Nouveau match refusé'):
                return
            self._set_cord(inserted=True)
        elif state == MatchState.ARMED:
            if not self._call(self._disarm, Trigger.Request(), 'Désarmement refusé'):
                return
        request = SetMatchSide.Request()
        request.side = int(side)
        if not self._call(self._set_side, request, 'Couleur refusée'):
            return
        if not self._actuators_home():
            return
        # A pump just released still counts as holding: the hands wait for it.
        deadline = time.monotonic() + CALL_TIMEOUT
        while self._load_state != LoadState.EMPTY and time.monotonic() < deadline:
            time.sleep(0.1)
        self._place_robot(side)

    def _call(self, client: Any, request: Any, refusal: str) -> bool:
        """Call a service and wait for it; say on the screen why it refused."""
        if not client.service_is_ready():
            self._notify(f'{refusal} : service {client.srv_name} indisponible')
            return False
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(CALL_TIMEOUT):
            self._notify(f'{refusal} : pas de réponse')
            return False
        return self._on_match_reply(future, refusal)

    def _actuators_home(self) -> bool:
        """Put every actuator back at its initial position of robot.yaml, the pumps first."""
        robot = self.project_config().robot
        pumps = robot.gripper.vacuums if robot.gripper is not None else ()
        if robot.actuators and not self._move.wait_for_server(timeout_sec=CALL_TIMEOUT):
            self._notify('Actionneurs : le HAL ne les sert pas')
            return False
        for name in sorted(robot.actuators, key=lambda name: name not in pumps):
            goal = MoveActuator.Goal()
            goal.actuator, goal.position = name, robot.actuators[name].initial
            result = self._move_and_wait(goal)
            if result is None or result.code not in (
                    MoveActuator.Result.REACHED, MoveActuator.Result.COMMANDED):
                detail = '' if result is None else f' : {result.detail}'
                self._notify(f'{name} pas remis à {goal.position}{detail}')
                return False
        return True

    def _move_and_wait(self, goal: Any) -> Any:
        """Move one actuator and wait for its result; None when refused or too long."""
        outcome: list = []
        done = threading.Event()

        def finished(future: Any) -> None:
            response = future.result()
            outcome.append(None if response is None else response.result)
            done.set()

        def accepted(future: Any) -> None:
            handle = future.result()
            if handle is None or not handle.accepted:
                outcome.append(None)
                done.set()
                return
            handle.get_result_async().add_done_callback(finished)

        self._move.send_goal_async(goal).add_done_callback(accepted)
        return outcome[0] if done.wait(MOVE_TIMEOUT) and outcome else None

    def _place_robot(self, side: Side) -> None:
        if not self._place.service_is_ready():
            # Real robot: the operator's hands do this.
            return
        request = SimPlaceRobot.Request()
        request.side = int(side)
        self._place.call_async(request).add_done_callback(
            lambda future: self._on_placed(future, side),
        )

    def _on_placed(self, future: Any, side: Side) -> None:
        response = future.result()
        if response is not None and response.success:
            self._notify(f'Robot reposé près du coin {SIDE_NAMES[side]}.')
        else:
            detail = response.detail if response is not None else 'pas de réponse'
            self._notify(f'Placement refusé : {detail}')

    def _notify(self, notice: str) -> None:
        with self._lock:
            self._sequence = replace(self._sequence, notice=notice)

    def tool_state(self) -> ToolState:
        """Return the last sequence played and actuator moved from the tools."""
        with self._lock:
            return self._tools

    def _on_actuators(self, message: ActuatorStates) -> None:
        readings = tuple(
            ActuatorReading(str(state.name), float(state.value), bool(state.measured),
                            bool(state.moving))
            for state in message.actuators
        )
        with self._lock:
            self._actuators = readings
            self._actuators_received = time.monotonic()

    def play_sequence(
        self, name: str, parameters: Tuple[str, ...], places: Tuple[str, ...],
    ) -> None:
        """Play one sequence of the chosen theme alone; the strategy decides."""
        if not self._run_sequence.server_is_ready():
            with self._lock:
                self._tools = replace(
                    self._tools, run_phase=Phase.FAILED, run_name=name, run_code=None,
                    run_detail='le moteur de stratégie ne répond pas',
                )
            return
        goal = RunSequence.Goal()
        goal.sequence = name
        goal.parameters = list(parameters)
        goal.places = list(places)
        with self._lock:
            if self._tools.run_phase in (Phase.SENDING, Phase.RUNNING):
                return
            self._tools = replace(
                self._tools, run_phase=Phase.SENDING, run_name=name, run_code=None,
                run_detail='',
            )
            # Whatever the start sequence vouched for, the robot is about to move.
            self._sequence = replace(self._sequence, robot_moved=True)
        self._run_sequence.send_goal_async(goal).add_done_callback(self._on_run_accepted)

    def _on_run_accepted(self, future: Any) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self._end_run(None, 'refusée par le moteur de stratégie')
            return
        with self._lock:
            self._run = handle
            self._tools = replace(self._tools, run_phase=Phase.RUNNING)
        handle.get_result_async().add_done_callback(self._on_run_result)

    def _on_run_result(self, future: Any) -> None:
        response = future.result()
        if response is None:
            self._end_run(None, 'résultat perdu')
            return
        self._end_run(int(response.result.code), str(response.result.detail))

    def _end_run(self, code: Optional[int], detail: str) -> None:
        with self._lock:
            self._run = None
            self._tools = replace(
                self._tools,
                run_phase=Phase.SUCCEEDED if code == RUN_SUCCEEDED else Phase.FAILED,
                run_code=code, run_detail=detail,
            )

    def stop_sequence(self) -> None:
        """Ask the sequence playing to stop; its result says it was stopped."""
        with self._lock:
            run = self._run
        if run is not None:
            run.cancel_goal_async()

    def move_actuator(
        self, actuator: str, position: str, value: float, home: bool = False,
    ) -> None:
        """Move one actuator to a named position, or to a value when none; homed first if asked."""
        goal = MoveActuator.Goal()
        goal.actuator, goal.position, goal.value = actuator, position, float(value)
        goal.home = home
        with self._lock:
            self._move_serial += 1
            serial = self._move_serial
            self._tools = replace(
                self._tools, move_phase=Phase.SENDING, move_actuator=actuator,
                move_code=None, move_detail='', move_home=home,
            )
        if not self._move.server_is_ready():
            self._end_move(serial, None, 'le HAL ne sert pas les actionneurs', value)
            return

        def finished(future: Any) -> None:
            response = future.result()
            if response is None:
                self._end_move(serial, None, 'résultat perdu', value)
                return
            result = response.result
            self._end_move(serial, int(result.code), str(result.detail), float(result.value))

        def accepted(future: Any) -> None:
            handle = future.result()
            if handle is None or not handle.accepted:
                self._end_move(serial, None, 'goal refusé', value)
                return
            handle.get_result_async().add_done_callback(finished)

        self._move.send_goal_async(goal).add_done_callback(accepted)

    def home_lift(self) -> None:
        """
        Home the lift again on its bottom switch, then back to its initial position.

        Before the start sequence (ADR-071): from the bottom it rises off the
        switch and comes down onto it again; from higher, it comes down.
        """
        robot = self.project_config().robot
        if robot.gripper is None:
            self._notify('Pas d’ascenseur dans robot.yaml')
            return
        lift = robot.gripper.lift
        self.move_actuator(lift, robot.actuators[lift].initial, 0.0, home=True)

    def _end_move(self, serial: int, code: Optional[int], detail: str, value: float) -> None:
        with self._lock:
            if serial != self._move_serial:
                return
            done = code in (MOVE_REACHED, MOVE_COMMANDED)
            self._tools = replace(
                self._tools, move_phase=Phase.SUCCEEDED if done else Phase.FAILED,
                move_code=code, move_detail=detail, move_value=value,
            )

    def cancel_sequence(self) -> None:
        """Ask the running sequence to stop; the result reports CANCELED."""
        with self._lock:
            goal = self._goal
            # Not accepted yet: cancel it the moment it is.
            if goal is None and self._sequence.phase is Phase.SENDING:
                self._cancel_pending = True
        if goal is not None:
            goal.cancel_goal_async()

    def set_emergency_stop(self, engage: bool) -> None:
        """Engage or rearm the software stop; the hardware stop stays primary."""
        request = EmergencyStop.Request()
        request.engage = engage
        if self._estop.service_is_ready():
            self._estop.call_async(request)
        else:
            self.get_logger().error('emergency_stop service is unavailable')

    def _on_goal_response(self, future: Any) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self._finish(None, 'la séquence a été refusée par le robot')
            return
        with self._lock:
            self._goal = handle
            self._sequence = replace(self._sequence, phase=Phase.RUNNING)
            cancel, self._cancel_pending = self._cancel_pending, False
        handle.get_result_async().add_done_callback(self._on_result)
        if cancel:
            handle.cancel_goal_async()

    def _on_feedback(self, message: Any) -> None:
        feedback = message.feedback
        with self._lock:
            if self._sequence.phase is not Phase.RUNNING:
                return
            self._sequence = replace(
                self._sequence,
                step=int(feedback.step),
                wall=int(feedback.wall),
                contact_index=int(feedback.contact_index),
                contact_count=int(feedback.contact_count),
            )

    def _on_result(self, future: Any) -> None:
        response = future.result()
        if response is None:
            self._finish(None, 'résultat perdu')
            return
        code = int(response.result.outcome.code)
        detail = str(response.result.outcome.detail)
        if code == OUTCOME_SUCCEEDED and response.status != GoalStatus.STATUS_SUCCEEDED:
            # Two authorities disagree: never display a success (ADR-023).
            self._finish(0, f'succès annoncé sur un goal terminé en statut {response.status}')
            return
        self._finish(code, detail)

    def _finish(self, code: Optional[int], detail: str) -> None:
        with self._lock:
            self._goal = None
            self._sequence = replace(
                self._sequence,
                phase=Phase.SUCCEEDED if code == OUTCOME_SUCCEEDED else Phase.FAILED,
                outcome_code=code,
                outcome_detail=detail,
            )
