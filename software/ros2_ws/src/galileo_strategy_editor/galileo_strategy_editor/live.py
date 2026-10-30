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

"""
Try a theme in Gazebo while editing it.

The editor is a client of the public interfaces, as the operator screen is
(ADR-026): it plays a sequence (``strategy/run_sequence``, ADR-031) or a
whole match (arm, then the simulated start cord), and puts the robot back
by the operator's simulated hands and the start sequence (ADR-025). The
strategy engine itself runs on the editor's source themes, started again on
each save, when the simulation leaves it out (``strategy:=false``).
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
from typing import Any, Callable, Dict, IO, List, Optional, Tuple

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from galileo_config import Pose, ProjectConfig
from galileo_interfaces.action import CalibrateStart, MoveActuator, RunSequence
from galileo_interfaces.msg import LocalizationState, MatchState, StrategyState
from galileo_interfaces.srv import EmergencyStop, SelectStrategy, SimPlaceRobot, SimSetStartCord
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
import yaml  # type: ignore[import-untyped]

# Matches galileo_interfaces/MatchState, read back as words.
MATCH_STATES = {0: 'inconnu', 1: 'préparation', 2: 'armé', 3: 'en match', 4: 'fini'}
PREPARING, ARMED, RUNNING, FINISHED = 1, 2, 3, 4
RUN_RESULTS = {0: 'sans réponse', 1: 'réussie', 2: 'échouée', 3: 'refusée', 4: 'annulée',
               5: 'interrompue'}
SUCCEEDED = 1
# Budgets, in seconds: a whole start sequence takes some 30 s in Gazebo.
CALL_TIMEOUT = 5.0
READY_TIMEOUT = 20.0
START_TIMEOUT = 120.0
STATE_TIMEOUT = 5.0
# Gazebo and its bringup take their time to stop cleanly.
STOP_TIMEOUT = 15.0


@dataclass(frozen=True)
class LiveState:
    """What the simulation shows, as the editor's panel reads it."""

    # The robot's stack answers (match/state is published).
    connected: bool = False
    match: int = 0
    side: int = 0
    blockers: Tuple[str, ...] = ()
    remaining: float = 0.0
    # Themes and sequences the engine loaded, and the theme it plays.
    themes: Tuple[str, ...] = ()
    theme: str = ''
    sequences: Tuple[str, ...] = ()
    # 'editor': run here on the source themes, 'bringup': run by the launch.
    engine: str = ''
    robot: Optional[Pose] = None
    # The operation in progress, and what the last one said.
    busy: str = ''
    notice: str = ''
    good: bool = True
    gazebo: bool = False


def strategy_command(parameters_file: str) -> List[str]:
    """Return how the engine is started on a parameters file, simulated time."""
    share = get_package_share_directory('galileo_strategy')
    executable = Path(get_package_prefix('galileo_strategy')) / 'lib/galileo_strategy/strategy'
    return [
        str(executable), '--ros-args', '-r', '__node:=strategy',
        '--params-file', os.path.join(share, 'config', 'strategy.yaml'),
        '--params-file', parameters_file, '-p', 'use_sim_time:=true',
    ]


def strategy_parameters(config: ProjectConfig, themes_dir: Path, theme: str) -> Dict[str, Any]:
    """Return the engine's parameters on the source themes, as the bringup builds them."""
    themes = {
        path.name: str(path) for path in sorted(themes_dir.iterdir())
        if (path / 'tree.xml').is_file()
    }
    return {
        **config.strategy_themes_parameters(themes, theme),
        # The actuators, positions and paces trees may name, checked at startup.
        **config.actuator_parameters(), **config.pace_parameters(),
    }


def gazebo_command(theme: str) -> List[str]:
    """
    Return how the simulation is launched with the engine left to the editor.

    The Graal stands in the throne room from the start (ADR-060): without
    the operator screen the bringup would leave it out, and a theme that
    sets it on the roof would back into nothing.
    """
    return ['ros2', 'launch', 'galileo_sim_bringup', 'robot.launch.py', 'strategy:=false',
            'grail:=true', f'strategy_theme:={theme}']


class _Process:
    """A child process in its own group, stopped as a terminal would: Ctrl+C first."""

    def __init__(self, name: str) -> None:
        self._name = name
        self._process: Optional[subprocess.Popen] = None
        self._log: Optional[IO[str]] = None

    @property
    def running(self) -> bool:
        return self._process is not None and self._process.poll() is None

    @property
    def failed(self) -> Optional[int]:
        """Return the code it exited with on its own, or None."""
        code = None if self._process is None else self._process.poll()
        return code if code else None

    @property
    def log(self) -> str:
        return self._log.name if self._log is not None else ''

    def start(self, command: List[str]) -> str:
        """Start the command; its output goes to a log file, whose path is returned."""
        self.stop()
        log = tempfile.NamedTemporaryFile(
            'w', prefix=f'galileo_{self._name}_', suffix='.log', delete=False)
        self._log = log
        self._process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            start_new_session=True)
        return log.name

    def stop(self, timeout: float = STOP_TIMEOUT) -> None:
        """
        Stop the whole group: Ctrl+C, then SIGTERM, then SIGKILL.

        A child of a background shell ignores Ctrl+C, and Gazebo's bringup
        takes its time to stop cleanly.
        """
        process = self._process
        if process is not None and process.poll() is None:
            for sent, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, timeout / 3.0),
                               (signal.SIGKILL, None)):
                try:
                    os.killpg(process.pid, sent)
                    process.wait(wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
                except ProcessLookupError:
                    break
        self._process = None
        if self._log is not None:
            self._log.close()
            self._log = None


class Live:
    """
    A client of the simulated robot, spun on its own thread.

    Every operation runs on a worker thread, one at a time, and says how it
    ended in ``state().notice``; the editor's panel polls ``state()``.
    """

    def __init__(self, config: ProjectConfig, themes_dir: Path) -> None:
        self._config, self._themes_dir = config, themes_dir
        self._lock = threading.Lock()
        self._state = LiveState()
        self._match: Any = None
        self._goal: Any = None
        self._worker: Optional[threading.Thread] = None
        self._engine = _Process('strategy')
        # Held while the engine is stopped and started again: one engine at a time.
        self._engine_lock = threading.Lock()
        self._gazebo = _Process('gazebo')
        self._parameters = tempfile.NamedTemporaryFile(
            'w', prefix='galileo_editor_strategy_', suffix='.yaml', delete=False)
        self._parameters.close()
        self._theme = ''
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node('strategy_editor')
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._node = node
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(MatchState, 'match/state', self._on_match, latched)
        node.create_subscription(StrategyState, 'strategy/state', self._on_strategy, latched)
        node.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, latched)
        self._clients: Dict[str, Any] = {
            'select': node.create_client(SelectStrategy, 'strategy/select'),
            'arm': node.create_client(Trigger, 'match/arm'),
            'disarm': node.create_client(Trigger, 'match/disarm'),
            'reset': node.create_client(Trigger, 'match/reset'),
            'cord': node.create_client(SimSetStartCord, 'sim/start_cord'),
            'place': node.create_client(SimPlaceRobot, 'sim/place_robot'),
            'estop': node.create_client(EmergencyStop, 'emergency_stop'),
        }
        self._run = ActionClient(node, RunSequence, 'strategy/run_sequence')
        self._calibrate = ActionClient(node, CalibrateStart, 'localization/calibrate_start')
        self._move = ActionClient(node, MoveActuator, 'actuators/move')
        node.create_timer(1.0, self._watch)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        self._spinner = threading.Thread(target=self._spin, daemon=True)
        self._spinner.start()

    # -- what the editor reads ------------------------------------------------

    def state(self) -> LiveState:
        """Return what the simulation shows now."""
        with self._lock:
            match = self._match
            remaining = 0.0
            if match is not None and match.state == RUNNING:
                now = self._node.get_clock().now().nanoseconds * 1e-9
                started = match.started_at.sec + match.started_at.nanosec * 1e-9
                remaining = max(0.0, match.duration - (now - started))
            return replace(self._state, remaining=remaining, gazebo=self._gazebo.running)

    def _update(self, **changes: Any) -> None:
        with self._lock:
            self._state = replace(self._state, **changes)

    def _say(self, notice: str, good: bool = True) -> None:
        self._update(notice=notice, good=good)

    # -- subscriptions ----------------------------------------------------------

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception:  # noqa: BLE001 - shutting down while spinning
            pass

    def _on_match(self, message: Any) -> None:
        with self._lock:
            self._match = message
            self._state = replace(
                self._state, connected=True, match=int(message.state), side=int(message.side),
                blockers=tuple(message.arm_blockers))

    def _on_strategy(self, message: Any) -> None:
        with self._lock:
            self._state = replace(
                self._state, themes=tuple(message.themes), theme=message.theme,
                sequences=tuple(sequence.name for sequence in message.sequences))

    def _on_localization(self, message: Any) -> None:
        pose = Pose(message.pose.x, message.pose.y, message.pose.theta)
        self._update(robot=pose if message.valid else None)

    def _watch(self) -> None:
        """Run the engine here when the simulation left it out; say who runs it."""
        if not self._engine_lock.acquire(blocking=False):
            return  # being started again
        try:
            self._watch_engine()
        finally:
            self._engine_lock.release()

    def _watch_engine(self) -> None:
        node = self._node
        connected = node.count_publishers('match/state') > 0
        if not connected:
            self._update(connected=False, robot=None)
        if self._engine.running:
            self._update(engine='editor')
            return
        if self._engine.failed is not None:
            # Started again on the next save, never in a loop.
            if self._state.engine == 'editor':
                self._update(engine='', notice=(
                    f'Moteur de stratégie arrêté (code {self._engine.failed}) : '
                    f'voir {self._engine.log}'), good=False)
            return
        if node.count_publishers('strategy/state') > 0:
            self._update(engine='bringup')
        elif connected and self._theme and not self._state.busy:
            self._restart(self._theme)

    # -- the engine and Gazebo ----------------------------------------------------

    def follow(self, theme: str) -> None:
        """Remember the theme edited: the engine starts on it when the simulation comes up."""
        self._theme = theme

    def reload(self, theme: str) -> bool:
        """
        Start the engine again on the saved source themes.

        False without a simulation, or when its bringup runs the engine:
        two engines would answer the same robot.
        """
        self._theme = theme
        if not (self._state.connected or self._gazebo.running):
            return False
        with self._engine_lock:
            if self._state.engine == 'bringup' and not self._engine.running:
                return False
            return self._restart(theme)

    def _restart(self, theme: str) -> bool:
        """Start the engine on the source themes; the caller holds the engine lock."""
        try:
            parameters = strategy_parameters(self._config, self._themes_dir, theme)
        except (OSError, ValueError) as error:
            self._say(f'Thèmes non chargeables : {error}', good=False)
            return False
        Path(self._parameters.name).write_text(
            yaml.safe_dump({'/**/strategy': {'ros__parameters': parameters}}), encoding='utf-8')
        # Forgotten until the new engine says what it loaded.
        self._update(themes=(), sequences=(), engine='editor')
        log = self._engine.start(strategy_command(self._parameters.name))
        self._say(f'Moteur de stratégie relancé sur « {theme} » (journal : {log}).')
        return True

    def launch_gazebo(self, theme: str) -> None:
        """Launch the simulation, the engine left to the editor."""
        if self._gazebo.running:
            return
        self._theme = theme
        log = self._gazebo.start(gazebo_command(theme))
        self._say(f'Gazebo démarre… (journal : {log})')

    def close(self) -> None:
        """Stop what the editor started, then leave ROS."""
        self.cancel_sequence()
        with self._engine_lock:
            self._engine.stop()
        self._gazebo.stop()
        self._executor.shutdown(timeout_sec=1.0)
        self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        Path(self._parameters.name).unlink(missing_ok=True)

    # -- operations ---------------------------------------------------------------

    def _start(self, name: str, work: Callable[[], str]) -> bool:
        """Run one operation on a worker thread; refused while another runs."""
        with self._lock:
            if self._state.busy:
                return False
            self._state = replace(self._state, busy=name, notice=f'{name}…', good=True)

        def run() -> None:
            try:
                notice, good = work(), True
            except OperationFailed as error:
                notice, good = str(error), False
            with self._lock:
                self._state = replace(self._state, busy='', notice=notice, good=good)

        self._worker = threading.Thread(target=run, daemon=True)
        self._worker.start()
        return True

    def play_sequence(
        self, theme: str, sequence: str, parameters: List[str], places: List[str],
    ) -> bool:
        """Play one sequence of the theme alone, while preparing (ADR-031)."""
        def work() -> str:
            self._prepared(theme, sequence)
            goal = RunSequence.Goal()
            goal.sequence, goal.parameters, goal.places = sequence, parameters, places
            result = self._action(self._run, goal, START_TIMEOUT, keep=True)
            code = int(result.code) if result is not None else 0
            said = f'{sequence} : {RUN_RESULTS.get(code, code)}'
            detail = result.detail if result is not None else ''
            if code != SUCCEEDED:
                raise OperationFailed(f'{said} — {detail}' if detail else said)
            return said
        return self._start(f'Séquence {sequence}', work)

    def play_match(self, theme: str) -> bool:
        """
        Arm the match on the theme and pull the simulated start cord.

        A match starts from the start: the robot goes back there first when
        the match could not be armed as it stands (ADR-028).
        """
        def work() -> str:
            if self._match_state() != PREPARING or self._state.blockers:
                self._to_start()
            self._prepared(theme)
            self._cord(inserted=True)
            try:
                self._wait(lambda: not self._state.blockers, STATE_TIMEOUT, 'un match armable')
            except OperationFailed:
                raise OperationFailed(
                    'Armement impossible : ' + ', '.join(self._state.blockers)) from None
            reply = self._call('arm', Trigger.Request())
            if not reply.success:
                raise OperationFailed(f'Armement refusé : {reply.message}')
            self._wait(lambda: self._match_state() == ARMED, STATE_TIMEOUT, 'armé')
            self._cord(inserted=False)
            self._wait(lambda: self._match_state() == RUNNING, STATE_TIMEOUT, 'le départ')
            return f'Match lancé sur « {theme} ».'
        return self._start('Match', work)

    def stop(self) -> bool:
        """Stop a sequence, or end a match by the emergency stop, released at once."""
        if self.cancel_sequence():
            return True

        def work() -> str:
            if self._match_state() == RUNNING:
                self._end_match()
                return 'Match arrêté (arrêt d’urgence, relâché).'
            return 'Rien à arrêter.'
        return self._start('Arrêt', work)

    def reset(self) -> bool:
        """Put the robot back at its corner, then play the start sequence (ADR-025)."""
        def work() -> str:
            self._to_start()
            return 'Robot au départ, recalé : prêt à jouer.'
        return self._start('Au départ', work)

    def cancel_sequence(self) -> bool:
        """Cancel the sequence being played, if any."""
        goal = self._goal
        if goal is None:
            return False
        goal.cancel_goal_async()
        return True

    # -- helpers ------------------------------------------------------------------

    def _to_start(self) -> None:
        """End what plays, prepare a new match, put the robot at its corner and dock."""
        state = self._match_state()
        if state == RUNNING:
            self._end_match()
        elif state == ARMED:
            self._call('disarm', Trigger.Request())
        if self._match_state() == FINISHED:
            reply = self._call('reset', Trigger.Request())
            if not reply.success:
                raise OperationFailed(f'Nouveau match refusé : {reply.message}')
        self._wait(lambda: self._match_state() == PREPARING, STATE_TIMEOUT, 'la préparation')
        self._actuators_home()
        side = self._state.side
        place = SimPlaceRobot.Request()
        place.side = side
        placed = self._call('place', place)
        if not placed.success:
            raise OperationFailed(f'Placement refusé : {placed.detail}')
        goal = CalibrateStart.Goal()
        goal.side, goal.placement = side, CalibrateStart.Goal.PLACED_AT_CORNER
        result = self._action(self._calibrate, goal, START_TIMEOUT)
        if result is None or result.outcome.code != result.outcome.SUCCEEDED:
            detail = '' if result is None else result.outcome.detail
            raise OperationFailed(f'Séquence de départ échouée {detail}'.strip())

    def _actuators_home(self) -> None:
        """
        Put every actuator back where robot.yaml starts it, the pumps first.

        The operator's hands refuse to lift a robot that may hold a stone,
        and the match does not arm before each actuator is in place (ADR-063).
        """
        actuators = self._config.robot.actuators
        gripper = self._config.robot.gripper
        pumps = gripper.vacuums if gripper is not None else ()
        for name in sorted(actuators, key=lambda name: name not in pumps):
            goal = MoveActuator.Goal()
            goal.actuator, goal.position = name, actuators[name].initial
            result = self._action(self._move, goal, START_TIMEOUT)
            if result is None or result.code not in (
                    MoveActuator.Result.REACHED, MoveActuator.Result.COMMANDED):
                detail = '' if result is None else result.detail
                raise OperationFailed(f'{name} pas remis à {goal.position} {detail}'.strip())

    def _match_state(self) -> int:
        with self._lock:
            return int(self._match.state) if self._match is not None else 0

    def _prepared(self, theme: str, sequence: str = '') -> None:
        """Wait for the engine to offer the theme, choose it, while preparing."""
        def offered() -> bool:
            with self._lock:
                state = self._state
            return theme in state.themes and (
                not sequence or state.theme != theme or sequence in state.sequences)
        self._wait(offered, READY_TIMEOUT, f'le moteur de stratégie avec « {theme} »')
        if self._match_state() != PREPARING:
            raise OperationFailed(
                'Le match n’est pas en préparation : « Au départ » d’abord.')
        if self._state.theme != theme:
            request = SelectStrategy.Request()
            request.theme = theme
            reply = self._call('select', request)
            if not reply.accepted:
                raise OperationFailed(f'Thème refusé : {reply.detail}')
            self._wait(lambda: self._state.theme == theme, STATE_TIMEOUT, 'le thème choisi')
        if sequence and sequence not in self._state.sequences:
            raise OperationFailed(f'Le moteur ne connaît pas {sequence} : enregistrer d’abord.')

    def _end_match(self) -> None:
        request = EmergencyStop.Request()
        request.engage = True
        self._call('estop', request)
        try:
            self._wait(lambda: self._match_state() == FINISHED, STATE_TIMEOUT, 'la fin du match')
        finally:
            request.engage = False
            self._call('estop', request)

    def _cord(self, inserted: bool) -> None:
        request = SimSetStartCord.Request()
        request.inserted = inserted
        reply = self._call('cord', request)
        if not reply.accepted:
            raise OperationFailed(f'Tirette refusée : {reply.detail}')

    def _call(self, name: str, request: Any) -> Any:
        client = self._clients[name]
        if not client.wait_for_service(timeout_sec=CALL_TIMEOUT):
            raise OperationFailed(
                f'Service {client.srv_name} absent : la simulation tourne-t-elle ?')
        return self._result(client.call_async(request), CALL_TIMEOUT, client.srv_name)

    def _action(self, client: Any, goal: Any, timeout: float, keep: bool = False) -> Any:
        if not client.wait_for_server(timeout_sec=CALL_TIMEOUT):
            raise OperationFailed('Action absente : la simulation tourne-t-elle ?')
        handle = self._result(client.send_goal_async(goal), CALL_TIMEOUT, 'objectif')
        if not handle.accepted:
            raise OperationFailed('Objectif refusé.')
        if keep:
            self._goal = handle
        try:
            reply = self._result(handle.get_result_async(), timeout, 'résultat')
        finally:
            self._goal = None
        return reply.result if reply is not None else None

    @staticmethod
    def _result(future: Any, timeout: float, what: str) -> Any:
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise OperationFailed(f'Pas de réponse à temps : {what}')
        return future.result()

    @staticmethod
    def _wait(condition: Callable[[], bool], timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise OperationFailed(f'Attente trop longue : {what}')
            time.sleep(0.05)


class OperationFailed(Exception):
    """An operation stopped short; its message says why, in the operator's words."""
