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
The contract served over a fake motor board, in process, without any simulator.

A second backend, however small, is what keeps the boundary honest: if the
HAL only ever ran over Gazebo, nothing would stop it from quietly depending on
the simulation. This board is also the model the CAN backend follows.
"""

import math
import threading
import time
from typing import Any, Callable, Iterator, List, Optional, Tuple, Union

from action_msgs.msg import GoalStatus
from galileo_config.body import MotionLimits
from galileo_config.geometry import compose_pose, inverse_pose, Pose
from galileo_hal_core.backend import (
    BackendEvents,
    Estimate,
    Motion,
    MotionBackend,
    MotionRun,
    Outcome,
    Progress,
    RecalibrateMotion,
    TranslateMotion,
)
from galileo_hal_core.configuration import HalConfiguration
from galileo_hal_core.hal_node import HalNode
from galileo_interfaces.action import Recalibrate, Translate
from galileo_interfaces.msg import (
    ActuatorState,
    ActuatorStates,
    HalStatus,
    LoadState,
    LocalizationState,
    MotionOutcome,
)
from galileo_interfaces.srv import EmergencyStop, InitializePose, MotionLease
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

PERIOD = 0.02
SPEED = 0.2
NOMINAL = MotionLimits(0.4, 2.0, 0.8, 4.0)
CARRYING = MotionLimits(0.1, 2.0, 0.4, 2.0)
START = Pose(0.5, 1.0, math.pi)
PARAMETERS = {
    'field.length_x': 3.0, 'field.width_y': 2.0,
    'robot.dock_offset': 0.1,
    # A chassis turning on 0.197 m; holding, a load 0.15 m ahead turns on 0.302 m.
    'footprint.empty.x': [0.1, -0.1, -0.1, 0.1], 'footprint.empty.y': [0.17, 0.17, -0.17, -0.17],
    'footprint.loaded.x': [0.25, -0.1, -0.1, 0.25],
    'footprint.loaded.y': [0.17, 0.17, -0.17, -0.17],
    'load.vacuums': ['pump'],
    # The gripper's drawer: the robot drives only with it in (ADR-075).
    'load.drawer': 'drawer', 'load.drawer_tolerance': 0.002,
    'carrying.linear_speed': 0.1, 'carrying.angular_speed': 5.0,
    'carrying.linear_acceleration': 0.4, 'carrying.angular_acceleration': 2.0,
    # A slow pace that leaves the turns to the profile (ADR-062).
    'paces.names': ['approach'], 'paces.linear_speed': [0.15], 'paces.angular_speed': [0.0],
    'paces.linear_acceleration': [0.5], 'paces.angular_acceleration': [0.0],
    'start_pose.x': START.x, 'start_pose.y': START.y, 'start_pose.theta': START.theta,
    'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01,
    'control.period': PERIOD, 'control.feedback_period': 0.1, 'publication.period': PERIOD,
    'safety.odom_stale_timeout': 0.25, 'command_timeout': 0.15,
    'timeout.rotate': 5.0, 'timeout.translate': 10.0,
    'timeout.go_to_pose': 10.0, 'timeout.recalibrate': 10.0,
    'docking.west.min': 0.3, 'docking.west.max': 1.7,
    # One quarry stack along the south edge (ADR-066).
    'robot.front_offset': 0.1,
    'landmarks.x': [0.75], 'landmarks.y': [0.055], 'landmarks.length': [0.32],
    'landmarks.width': [0.11], 'landmarks.yaw': [0.0],
    'landmarks.tolerance': 0.007, 'landmarks.heading_window': 0.15,
}


class _Drive(MotionRun):
    """Drive straight at constant speed until the distance is covered."""

    def __init__(self, board: 'FakeBoard', distance: float) -> None:
        self._board = board
        self._goal = board.travelled + distance
        self._direction = math.copysign(1.0, distance)

    def step(self) -> Union[Progress, Outcome]:
        remaining = (self._goal - self._board.travelled) * self._direction
        if remaining <= 0.0:
            self._board.speed = 0.0
            return Outcome(MotionOutcome.SUCCEEDED, 'motion completed')
        self._board.speed = self._direction * SPEED
        return Progress(distance_remaining=remaining)


class _Dock(MotionRun):
    """Touch the wall at once and correct the table pose."""

    def __init__(self, board: 'FakeBoard') -> None:
        self._board = board

    def step(self) -> Union[Progress, Outcome]:
        revision = self._board.correct(Pose(0.05, 0.0, 0.0))
        return Outcome(MotionOutcome.CONTACT_INFERRED, 'contact', revision=revision)


class FakeBoard(MotionBackend):
    """A perfect board measured every period, driving only when granted."""

    name = 'fake'
    hardware_id = 'test'

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.speed = 0.0
        self.travelled = 0.0
        self.grants: List[bool] = []
        self.limits: List[MotionLimits] = []
        self._estimate: Optional[Estimate] = None
        self._map_from_odom = START
        self._bounds = (0.0, 0.0, 0.0)
        self._revision = 0

    def attach(self, node: Node, config: HalConfiguration, events: BackendEvents) -> None:
        self.node = node
        self.events = events
        self._map_from_odom = config.start_pose
        self._bounds = (config.start_position_bound, config.start_position_bound,
                        config.start_heading_bound)
        node.create_timer(PERIOD, self._measure)

    @property
    def distance_tolerance(self) -> float:
        return 0.01

    @property
    def angle_tolerance(self) -> float:
        return 0.02

    @property
    def nominal_limits(self) -> MotionLimits:
        return NOMINAL

    def estimate(self) -> Optional[Estimate]:
        with self.lock:
            return self._estimate

    def begin(self, motion: Motion, limits: MotionLimits) -> MotionRun:
        self.limits.append(limits)
        if isinstance(motion, RecalibrateMotion):
            return _Dock(self)
        assert isinstance(motion, TranslateMotion)
        return _Drive(self, motion.distance)

    def grant(self, session: str, valid_until: float, allowed: bool) -> None:
        self.grants.append(allowed)
        if not allowed:
            self.speed = 0.0

    def declare_pose(self, pose: Pose, bounds: Tuple[float, float, float]) -> Optional[int]:
        with self.lock:
            self._map_from_odom = compose_pose(pose, inverse_pose(Pose(self.travelled, 0.0, 0.0)))
            self._bounds = bounds
            self._revision += 1
            return self._revision

    def correct(self, shift: Pose) -> int:
        with self.lock:
            self._map_from_odom = Pose(
                self._map_from_odom.x + shift.x, self._map_from_odom.y, self._map_from_odom.theta,
            )
            self._revision += 1
            return self._revision

    def _measure(self) -> None:
        with self.lock:
            self.travelled += self.speed * PERIOD
            self._estimate = Estimate(
                stamp=self.node.get_clock().now().to_msg(), received=time.monotonic(),
                odom_pose=Pose(self.travelled, 0.0, 0.0), linear=self.speed, angular=0.0,
                map_from_odom=self._map_from_odom, revision=self._revision,
                bounds=self._bounds, covariance=(0.0,) * 36,
            )


class Harness:
    """A HAL over the fake board and a client, spun together in the background."""

    def __init__(self) -> None:
        self.board = FakeBoard()
        self.hal = HalNode('hal_test', self.board)
        self.client = Node('hal_test_client')
        self.status: Optional[HalStatus] = None
        self.states: List[LocalizationState] = []
        self.loads: List[LoadState] = []
        # The actuator board's report of the one pump: (value, moving), or
        # None while it says nothing.
        self.pump: Optional[Tuple[float, bool]] = (0.0, False)
        # Its report of the drawer, likewise.
        self.drawer: Optional[Tuple[float, bool]] = (0.0, False)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.client.create_subscription(LoadState, 'robot/load', self.loads.append, latched)
        self._actuators = self.client.create_publisher(
            ActuatorStates, 'actuators/state',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.client.create_timer(0.05, self._report_pump)
        self.client.create_subscription(
            HalStatus, 'hal/status', lambda message: setattr(self, 'status', message), latched,
        )
        self.client.create_subscription(
            LocalizationState, 'localization/state', self.states.append, latched,
        )
        self.translate = ActionClient(self.client, Translate, 'motion/translate')
        self.recalibrate = ActionClient(self.client, Recalibrate, 'motion/recalibrate')
        self.estop = self.client.create_client(EmergencyStop, 'emergency_stop')
        self.lease = self.client.create_client(MotionLease, 'motion/lease')
        self.initialize = self.client.create_client(InitializePose, 'localization/initialize')
        # The executor every HAL process runs (runtime.spin): coroutine services
        # such as InitializePose must be awaited the same way here.
        self.executor = EventsExecutor()
        self.executor.add_node(self.hal)
        self.executor.add_node(self.client)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _report_pump(self) -> None:
        if self.pump is None:
            return
        states = []
        for name, report in (('pump', self.pump), ('drawer', self.drawer)):
            if report is not None:
                state = ActuatorState()
                state.name, (state.value, state.moving) = name, report
                states.append(state)
        self._actuators.publish(ActuatorStates(actuators=states))

    def carrying(self, holding: bool) -> None:
        self.pump = (1.0 if holding else 0.0, False)
        want = LoadState.CARRYING if holding else LoadState.EMPTY
        self.wait_for(lambda: self.status is not None and self.status.load == want, 'the load')

    def wait_for(self, predicate: Callable[[], bool], label: str, timeout: float = 3.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        raise AssertionError(f'timed out waiting for {label}')

    def result(self, future: Any, timeout: float = 3.0) -> Any:
        self.wait_for(future.done, 'a reply', timeout)
        return future.result()

    def ready(self) -> None:
        self.wait_for(
            lambda: self.status is not None and self.status.state == HalStatus.READY, 'READY',
        )
        # A request sent before discovery completes is lost, not queued.
        for action in (self.translate, self.recalibrate):
            assert action.wait_for_server(timeout_sec=3.0)
        for service in (self.estop, self.lease, self.initialize):
            assert service.wait_for_service(timeout_sec=3.0)

    def call_estop(self, engage: bool) -> None:
        request = EmergencyStop.Request()
        request.engage = engage
        assert self.result(self.estop.call_async(request)).active is engage

    def close(self) -> None:
        self.executor.shutdown()
        self.thread.join(1.0)
        self.hal.destroy_node()
        self.client.destroy_node()


@pytest.fixture
def harness() -> Iterator[Harness]:
    arguments = ['test_hal_node_ros', '--ros-args']
    for name, value in PARAMETERS.items():
        arguments += ['-p', f'{name}:={value!r}'.replace("'", '"') if isinstance(value, list)
                      else f'{name}:={value}']
    rclpy.init(args=arguments)
    subject = Harness()
    try:
        yield subject
    finally:
        subject.close()
        rclpy.shutdown()


def _translate(harness: Harness, distance: float, lease_id: str = '', pace: str = '') -> Any:
    goal = Translate.Goal()
    goal.distance = distance
    goal.lease_id = lease_id
    goal.pace = pace
    return harness.result(harness.translate.send_goal_async(goal))


def test_ready_only_once_measured_then_a_motion_runs_to_its_outcome(harness: Harness) -> None:
    harness.ready()
    assert harness.status is not None and harness.status.backend == 'fake'
    handle = _translate(harness, 0.1)
    assert handle.accepted
    reply = harness.result(handle.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.SUCCEEDED
    assert reply.status == GoalStatus.STATUS_SUCCEEDED
    # Measured once per period: the last one may overshoot by a period of travel.
    assert harness.board.travelled == pytest.approx(0.1, abs=2.0 * SPEED * PERIOD)
    # Driving was granted while moving, and the stop always follows.
    assert True in harness.board.grants and harness.board.grants[-1] is False


def test_a_goal_without_the_current_lease_is_rejected(harness: Harness) -> None:
    harness.ready()
    assert harness.status is not None
    acquire = MotionLease.Request()
    acquire.operation = MotionLease.Request.ACQUIRE
    acquire.session_id = harness.status.session_id
    acquire.duration = 0.5
    grant = harness.result(harness.lease.call_async(acquire))
    assert grant.accepted
    assert not _translate(harness, 0.1).accepted
    owned = _translate(harness, 0.02, grant.lease_id)
    assert owned.accepted
    reply = harness.result(owned.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.SUCCEEDED


def test_an_emergency_stop_ends_the_motion_and_stops_the_drive(harness: Harness) -> None:
    harness.ready()
    handle = _translate(harness, -1.0)
    assert handle.accepted
    harness.wait_for(lambda: harness.board.speed != 0.0, 'the drive moving')
    harness.call_estop(True)
    reply = harness.result(handle.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.ESTOPPED
    assert harness.board.speed == 0.0
    assert not _translate(harness, 0.1).accepted
    harness.call_estop(False)
    harness.ready()


def test_nothing_is_admitted_before_the_pumps_are_heard(harness: Harness) -> None:
    harness.pump = None
    time.sleep(0.5)
    assert harness.status is not None and harness.status.state == HalStatus.INITIALIZING
    assert harness.status.load == LoadState.UNKNOWN
    assert 'carries' in harness.status.detail
    harness.pump = (0.0, False)
    harness.ready()
    assert harness.status.load == LoadState.EMPTY


def test_a_running_or_venting_pump_publishes_the_loaded_body(harness: Harness) -> None:
    harness.ready()
    harness.wait_for(lambda: bool(harness.loads), 'the first load')
    empty = harness.loads[-1]
    assert empty.state == LoadState.EMPTY and not empty.measured
    assert [value for p in empty.footprint.points for value in (p.x, p.y)] == pytest.approx(
        [0.1, 0.17, -0.1, 0.17, -0.1, -0.17, 0.1, -0.17], abs=1e-6)
    assert (empty.limits.linear_speed, empty.limits.angular_acceleration) == (0.4, 4.0)
    harness.carrying(True)
    loaded = harness.loads[-1]
    assert loaded.state == LoadState.CARRYING and loaded.revision == empty.revision + 1
    assert max(p.x for p in loaded.footprint.points) == pytest.approx(0.25)
    # Every cap is the stricter of the drive's own and the carrying one.
    assert (loaded.limits.linear_speed, loaded.limits.angular_speed,
            loaded.limits.linear_acceleration,
            loaded.limits.angular_acceleration) == pytest.approx(CARRYING.values)
    # A row still venting may still hold its stone.
    harness.pump = (0.0, True)
    time.sleep(0.3)
    assert harness.status is not None and harness.status.load == LoadState.CARRYING
    harness.carrying(False)


def test_a_motion_runs_under_the_caps_of_what_is_carried(harness: Harness) -> None:
    harness.ready()
    handle = _translate(harness, 0.05)
    assert handle.accepted
    harness.result(handle.get_result_async())
    harness.carrying(True)
    handle = _translate(harness, 0.05)
    assert handle.accepted
    harness.result(handle.get_result_async())
    assert harness.board.limits == [NOMINAL, CARRYING]


def test_a_motion_runs_at_the_pace_it_names_under_the_load_caps(harness: Harness) -> None:
    harness.ready()
    for carrying in (False, True):
        harness.carrying(carrying)
        handle = _translate(harness, 0.05, pace='approach')
        assert handle.accepted
        harness.result(handle.get_result_async())
    harness.carrying(False)
    # The pace caps what it names and keeps the rest; the load's caps still
    # apply, the stricter of each winning.
    assert harness.board.limits == [
        MotionLimits(0.15, 2.0, 0.5, 4.0), MotionLimits(0.1, 2.0, 0.4, 2.0)]


def test_a_pace_robot_yaml_does_not_name_is_refused(harness: Harness) -> None:
    harness.ready()
    assert not _translate(harness, 0.05, pace='aproach').accepted
    assert harness.board.limits == []


def test_the_robot_drives_only_with_the_drawer_in(harness: Harness) -> None:
    harness.ready()
    for report in ((0.14, False), (0.001, True), None):
        harness.drawer = report
        time.sleep(0.3)
        assert not _translate(harness, 0.05).accepted, report
        goal = Recalibrate.Goal()
        goal.wall = Recalibrate.Goal.WALL_WEST
        assert not harness.result(harness.recalibrate.send_goal_async(goal)).accepted
    # In, within its tolerance.
    harness.drawer = (0.001, False)
    time.sleep(0.3)
    handle = _translate(harness, 0.05)
    assert handle.accepted
    harness.result(handle.get_result_async())


def test_carrying_needs_room_for_the_load_and_still_docks(harness: Harness) -> None:
    harness.ready()
    harness.carrying(True)
    # Facing west from x = 0.5: arriving at 0.2 leaves room for the chassis
    # alone (0.1 m ahead of the axis), not for the stack it carries (0.25 m).
    assert not _translate(harness, 0.3).accepted
    # The stack hangs in front, the rear face docks (ADR-065).
    goal = Recalibrate.Goal()
    goal.wall = Recalibrate.Goal.WALL_WEST
    assert harness.result(harness.recalibrate.send_goal_async(goal)).accepted


def test_a_load_caught_during_a_motion_ends_it(harness: Harness) -> None:
    harness.ready()
    handle = _translate(harness, -0.4)
    assert handle.accepted
    harness.pump = (1.0, False)
    reply = harness.result(handle.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.INTERNAL_ERROR
    assert 'load changed' in reply.result.outcome.detail
    assert harness.board.speed == 0.0


def test_a_motion_admitted_while_a_row_vents_starts_once_it_has_let_go(
    harness: Harness,
) -> None:
    """The match ends during a release: the way home waits for the valves, then runs empty."""
    harness.ready()
    harness.carrying(True)
    harness.pump = (0.0, True)
    time.sleep(0.2)
    handle = _translate(harness, -0.1)
    assert handle.accepted
    time.sleep(0.3)
    assert harness.board.limits == [] and harness.board.speed == 0.0
    harness.pump = (0.0, False)
    reply = harness.result(handle.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.SUCCEEDED
    assert harness.board.limits == [NOMINAL]


def test_a_motion_waiting_on_the_pumps_can_be_canceled(harness: Harness) -> None:
    harness.ready()
    harness.carrying(True)
    harness.pump = (0.0, True)
    time.sleep(0.2)
    handle = _translate(harness, -0.1)
    assert handle.accepted
    harness.result(handle.cancel_goal_async())
    reply = harness.result(handle.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.CANCELED
    assert harness.board.limits == []
    harness.carrying(False)


def test_a_correction_is_published_before_the_goal_answers(harness: Harness) -> None:
    harness.ready()
    goal = Recalibrate.Goal()
    goal.wall = Recalibrate.Goal.WALL_WEST
    handle = harness.result(harness.recalibrate.send_goal_async(goal))
    assert handle.accepted
    reply = harness.result(handle.get_result_async())
    assert reply.result.outcome.code == MotionOutcome.CONTACT_INFERRED
    assert reply.result.correction_revision == 1
    harness.wait_for(
        lambda: any(state.correction_revision == 1 for state in harness.states),
        'the corrected pose',
    )
    # A wall outside its configured docking span is refused before moving.
    goal.wall = Recalibrate.Goal.WALL_NORTH
    assert not harness.result(harness.recalibrate.send_goal_async(goal)).accepted


def test_a_declared_pose_is_published_before_the_reply(harness: Harness) -> None:
    harness.ready()
    assert harness.status is not None
    request = InitializePose.Request()
    request.session_id = harness.status.session_id
    request.pose.x, request.pose.y, request.pose.theta = 1.0, 1.5, 0.0
    request.error_bound_x = request.error_bound_y = 0.02
    request.error_bound_theta = 0.05
    reply = harness.result(harness.initialize.call_async(request))
    assert reply.accepted, reply.detail
    harness.wait_for(
        lambda: any(state.correction_revision == reply.correction_revision
                    and math.isclose(state.pose.x, 1.0) for state in harness.states),
        'the declared pose',
    )


def test_a_fault_requiring_a_restart_survives_the_emergency_stop_rearm(
    harness: Harness,
) -> None:
    harness.ready()
    harness.board.events.backend_fault('measurement clock reset', restart_required=True)
    harness.wait_for(
        lambda: harness.status is not None and harness.status.state == HalStatus.FAULT,
        'FAULT',
    )
    harness.call_estop(True)
    harness.call_estop(False)
    time.sleep(0.2)
    assert harness.status is not None and harness.status.state == HalStatus.FAULT
    assert not _translate(harness, 0.1).accepted
