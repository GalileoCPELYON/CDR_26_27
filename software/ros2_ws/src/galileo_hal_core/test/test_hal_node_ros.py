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
from galileo_interfaces.msg import HalStatus, LocalizationState, MotionOutcome
from galileo_interfaces.srv import EmergencyStop, InitializePose, MotionLease
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

PERIOD = 0.02
SPEED = 0.2
START = Pose(0.5, 1.0, math.pi)
PARAMETERS = {
    'field.length_x': 3.0, 'field.width_y': 2.0,
    'robot.footprint_radius': 0.2, 'robot.bumper_offset': 0.1,
    'start_pose.x': START.x, 'start_pose.y': START.y, 'start_pose.theta': START.theta,
    'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01,
    'control.period': PERIOD, 'control.feedback_period': 0.1,
    'safety.odom_stale_timeout': 0.25, 'command_timeout': 0.15,
    'timeout.rotate': 5.0, 'timeout.translate': 10.0,
    'timeout.go_to_pose': 10.0, 'timeout.recalibrate': 10.0,
    'docking.west.min': 0.3, 'docking.west.max': 1.7,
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

    def estimate(self) -> Optional[Estimate]:
        with self.lock:
            return self._estimate

    def begin(self, motion: Motion) -> MotionRun:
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
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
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
        arguments += ['-p', f'{name}:={value}']
    rclpy.init(args=arguments)
    subject = Harness()
    try:
        yield subject
    finally:
        subject.close()
        rclpy.shutdown()


def _translate(harness: Harness, distance: float, lease_id: str = '') -> Any:
    goal = Translate.Goal()
    goal.distance = distance
    goal.lease_id = lease_id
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
