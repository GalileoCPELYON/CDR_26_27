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
The HAL contract served over the CAN backend, against a fake motor board.

The whole stack of the robot above the bus: HalNode, CanBackend, MotorBoard and
the catalogue codec, with an in-memory bus in place of SocketCAN.
"""

import math
from pathlib import Path
import threading
import time
from typing import Any, Callable, Iterator, List, Optional

from fake_board import FakeMotorBoard, LoopbackBus
from galileo_can_catalog import load_catalog
from galileo_hal_can.backend import CanBackend
from galileo_hal_can.board import LinkError
from galileo_hal_core.hal_node import HalNode
from galileo_interfaces.action import GoToPose, Recalibrate, Translate
from galileo_interfaces.msg import (
    ActuatorState,
    ActuatorStates,
    HalStatus,
    LocalizationState,
    MotionOutcome,
)
from galileo_interfaces.srv import EmergencyStop, InitializePose
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'hal_can.yaml'
START = (0.5, 1.0, math.pi)
# The contract inputs the robot bringup will give; the link settings come from hal_can.yaml.
PARAMETERS = {
    'field.length_x': 3.0, 'field.width_y': 2.0,
    'robot.bumper_offset': 0.1,
    'footprint.empty.x': [0.1, -0.1, -0.1, 0.1], 'footprint.empty.y': [0.17, 0.17, -0.17, -0.17],
    'footprint.loaded.x': [0.25, -0.1, -0.1, 0.25],
    'footprint.loaded.y': [0.17, 0.17, -0.17, -0.17],
    'load.vacuums': ['pump'],
    'carrying.linear_speed': 0.1, 'carrying.angular_speed': 1.0,
    'carrying.linear_acceleration': 0.4, 'carrying.angular_acceleration': 2.0,
    'start_pose.x': START[0], 'start_pose.y': START[1], 'start_pose.theta': START[2],
    'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01,
    'control.period': 0.02, 'control.feedback_period': 0.1,
    # Wider than the robot's: the HAL, the fake board and its bus share one
    # process on a loaded CI machine, and a late grant would stop the board as
    # it must. Expiry itself is tested against the board, in test_board.py.
    'safety.odom_stale_timeout': 0.5, 'command_timeout': 0.5,
    'timeout.rotate': 5.0, 'timeout.translate': 10.0,
    'timeout.go_to_pose': 10.0, 'timeout.recalibrate': 10.0,
    'docking.west.min': 0.3, 'docking.west.max': 1.7,
}


def _arguments(**overrides: Any) -> List[str]:
    arguments = ['test_backend_ros', '--ros-args', '--params-file', str(CONFIG)]
    for name, value in {**PARAMETERS, **overrides}.items():
        text = repr(value).replace("'", '"') if isinstance(value, list) else str(value)
        arguments += ['-p', f'{name}:={text}']
    return arguments


class Harness:
    """A HAL over the CAN backend, a fake board on the other end of the bus, and a client."""

    def __init__(self) -> None:
        catalog = load_catalog()
        self.bus = LoopbackBus()
        self.board = FakeMotorBoard(catalog, self.bus.board)
        self.hal = HalNode('hal_can', CanBackend(lambda settings, catalog: self.bus.pi))
        self.client = Node('hal_can_test_client')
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
        self._actuators = self.client.create_publisher(
            ActuatorStates, 'actuators/state',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.client.create_timer(0.05, self._report_pump)
        self.translate = ActionClient(self.client, Translate, 'motion/translate')
        self.goto = ActionClient(self.client, GoToPose, 'motion/go_to_pose')
        self.recalibrate = ActionClient(self.client, Recalibrate, 'motion/recalibrate')
        self.estop = self.client.create_client(EmergencyStop, 'emergency_stop')
        self.initialize = self.client.create_client(InitializePose, 'localization/initialize')
        self.executor = EventsExecutor()
        self.executor.add_node(self.hal)
        self.executor.add_node(self.client)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _report_pump(self) -> None:
        state = ActuatorState()
        state.name, state.value, state.moving = 'pump', 0.0, False
        self._actuators.publish(ActuatorStates(actuators=[state]))

    def wait_for(self, predicate: Callable[[], bool], label: str, timeout: float = 3.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        raise AssertionError(f'timed out waiting for {label}')

    def result(self, future: Any, timeout: float = 5.0) -> Any:
        self.wait_for(future.done, 'a reply', timeout)
        return future.result()

    def in_state(self, state: int) -> bool:
        return self.status is not None and self.status.state == state

    def ready(self) -> None:
        self.wait_for(lambda: self.in_state(HalStatus.READY), 'READY')
        for action in (self.translate, self.goto, self.recalibrate):
            assert action.wait_for_server(timeout_sec=3.0)
        for service in (self.estop, self.initialize):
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
        self.board.close()
        self.bus.pi.close()


@pytest.fixture
def harness() -> Iterator[Harness]:
    rclpy.init(args=_arguments())
    subject = Harness()
    try:
        yield subject
    finally:
        subject.close()
        rclpy.shutdown()


def _send(harness: Harness, client: ActionClient, goal: Any) -> Any:
    handle = harness.result(client.send_goal_async(goal))
    assert handle.accepted
    return harness.result(handle.get_result_async()).result


def test_the_robot_starts_where_the_operator_put_it(harness: Harness) -> None:
    """The starting pose is declared to the board before the HAL is ready."""
    harness.ready()
    harness.wait_for(lambda: bool(harness.states), 'a pose')
    state = harness.states[-1]
    assert (state.pose.x, state.pose.y) == pytest.approx(START[:2], abs=1e-3)
    assert state.correction_revision == 1 and state.valid


def test_a_translation_runs_on_the_board_under_its_caps(harness: Harness) -> None:
    """The board drives, once, under the lower of its profile and the HAL's caps."""
    harness.ready()
    goal = Translate.Goal()
    goal.distance = 0.15
    result = _send(harness, harness.translate, goal)
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
    assert list(harness.board.executed.values()) == [1]
    assert harness.board.table_pose.x == pytest.approx(START[0] - 0.15, abs=2e-3)


def test_a_goto_reaches_its_target_in_three_phases(harness: Harness) -> None:
    """Rotate towards the target, drive, rotate to the final heading."""
    harness.ready()
    goal = GoToPose.Goal()
    goal.target.x, goal.target.y, goal.target.theta = 0.8, 1.2, 0.0
    result = _send(harness, harness.goto, goal)
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
    pose = harness.board.table_pose
    assert (pose.x, pose.y, pose.theta) == pytest.approx((0.8, 1.2, 0.0), abs=3e-3)


def test_a_declared_pose_is_published_before_the_reply(harness: Harness) -> None:
    """The board's revision comes back, and the HAL publishes it before answering."""
    harness.ready()
    assert harness.status is not None
    request = InitializePose.Request()
    request.session_id = harness.status.session_id
    request.pose.x, request.pose.y, request.pose.theta = 1.0, 1.5, 0.0
    request.error_bound_x = request.error_bound_y = 0.02
    request.error_bound_theta = 0.05
    reply = harness.result(harness.initialize.call_async(request))
    assert reply.accepted, reply.detail
    assert reply.correction_revision == 2
    harness.wait_for(
        lambda: any(state.correction_revision == 2 and math.isclose(state.pose.x, 1.0,
                                                                    abs_tol=1e-3)
                    for state in harness.states),
        'the declared pose',
    )


def test_an_emergency_stop_stops_the_board_at_once(harness: Harness) -> None:
    """The withdrawn grant reaches the board, which stops and forgets the motion."""
    harness.ready()
    goal = Translate.Goal()
    goal.distance = -1.0
    handle = harness.result(harness.translate.send_goal_async(goal))
    assert handle.accepted
    harness.wait_for(lambda: harness.board.state == 'running', 'the board driving')
    time.sleep(0.2)
    harness.call_estop(True)
    result = harness.result(handle.get_result_async()).result
    assert result.outcome.code == MotionOutcome.ESTOPPED
    harness.wait_for(lambda: harness.board.state == 'stopped', 'the board stopped')
    assert harness.board.cause == 'revoked'


def test_docking_is_refused_until_the_catalogue_carries_it(harness: Harness) -> None:
    """Recalibrate has no frames in catalogue v0: the HAL rejects it before moving."""
    harness.ready()
    goal = Recalibrate.Goal()
    goal.wall = Recalibrate.Goal.WALL_WEST
    handle = harness.result(harness.recalibrate.send_goal_async(goal))
    assert not handle.accepted


def test_a_restarted_board_faults_the_hal_until_it_restarts(harness: Harness) -> None:
    """Rearming the emergency stop cannot bring back a correction the board forgot."""
    harness.ready()
    harness.board.reboot()
    harness.wait_for(lambda: harness.in_state(HalStatus.FAULT), 'FAULT')
    assert harness.status is not None and 'restarted' in harness.status.detail
    harness.call_estop(True)
    harness.call_estop(False)
    time.sleep(0.2)
    assert harness.in_state(HalStatus.FAULT)


def test_the_hal_does_not_start_without_its_board() -> None:
    """No answer to link_open: the HAL fails at startup instead of serving a dead robot."""
    rclpy.init(args=_arguments(**{'can.link_timeout': 0.3}))
    bus = LoopbackBus()
    try:
        with pytest.raises(LinkError, match='did not answer'):
            HalNode('hal_can', CanBackend(lambda settings, catalog: bus.pi))
    finally:
        rclpy.shutdown()
