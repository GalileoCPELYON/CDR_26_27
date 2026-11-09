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
A HAL over the CAN backend, whatever answers on the other end of the bus.

Shared by the tests against the fake board (test_backend_ros.py) and against
the firmware compiled for the PC (test_firmware_vcan.py, ADR-051).
"""

from pathlib import Path
import threading
import time
from typing import Any, Callable, List, Optional

from galileo_hal_can.backend import CanBackend
from galileo_hal_core.hal_node import HalNode
from galileo_interfaces.action import GoToPose, Recalibrate, Translate
from galileo_interfaces.msg import ActuatorState, ActuatorStates, HalStatus, LocalizationState
from galileo_interfaces.srv import EmergencyStop, InitializePose
from rclpy.action import ActionClient
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'hal_can.yaml'
START = (0.5, 1.0, 0.0)
# The contract inputs the robot bringup will give; the link settings come from hal_can.yaml.
PARAMETERS = {
    'field.length_x': 3.0, 'field.width_y': 2.0,
    'robot.dock_offset': 0.1,
    'footprint.empty.x': [0.1, -0.1, -0.1, 0.1], 'footprint.empty.y': [0.17, 0.17, -0.17, -0.17],
    'footprint.loaded.x': [0.25, -0.1, -0.1, 0.25],
    'footprint.loaded.y': [0.17, 0.17, -0.17, -0.17],
    'load.vacuums': ['pump'],
    'carrying.linear_speed': 0.1, 'carrying.angular_speed': 1.0,
    'carrying.linear_acceleration': 0.4, 'carrying.angular_acceleration': 2.0,
    'start_pose.x': START[0], 'start_pose.y': START[1], 'start_pose.theta': START[2],
    'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01,
    'control.period': 0.02, 'control.feedback_period': 0.1, 'publication.period': 0.04,
    # Wider than the robot's: the HAL, the fake board and its bus share one
    # process on a loaded CI machine, and a late grant would stop the board as
    # it must. Expiry itself is tested against the board, in test_board.py.
    'safety.odom_stale_timeout': 0.5, 'command_timeout': 0.5,
    'timeout.rotate': 5.0, 'timeout.translate': 10.0,
    'timeout.go_to_pose': 10.0, 'timeout.recalibrate': 10.0,
    'docking.west.min': 0.3, 'docking.west.max': 1.7,
    # A quarry stack turned a quarter, its narrow face at x = 0.745 straight
    # ahead of the start (ADR-066).
    'robot.front_offset': 0.1,
    'landmarks.x': [0.8], 'landmarks.y': [1.0], 'landmarks.length': [0.32],
    'landmarks.width': [0.11], 'landmarks.yaw': [1.5707963267948966],
    'landmarks.tolerance': 0.007, 'landmarks.heading_window': 0.15,
}


def arguments(**overrides: Any) -> List[str]:
    arguments = ['test_backend_ros', '--ros-args', '--params-file', str(CONFIG)]
    for name, value in {**PARAMETERS, **overrides}.items():
        text = repr(value).replace("'", '"') if isinstance(value, list) else str(value)
        arguments += ['-p', f'{name}:={text}']
    return arguments


class Harness:
    """A HAL over the CAN backend and a client of its public interfaces."""

    def __init__(self, backend: CanBackend) -> None:
        self.backend = backend
        self.hal = HalNode('hal_can', backend)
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
        self._vacuums = list(self.hal.get_parameter('load.vacuums').value)
        self.client.create_timer(0.05, self._report_pumps)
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

    def _report_pumps(self) -> None:
        # Every pump the HAL watches is off: the robot carries nothing (ADR-047).
        states = []
        for name in self._vacuums:
            state = ActuatorState()
            state.name, state.value, state.moving = name, 0.0, False
            states.append(state)
        self._actuators.publish(ActuatorStates(actuators=states))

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
