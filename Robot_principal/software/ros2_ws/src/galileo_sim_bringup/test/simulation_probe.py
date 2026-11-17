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

"""Simulation-only observation shared by the Gazebo acceptance runs."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import time
from typing import Dict, Iterable, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from galileo_config import ProjectConfig
from galileo_config.field_map import Rectangle
from galileo_config.geometry import (
    compose_pose,
    inverse_pose,
    Pose,
    yaw_from_quaternion,
)
from galileo_hal_contract_tests import ContractProbe, wait_goal
from galileo_interfaces.action import MoveActuator
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
import yaml  # type: ignore[import-untyped]


class SimulationProbe(ContractProbe):
    """Add below-HAL observation for simulation-only safety and drift checks."""

    def __init__(self, configured_start: Pose) -> None:
        super().__init__()
        self.last_command: Optional[Tuple[float, float]] = None
        self.record_drive = False
        self.drive_samples: list[Tuple[float, float, float]] = []
        self.true_pose: Optional[Pose] = None
        self.true_speed = math.inf
        self._configured_start = configured_start
        self._table_from_raw: Optional[Pose] = None
        command_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            Twist,
            '/sim/cmd_vel',
            self._on_command,
            command_qos,
        )
        self.create_subscription(
            Odometry,
            '/sim/odom_raw',
            self._on_truth,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def _on_command(self, message: Twist) -> None:
        magnitude = abs(message.linear.x) + abs(message.angular.z)
        self.last_command = (time.monotonic(), magnitude)
        if self.record_drive and self.true_pose is not None:
            self.drive_samples.append((
                self.true_pose.x, self.true_pose.y, float(message.linear.x),
            ))

    def _on_truth(self, message: Odometry) -> None:
        raw = Pose(
            x=float(message.pose.pose.position.x),
            y=float(message.pose.pose.position.y),
            theta=yaw_from_quaternion(message.pose.pose.orientation),
        )
        # The robot is spawned at the configured start, so the first sample
        # pins the odometry frame to table coordinates. Absolute spawn is
        # checked independently through Gazebo's world pose topic below.
        if self._table_from_raw is None:
            self._table_from_raw = compose_pose(
                self._configured_start,
                inverse_pose(raw),
            )
        self.true_pose = compose_pose(self._table_from_raw, raw)
        self.true_speed = (
            math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y)
            + abs(message.twist.twist.angular.z)
        )


def home_actuators(probe: ContractProbe, config: ProjectConfig) -> None:
    """
    Put every actuator at its initial position of robot.yaml, the pumps first.

    What the screen does before a match (galileo_hmi): the actuator board
    homes its lift on its first goal only, and until then the lift reads at
    the top of its stroke, so the match does not arm (ADR-069, ADR-070).
    Actuators move on the HAL's permission: it is awaited first.
    """
    probe.wait_for(
        lambda: probe.status is not None and probe.status.motion_permitted,
        40.0, 'a permission that lets the actuators move',
    )
    client = ActionClient(probe, MoveActuator, 'actuators/move')
    assert client.wait_for_server(timeout_sec=40.0), 'actuators/move'
    robot = config.robot
    pumps = robot.gripper.vacuums if robot.gripper is not None else ()
    for name in sorted(robot.actuators, key=lambda name: name not in pumps):
        goal = MoveActuator.Goal()
        goal.actuator, goal.position = name, robot.actuators[name].initial
        handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
        assert handle.accepted, name
        result = wait_goal(probe, handle.get_result_async(), timeout=15.0).result
        assert result.code in (MoveActuator.Result.REACHED, MoveActuator.Result.COMMANDED), (
            name, result.detail)


def _pose_info() -> list:
    """Read every model pose of the world directly from Gazebo transport."""
    completed = subprocess.run(
        [
            'gz', 'topic', '--echo', '--topic', '/world/table/pose/info',
            '--num', '1', '--json-output',
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=5.0,
    )
    # `--num 1` bounds the subscription, not the flush: on a topic published at
    # the physics rate, gz regularly emits a second message before shutting
    # down, and the two JSON documents arrive concatenated. Decoding the stream
    # as a single document turned that race into "Extra data" and failed the
    # acceptance on a healthy simulator. Every message carries the same world,
    # so the first one answers the question.
    stream = completed.stdout.lstrip()
    if not stream:
        raise AssertionError('gz topic returned no pose/info message')
    document, _ = json.JSONDecoder().raw_decode(stream)
    return list(document.get('pose', ()))


def gazebo_model_pose(model_name: str = 'galileo') -> Pose:
    """Read an absolute model pose directly from Gazebo transport."""
    model = next((item for item in _pose_info() if item.get('name') == model_name), None)
    if model is None:
        raise AssertionError(f'Gazebo model {model_name!r} is absent from pose/info')
    position = model.get('position', {})
    orientation = model.get('orientation', {})
    x = float(orientation.get('x', 0.0))
    y = float(orientation.get('y', 0.0))
    z = float(orientation.get('z', 0.0))
    w = float(orientation.get('w', 1.0))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return Pose(
        x=float(position.get('x', 0.0)),
        y=float(position.get('y', 0.0)),
        theta=yaw,
    )


def gazebo_positions(names: Iterable[str]) -> Dict[str, Tuple[float, float, float]]:
    """Read where the named models really are, centre height included."""
    wanted = set(names)
    found = {
        item['name']: tuple(
            float(item.get('position', {}).get(axis, 0.0)) for axis in ('x', 'y', 'z'))
        for item in _pose_info() if item.get('name') in wanted
    }
    missing = wanted - set(found)
    if missing:
        raise AssertionError(f'Gazebo models {sorted(missing)} are absent from pose/info')
    return found  # type: ignore[return-value]


def within(rectangle: Rectangle, x: float, y: float) -> bool:
    """Return whether a table point lies on an oriented rectangle."""
    dx, dy = x - rectangle.center[0], y - rectangle.center[1]
    c, s = math.cos(rectangle.yaw), math.sin(rectangle.yaw)
    return (abs(c * dx + s * dy) <= rectangle.size[0] / 2.0
            and abs(-s * dx + c * dy) <= rectangle.size[1] / 2.0)


def assert_gazebo_spawn(expected: Pose, tolerance: float = 0.005) -> None:
    """Fail when the physical model did not start at the configured table pose."""
    actual = gazebo_model_pose()
    assert math.hypot(actual.x - expected.x, actual.y - expected.y) <= tolerance, (
        f'Gazebo spawned at {actual}, expected {expected}'
    )
    assert abs(math.atan2(
        math.sin(actual.theta - expected.theta),
        math.cos(actual.theta - expected.theta),
    )) <= tolerance, f'Gazebo spawned at {actual}, expected {expected}'


# Launch arguments of the acceptances that must prove a correction removes real
# drift: a calibrated robot hardly drifts over their short routes (ADR-019).
ODOMETRY_STRESS = {'odometry_stress': 'true'}

# The executable of the HAL serving the contract, as /proc shows its command.
HAL_COMMAND = b'/galileo_hal_can/hal_can '


def distance_scale(stress: bool = False) -> float:
    """Return by how much the robot's odometry over-reads a distance."""
    # The casters are smaller than the firmware believes (ADR-054).
    path = Path(get_package_share_directory('galileo_sim_motors'), 'config', 'sensors.yaml')
    with open(path, encoding='utf-8') as stream:
        profile = yaml.safe_load(stream)['stress' if stress else 'calibrated']
    return 1.0 / float(profile['caster_scale'])


def stall_window(probe: SimulationProbe) -> float:
    """
    Return how long the running HAL's motions may stall before ending blocked.

    Asked of the HAL serving the contract: the motor board's own window,
    which galileo_hal_can read from it (motors_stall).
    """
    node, name = 'hal_can', 'board.stall_window'
    client = probe.create_client(GetParameters, f'{node}/get_parameters')
    try:
        assert client.wait_for_service(timeout_sec=5.0), f'{node} serves no parameters'
        response = wait_goal(
            probe, client.call_async(GetParameters.Request(names=[name])), timeout=5.0,
        )
    finally:
        probe.destroy_client(client)
    value = response.values[0]
    assert value.type == ParameterType.PARAMETER_DOUBLE, f'{node} has no {name}'
    return float(value.double_value)


def believed_pose(probe: SimulationProbe) -> Pose:
    """Return the public table pose the robot currently believes."""
    assert probe.pose is not None
    return Pose(*probe.pose)


def true_pose(probe: SimulationProbe) -> Pose:
    """Return the simulator ground truth, available to tests only."""
    assert probe.true_pose is not None
    return probe.true_pose


def travelled(start: Pose, end: Pose) -> float:
    """Return the straight-line distance between two table poses."""
    return math.hypot(end.x - start.x, end.y - start.y)
