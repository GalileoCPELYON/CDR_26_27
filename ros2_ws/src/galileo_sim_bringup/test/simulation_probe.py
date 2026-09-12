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

import math
from pathlib import Path
import time
from typing import Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from galileo_config.geometry import (
    compose_pose,
    inverse_pose,
    Pose,
    yaw_from_quaternion,
)
from galileo_hal_contract_tests import ContractProbe
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
import yaml  # type: ignore[import-untyped]


class SimulationProbe(ContractProbe):
    """Add below-HAL observation for simulation-only safety and drift checks."""

    def __init__(self, configured_start: Pose) -> None:
        super().__init__()
        self.last_command: Optional[Tuple[float, float]] = None
        self.true_pose: Optional[Pose] = None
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

    def _on_truth(self, message: Odometry) -> None:
        raw = Pose(
            x=float(message.pose.pose.position.x),
            y=float(message.pose.pose.position.y),
            theta=yaw_from_quaternion(message.pose.pose.orientation),
        )
        # The robot is spawned at the configured start, so the first sample
        # pins the simulator frame to table coordinates whatever origin Gazebo
        # reports. Checks compare distances, so a constant offset here cancels.
        if self._table_from_raw is None:
            self._table_from_raw = compose_pose(
                self._configured_start,
                inverse_pose(raw),
            )
        self.true_pose = compose_pose(self._table_from_raw, raw)


def hal_parameter(*path: str) -> float:
    """Read a value the HAL is actually configured with."""
    config_path = Path(
        get_package_share_directory('galileo_hal_sim'),
        'config',
        'hal_sim.yaml',
    )
    with open(config_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    value = document['/**/hal_sim']['ros__parameters']
    for key in path:
        value = value[key]
    return float(value)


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
