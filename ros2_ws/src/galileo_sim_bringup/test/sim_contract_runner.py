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

"""Simulation-specific safety checks layered on the shared HAL contract."""

from __future__ import annotations

import math
import os
from pathlib import Path
import signal
import subprocess
import time
from typing import Optional

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config, ProjectConfig
from galileo_config.geometry import (
    compose_pose,
    inverse_pose,
    Pose,
    yaw_from_quaternion,
)
from galileo_hal_contract_tests import ContractProbe, run_hal_contract, wait_goal
from galileo_interfaces.action import Translate
from galileo_interfaces.msg import HalStatus, MotionOutcome
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
import yaml  # type: ignore[import-untyped]


# Thickness of the blocking obstacle along the robot heading, and the free
# travel deliberately left in front of the bumper so the robot starts moving
# before it makes contact.
OBSTACLE_THICKNESS_X = 0.08
OBSTACLE_CLEARANCE = 0.005
# Ramp-up, the free travel above, and both action round trips. Added to the
# configured stall window to bound how long a BLOCKED verdict may take.
BLOCKED_OVERHEAD_BUDGET = 0.6
# Straight run used to measure odometry error, long enough for the scale error
# to be measurable and short enough to stay clear of the borders.
DRIFT_PROBE_DISTANCE = 0.30
# Fraction of the modelled error the run must exhibit: loose enough to absorb
# contact settling, tight enough to fail if the error model is bypassed.
MIN_DETECTED_DRIFT_FRACTION = 0.5


class SimulationProbe(ContractProbe):
    """Add below-HAL observation for simulation-only safety and drift checks."""

    def __init__(self, configured_start: Pose) -> None:
        super().__init__()
        self.last_command: Optional[tuple[float, float]] = None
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


def _hal_parameter(*path: str) -> float:
    """Read a value the HAL is actually configured with."""
    config_path = Path(
        get_package_share_directory('galileo_hal_sim'),
        'config',
        'hal_sim.yaml',
    )
    with open(config_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    value = document['hal_sim']['ros__parameters']
    for key in path:
        value = value[key]
    return float(value)


def _believed_pose(probe: SimulationProbe) -> Pose:
    assert probe.pose is not None
    return Pose(*probe.pose)


def _travelled(start: Pose, end: Pose) -> float:
    return math.hypot(end.x - start.x, end.y - start.y)


def _spawn_obstacle(x: float, y: float) -> None:
    size = f'{OBSTACLE_THICKNESS_X} 0.35 0.20'
    obstacle = (
        '<sdf version="1.10"><model name="contract_obstacle"><static>true</static>'
        '<link name="link"><collision name="collision"><geometry><box>'
        f'<size>{size}</size></box></geometry></collision>'
        f'<visual name="visual"><geometry><box><size>{size}</size>'
        '</box></geometry></visual></link></model></sdf>'
    )
    subprocess.run(
        [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'table', '-string', obstacle,
            '-name', 'contract_obstacle', '-x', str(x), '-y', str(y),
            '-z', '0.10',
        ],
        check=True,
        capture_output=True,
        text=True,
        timeout=5.0,
    )


def _hal_process_id() -> int:
    """Find the single simulation HAL process in this Linux test container."""
    matches = []
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():
            continue
        try:
            command = (process / 'cmdline').read_bytes().replace(b'\0', b' ')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if b'/galileo_hal_sim/hal_sim ' in command:
            matches.append(int(process.name))
    assert len(matches) == 1, f'expected one simulation HAL process, got {matches}'
    return matches[0]


def _run_odometry_drift_check(probe: SimulationProbe) -> None:
    """Prove the public pose is an estimate that drifts, not the ground truth."""
    assert probe.true_pose is not None
    believed_start = _believed_pose(probe)
    true_start = probe.true_pose

    goal = Translate.Goal()
    goal.distance = DRIFT_PROBE_DISTANCE
    handle = wait_goal(probe, probe.translate.send_goal_async(goal))
    assert handle.accepted
    result = wait_goal(probe, handle.get_result_async(), timeout=11.0).result
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail

    assert probe.true_pose is not None
    believed_travel = _travelled(believed_start, _believed_pose(probe))
    true_travel = _travelled(true_start, probe.true_pose)
    # The robot closes the loop on its own estimate, so it stops once it
    # believes it has arrived. An over-reading wheel therefore leaves it short
    # of the real distance by the configured scale error.
    scale = _hal_parameter('odometry', 'distance_scale')
    expected_excess = believed_travel * (scale - 1.0) / scale
    required = MIN_DETECTED_DRIFT_FRACTION * expected_excess
    assert believed_travel - true_travel >= required, (
        f'public pose travelled {believed_travel:.4f}m against a true '
        f'{true_travel:.4f}m; the simulated odometry is not drifting'
    )


def _run_simulation_safety(probe: SimulationProbe, config: ProjectConfig) -> None:
    # Placed from ground truth, not from the drifting estimate: the obstacle is
    # a world mutation, so it must land in front of where the robot really is.
    true_pose = probe.true_pose
    assert true_pose is not None
    # Derived from the authoritative footprint so a mechanical update cannot
    # silently spawn the obstacle inside the robot or out of contact range.
    obstacle_distance = (
        config.robot.footprint['length_x'] / 2.0
        + OBSTACLE_THICKNESS_X / 2.0
        + OBSTACLE_CLEARANCE
    )
    obstacle_x = true_pose.x + obstacle_distance * math.cos(true_pose.theta)
    obstacle_y = true_pose.y + obstacle_distance * math.sin(true_pose.theta)
    _spawn_obstacle(obstacle_x, obstacle_y)
    # World mutation may briefly pause Gazebo. A correct HAL rejects goals
    # while odometry is stale, so wait for the observable READY state before
    # measuring the obstacle-response contract.
    probe.wait_for(
        lambda: probe.status is not None
        and probe.status.state == HalStatus.READY,
        2.0,
        'fresh odometry after obstacle insertion',
    )

    blocked_goal = Translate.Goal()
    blocked_goal.distance = 0.30
    blocked_handle = wait_goal(probe, probe.translate.send_goal_async(blocked_goal))
    assert blocked_handle.accepted
    blocked_started = time.monotonic()
    blocked_result = wait_goal(
        probe,
        blocked_handle.get_result_async(),
        timeout=4.0,
    ).result
    assert blocked_result.outcome.code == MotionOutcome.BLOCKED
    blocked_elapsed = time.monotonic() - blocked_started
    blocked_budget = (
        _hal_parameter('safety', 'stall_window') + BLOCKED_OVERHEAD_BUDGET
    )
    assert blocked_elapsed <= blocked_budget, (
        f'BLOCKED result took {blocked_elapsed:.3f}s '
        f'(limit: {blocked_budget:.3f}s)'
    )

    estop_goal = Translate.Goal()
    estop_goal.distance = 0.30
    estop_started_motion = time.monotonic()
    estop_handle = wait_goal(probe, probe.translate.send_goal_async(estop_goal))
    assert estop_handle.accepted
    probe.wait_for(
        lambda: probe.last_command is not None
        and probe.last_command[0] >= estop_started_motion
        and probe.last_command[1] > 0.0,
        1.0,
        'nonzero command before e-stop',
    )
    estop_started = time.monotonic()
    probe.call_estop(True)
    probe.wait_for(
        lambda: probe.last_command is not None
        and probe.last_command[0] >= estop_started
        and probe.last_command[1] == 0.0,
        0.2,
        'zero command after e-stop',
    )
    assert probe.last_command is not None
    assert probe.last_command[0] - estop_started <= 0.2
    estopped_result = wait_goal(
        probe,
        estop_handle.get_result_async(),
        timeout=2.0,
    ).result
    assert estopped_result.outcome.code == MotionOutcome.ESTOPPED
    probe.call_estop(False)

    # Kill the actual HAL while it is commanding motion. This runs last because
    # the action servers intentionally disappear; the independent watchdog and
    # bridge must remain alive long enough to prove the physical command stops.
    process_loss_goal = Translate.Goal()
    process_loss_goal.distance = 0.30
    motion_started = time.monotonic()
    process_loss_handle = wait_goal(
        probe,
        probe.translate.send_goal_async(process_loss_goal),
    )
    assert process_loss_handle.accepted
    probe.wait_for(
        lambda: probe.last_command is not None
        and probe.last_command[0] >= motion_started
        and probe.last_command[1] > 0.0,
        1.0,
        'nonzero command before HAL process loss',
    )
    process_loss_started = time.monotonic()
    os.kill(_hal_process_id(), signal.SIGKILL)
    probe.wait_for(
        lambda: probe.last_command is not None
        and probe.last_command[0] >= process_loss_started
        and probe.last_command[1] == 0.0,
        0.2,
        'watchdog stop after HAL process loss',
    )
    assert probe.last_command is not None
    assert probe.last_command[0] - process_loss_started <= 0.2


def run_simulation_contract(start_side: str) -> None:
    """Run backend-neutral and simulation-only acceptance checks."""
    config = load_project_config(*installed_config_paths())
    start = config.field.start_pose(start_side)

    rclpy.init()
    probe = SimulationProbe(start)
    try:
        run_hal_contract(
            probe,
            {'x': start.x, 'y': start.y, 'theta': start.theta},
        )
        probe.wait_for(
            lambda: probe.true_pose is not None,
            5.0,
            'simulator ground truth',
        )
        _run_odometry_drift_check(probe)
        _run_simulation_safety(probe, config)
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
