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
The firmware in a Gazebo that runs at half real time (ADR-054).

The board counts its right to drive and stamps its estimate in simulated
time, the Pi renews and judges freshness on its steady clock. Slower than real
time, a renewal reaches the board sooner in its own time, never later: motions
still succeed, nothing reads stale, and once the HAL is gone the board still
stops on its own.
"""

import math
import os
from pathlib import Path
import signal
import sys
import time
from typing import List, Tuple
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import GoToPose, Translate
from galileo_interfaces.msg import HalStatus, MotionOutcome
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import SimulationProbe, travelled, true_pose  # noqa: E402


REAL_TIME_FACTOR = 0.5
# What the factor measured over a few seconds may read: Gazebo holds it as a
# ceiling, a loaded machine only lowers it.
MEASURED_FACTOR_CEILING = 0.6
# Where the robot really ends against its target: its tolerance plus the
# calibrated odometry's error over one short motion.
ARRIVAL = 0.03


def generate_test_description() -> LaunchDescription:
    """Launch the firmware path, half as fast as real time, the HAL killable."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false',
            'hal': 'firmware',
            'hal_critical': 'false',
            'real_time_factor': str(REAL_TIME_FACTOR),
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class SlowProbe(SimulationProbe):
    """Also record the simulated clock against the steady one, and every HAL state."""

    def __init__(self, start) -> None:
        super().__init__(start)
        self.clock: List[Tuple[float, float]] = []
        self.states: List[int] = []
        self.create_subscription(
            Clock, '/clock',
            lambda message: self.clock.append((
                time.monotonic(), message.clock.sec + message.clock.nanosec * 1e-9)),
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def _on_status(self, message: HalStatus) -> None:
        super()._on_status(message)
        self.states.append(message.state)


def _hal_process_id() -> int:
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():
            continue
        try:
            command = (process / 'cmdline').read_bytes().replace(b'\0', b' ')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if b'/galileo_hal_can/hal_can ' in command:
            return int(process.name)
    raise AssertionError('no galileo_hal_can process')


def run_slow_simulation() -> None:
    config = load_project_config(*installed_config_paths())
    start = config.field.start_pose('yellow')
    rclpy.init()
    probe = SlowProbe(start)
    try:
        assert probe.goto.wait_for_server(timeout_sec=40.0)
        probe.wait_for(
            lambda: probe.status is not None and probe.status.state == HalStatus.READY
            and probe.true_pose is not None,
            20.0, 'a READY HAL and the truth',
        )
        probe.clock.clear()
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.05)
        (wall0, sim0), (wall1, sim1) = probe.clock[0], probe.clock[-1]
        factor = (sim1 - sim0) / (wall1 - wall0)
        assert 0.0 < factor <= MEASURED_FACTOR_CEILING, f'real time factor {factor:.2f}'

        goal = GoToPose.Goal()
        goal.target.x, goal.target.y, goal.target.theta = start.x + 0.4, start.y + 0.2, 0.5
        handle = wait_goal(probe, probe.goto.send_goal_async(goal), timeout=5.0)
        assert handle.accepted
        result = wait_goal(probe, handle.get_result_async(), timeout=60.0).result
        assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
        probe.wait_for(lambda: probe.true_speed <= 0.01, 5.0, 'the robot at rest')
        reached = true_pose(probe)
        assert math.hypot(reached.x - goal.target.x, reached.y - goal.target.y) <= ARRIVAL, (
            reached)
        assert HalStatus.FAULT not in probe.states, 'the HAL faulted under a slow simulation'

        # The HAL disappears mid-motion: the board stops on its own, its right
        # to drive counted in simulated time.
        translate = Translate.Goal()
        translate.distance = 0.5
        handle = wait_goal(probe, probe.translate.send_goal_async(translate), timeout=5.0)
        assert handle.accepted
        before = true_pose(probe)
        probe.wait_for(
            lambda: probe.true_pose is not None and travelled(before, probe.true_pose) >= 0.05,
            10.0, 'the robot driving',
        )
        os.kill(_hal_process_id(), signal.SIGKILL)
        killed = time.monotonic()
        probe.wait_for(lambda: probe.true_speed <= 0.01, 3.0, 'the board stopping alone')
        assert time.monotonic() - killed <= 2.0
        assert travelled(before, true_pose(probe)) < translate.distance - 0.1
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestFirmwareSlowSimulation(unittest.TestCase):
    """Drive the firmware in Gazebo at half real time."""

    def test_motions_and_expiry_hold_below_real_time(self) -> None:
        run_slow_simulation()
