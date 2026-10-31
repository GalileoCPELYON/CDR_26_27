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

"""Gazebo acceptance of perception: the robot stops short of an opponent, then goes on."""

import math
import os
from pathlib import Path
import sys
from typing import List, Optional, Tuple
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import NavigateTo
from galileo_interfaces.msg import MotionOutcome, Obstacles
from geometry_msgs.msg import Pose as PoseMessage, PoseArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import SimulationProbe, true_pose  # noqa: E402
import yaml  # type: ignore[import-untyped]  # noqa: E402


# Straight ahead of the yellow start, on the way to the target.
OPPONENT = (1.30, 1.00)
TARGET = (2.20, 1.00, 0.0)
# Well aside of the corridor the robot drives through.
ASIDE = (1.30, 1.65)
# The room perception must leave: most of its base distance, whatever the noise.
MIN_GAP = 0.05
ARRIVAL_TOLERANCE = 0.05


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point, robot at its yellow start."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={'gui': 'false', 'start_side': 'yellow'}.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _opponent_radius() -> float:
    path = Path(get_package_share_directory('galileo_sim_opponents'), 'config', 'opponents.yaml')
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    return float(document['/**/sim_opponents']['ros__parameters']['opponent']['radius'])


class PerceptionProbe(SimulationProbe):
    """Also place opponents, and keep what perception reports."""

    def __init__(self, *args: object) -> None:
        super().__init__(*args)
        self.obstacles: Optional[Obstacles] = None
        self.create_subscription(
            Obstacles, 'perception/obstacles', self._on_obstacles,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._opponents = self.create_publisher(
            PoseArray, 'sim/opponents',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def _on_obstacles(self, message: Obstacles) -> None:
        self.obstacles = message

    def place(self, *where: Tuple[float, float]) -> None:
        message = PoseArray()
        for x, y in where:
            pose = PoseMessage()
            pose.position.x, pose.position.y = x, y
            message.poses.append(pose)
        self._opponents.publish(message)

    def sees(self, x: float, y: float, within: float) -> bool:
        seen: List = list(self.obstacles.obstacles) if self.obstacles is not None else []
        return any(math.hypot(o.x - x, o.y - y) <= within for o in seen)


def _navigate(probe: PerceptionProbe, client: ActionClient) -> int:
    goal = NavigateTo.Goal()
    goal.target.x, goal.target.y, goal.target.theta = TARGET
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted
    result = wait_goal(probe, handle.get_result_async(), timeout=60.0).result
    return int(result.outcome.code)


def _gap(probe: PerceptionProbe, front: float, radius: float) -> float:
    """Return the true distance from the robot's front face to the opponent."""
    robot = true_pose(probe)
    centre = math.hypot(OPPONENT[0] - robot.x, OPPONENT[1] - robot.y)
    return centre - radius - front


def run_perception() -> None:
    config = load_project_config(*installed_config_paths())
    front = config.robot.bumper_offset
    radius = _opponent_radius()
    rclpy.init()
    probe = PerceptionProbe(config.field.start_pose('yellow'))
    try:
        navigate = ActionClient(probe, NavigateTo, 'navigation/navigate_to')
        assert navigate.wait_for_server(timeout_sec=40.0)
        probe.wait_for(lambda: probe.true_pose is not None, 10.0, 'the truth')

        probe.place(OPPONENT)
        probe.wait_for(
            lambda: probe.obstacles is not None and probe.obstacles.table_filtered
            and probe.sees(*OPPONENT, within=radius),
            10.0, 'the opponent among the obstacles',
        )

        # Driving at it: stopped short, and told why.
        code = _navigate(probe, navigate)
        assert code == MotionOutcome.PREEMPTED, code
        probe.wait_for(lambda: probe.true_speed < 0.01, 5.0, 'the robot at rest')
        first = _gap(probe, front, radius)
        assert first >= MIN_GAP, f'stopped {first:.3f} m from the opponent'

        # Trying again at once: admitted, then stopped again, no nearer to contact.
        code = _navigate(probe, navigate)
        assert code == MotionOutcome.PREEMPTED, code
        probe.wait_for(lambda: probe.true_speed < 0.01, 5.0, 'the robot at rest')
        second = _gap(probe, front, radius)
        assert second >= MIN_GAP, f'crept to {second:.3f} m from the opponent'

        # Once it has moved aside, the same route goes through.
        probe.place(ASIDE)
        probe.wait_for(
            lambda: probe.sees(*ASIDE, within=radius)
            and not probe.sees(*OPPONENT, within=radius),
            10.0, 'the opponent aside',
        )
        assert _navigate(probe, navigate) == MotionOutcome.SUCCEEDED
        robot = true_pose(probe)
        assert math.hypot(robot.x - TARGET[0], robot.y - TARGET[1]) <= ARRIVAL_TOLERANCE, robot
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestPerception(unittest.TestCase):
    """An opponent in the way, then out of it."""

    def test_the_robot_stops_short_of_an_opponent(self) -> None:
        run_perception()
