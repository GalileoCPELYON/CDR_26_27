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

"""Gazebo acceptance of the Graal lift: the Graal ends on the pawls, the robot in the room."""

import math
import os
from pathlib import Path
import sys
import time
from typing import Optional
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_config.configuration import ProjectConfig
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import NavigateTo, RunSequence
from galileo_interfaces.msg import ActuatorStates, MatchState
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import gazebo_model_pose, gazebo_positions, SimulationProbe  # noqa: E402


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the walls theme and the Graal."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'walls', 'grail': 'true',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def assert_grail_on_the_roof(config: ProjectConfig) -> None:
    """Check on Gazebo's truth the Graal resting on the pawls, the robot in the room."""
    lift, grail = config.robot.grail_lift, config.robot.grail
    assert lift is not None and grail is not None
    zone = config.field.start_zone('yellow')
    time.sleep(1.0)
    settled = gazebo_positions(['grail'])['grail']
    time.sleep(1.0)
    resting = gazebo_positions(['grail'])['grail']
    robot = gazebo_model_pose()
    assert abs(resting[2] - settled[2]) < 0.002, (settled, resting, robot)
    assert abs(resting[2] - lift.pawl_z) < 0.005, (resting, lift.pawl_z, robot)
    # On the robot, in its bay: the Graal is where the bay is.
    along = -config.robot.rear_reach + lift.bay_depth / 2.0
    bay_x = robot.x + along * math.cos(robot.theta)
    bay_y = robot.y + along * math.sin(robot.theta)
    offset = math.hypot(resting[0] - bay_x, resting[1] - bay_y)
    assert offset < lift.bay_half_width - grail.side / 2.0 + 0.005, (offset, resting, robot)
    # The robot wholly in the throne room (theme E.3), the Graal with it.
    corners = config.robot.footprint_corners(robot)
    assert all(zone.contains(x, y) for x, y in corners), (robot, corners)
    assert zone.contains(resting[0], resting[1]), resting


def run_grail() -> None:
    config = load_project_config(*installed_config_paths())
    lift = config.robot.grail_lift
    assert lift is not None
    actuator = config.robot.actuators[lift.actuator]
    rclpy.init()
    probe = SimulationProbe(config.field.start_pose('yellow'))
    match: list[Optional[MatchState]] = [None]
    probe.create_subscription(
        MatchState, 'match/state', lambda message: match.__setitem__(0, message),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    states: list[Optional[ActuatorStates]] = [None]
    probe.create_subscription(
        ActuatorStates, 'actuators/state', lambda message: states.__setitem__(0, message),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
    )

    def lift_value() -> Optional[float]:
        message = states[0]
        state = next((s for s in message.actuators if s.name == lift.actuator), None) \
            if message else None
        return None if state is None else state.value

    try:
        assert ActionClient(probe, NavigateTo, 'navigation/navigate_to').wait_for_server(
            timeout_sec=40.0)
        sequences = ActionClient(probe, RunSequence, 'strategy/run_sequence')
        assert sequences.wait_for_server(timeout_sec=10.0)
        probe.wait_for(
            lambda: probe.status is not None and probe.status.motion_permitted
            and match[0] is not None and not match[0].arm_blockers,
            40.0, 'an armable match whose permission lets things move',
        )
        expected = config.field.grail_pose('yellow')
        before = gazebo_positions(['grail'])['grail']
        assert math.hypot(before[0] - expected.x, before[1] - expected.y) < 0.005, before
        assert abs(before[2]) < 0.005, before

        goal = RunSequence.Goal()
        goal.sequence = 'GrailToRoof'
        handle = wait_goal(probe, sequences.send_goal_async(goal), timeout=5.0)
        played = wait_goal(probe, handle.get_result_async(), timeout=120.0).result
        assert played.code == RunSequence.Result.SUCCEEDED, played.detail

        # The lift came back down: the pallet rests on the pawls, not on it.
        probe.wait_for(
            lambda: lift_value() is not None
            and abs(lift_value() - actuator.positions['down']) <= actuator.tolerance,
            5.0, 'the lift back down',
        )
        assert_grail_on_the_roof(config)
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestGrail(unittest.TestCase):
    """Set the Graal on the roof with the lift of robot.yaml (ADR-060)."""

    def test_the_grail_ends_on_the_pawls_free_of_the_lift(self) -> None:
        run_grail()
