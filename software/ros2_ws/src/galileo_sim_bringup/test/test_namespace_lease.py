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

"""Prove namespaced topics, frame IDs and owner-loss stopping in live Gazebo."""

import os
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import ContractProbe, run_hal_contract, wait_goal
from galileo_interfaces.action import Translate
from galileo_interfaces.msg import MotionOutcome
from galileo_interfaces.srv import MotionLease
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy


def generate_test_description() -> LaunchDescription:
    """Start an isolated robot through the supported namespace argument."""
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('galileo_sim_bringup'), 'launch', 'robot.launch.py',
        )),
        launch_arguments={'gui': 'false', 'namespace': 'isolation/robot'}.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestNamespaceAndLease(unittest.TestCase):
    """A lost owner stops the actual drive without needing action cancellation."""

    def test_owner_loss(self) -> None:
        config = load_project_config(*installed_config_paths())
        start = config.field.start_pose('yellow')
        rclpy.init()
        probe = ContractProbe(namespace='isolation/robot')
        commands = []
        probe.create_subscription(Twist, 'sim/cmd_vel', commands.append, 10)
        try:
            run_hal_contract(
                probe,
                {'x': start.x, 'y': start.y, 'theta': start.theta},
                {
                    'length_x': config.field.length_x,
                    'width_y': config.field.width_y,
                    'dock_offset': config.robot.dock_offset,
                    'trigger_reach': config.robot.docking['trigger_reach'],
                },
            )
            assert probe.localization is not None
            request = MotionLease.Request()
            request.operation = MotionLease.Request.ACQUIRE
            request.session_id = probe.localization.session_id
            request.duration = 0.8
            grant = wait_goal(probe, probe.lease.call_async(request))
            assert grant.accepted and grant.lease_id
            goal = Translate.Goal()
            goal.distance, goal.lease_id = 1.0, grant.lease_id
            handle = wait_goal(probe, probe.translate.send_goal_async(goal))
            assert handle.accepted
            intruder = Translate.Goal()
            intruder.distance = 0.1
            assert not wait_goal(
                probe, probe.translate.send_goal_async(intruder),
            ).accepted
            result = wait_goal(probe, handle.get_result_async(), timeout=3.0).result
            assert result.outcome.code == MotionOutcome.AUTHORITY_LOST, result.outcome
            # Drain the command subscription after the terminal result; delivery
            # on another DDS topic need not precede delivery of the action result.
            probe.wait_for(
                lambda: bool(commands)
                and commands[-1].linear.x == commands[-1].angular.z == 0.0,
                0.4, 'zero drive command after owner loss',
            )
            assert commands and any(abs(c.linear.x) > 0.0 for c in commands)
            assert commands[-1].linear.x == commands[-1].angular.z == 0.0
        finally:
            probe.destroy_node()
            rclpy.shutdown()
