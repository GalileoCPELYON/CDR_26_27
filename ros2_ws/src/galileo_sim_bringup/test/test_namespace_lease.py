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
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import Translate
from galileo_interfaces.msg import LocalizationState, MotionOutcome
from galileo_interfaces.srv import MotionLease
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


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
        rclpy.init()
        node = Node('ownership_probe', namespace='isolation/robot')
        states, odometry, commands = [], [], []
        node.create_subscription(
            LocalizationState, 'localization/state', states.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        node.create_subscription(Odometry, 'odom', odometry.append, 10)
        node.create_subscription(Twist, 'sim/cmd_vel', commands.append, 10)
        lease = node.create_client(MotionLease, 'motion/lease')
        move = ActionClient(node, Translate, 'motion/translate')
        try:
            deadline = time.monotonic() + 20.0
            while time.monotonic() < deadline and not (states and odometry):
                rclpy.spin_once(node, timeout_sec=0.05)
            assert states and odometry
            assert odometry[-1].header.frame_id == 'isolation/robot/odom'
            assert odometry[-1].child_frame_id == 'isolation/robot/base_footprint'
            assert move.wait_for_server(timeout_sec=5.0)
            assert lease.wait_for_service(timeout_sec=5.0)
            request = MotionLease.Request()
            request.operation = MotionLease.Request.ACQUIRE
            request.session_id, request.duration = states[-1].session_id, 0.8
            grant = wait_goal(node, lease.call_async(request))
            assert grant.accepted and grant.lease_id
            goal = Translate.Goal()
            goal.distance, goal.lease_id = 1.0, grant.lease_id
            handle = wait_goal(node, move.send_goal_async(goal))
            assert handle.accepted
            intruder = Translate.Goal()
            intruder.distance = 0.1
            assert not wait_goal(node, move.send_goal_async(intruder)).accepted
            result = wait_goal(node, handle.get_result_async(), timeout=3.0).result
            assert result.outcome.code == MotionOutcome.AUTHORITY_LOST
            # Drain the command subscription after the terminal result; delivery
            # on another DDS topic need not precede delivery of the action result.
            deadline = time.monotonic() + 0.3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            assert commands and any(abs(c.linear.x) > 0.0 for c in commands)
            assert commands[-1].linear.x == commands[-1].angular.z == 0.0
        finally:
            move.destroy()
            node.destroy_node()
            rclpy.shutdown()
