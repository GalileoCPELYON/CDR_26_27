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

"""Independent command watchdog below the simulation HAL."""

from __future__ import annotations

import math
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class CommandWatchdog(Node):
    """Forward fresh commands and continuously stop Gazebo when they expire."""

    def __init__(self) -> None:
        super().__init__('sim_command_watchdog')
        self.declare_parameter('command_timeout', 0.0)
        self.declare_parameter('check_period', 0.0)
        self._timeout = float(self.get_parameter('command_timeout').value)
        period = float(self.get_parameter('check_period').value)
        if self._timeout <= 0.0 or period <= 0.0:
            raise ValueError('watchdog timing must be loaded from hal_sim.yaml')
        # Start expired: until the HAL proves it is alive, the safe output is
        # zero, so the very first check already forces a stop.
        self._last_command = time.monotonic()
        self._expired = False
        self._last_command_nonzero = False

        raw_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        bridge_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._publisher = self.create_publisher(
            Twist,
            '/sim/cmd_vel',
            bridge_qos,
        )
        self.create_subscription(
            Twist,
            '/sim/cmd_vel_raw',
            self._on_command,
            raw_qos,
        )
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(
            period,
            self._check_command_age,
            clock=self._steady_clock,
        )
        self._publish_stop()

    def _on_command(self, message: Twist) -> None:
        if not all(
            math.isfinite(value)
            for value in (message.linear.x, message.angular.z)
        ):
            self.get_logger().error('Rejected non-finite private velocity command')
            self._publish_stop()
            self._expired = True
            return
        self._last_command = time.monotonic()
        self._last_command_nonzero = (
            abs(message.linear.x) + abs(message.angular.z) > 0.0
        )
        self._expired = False
        self._publisher.publish(message)

    def _check_command_age(self) -> None:
        age = time.monotonic() - self._last_command
        if age < self._timeout:
            return
        if not self._expired:
            self._expired = True
            if self._last_command_nonzero:
                self.get_logger().warning(
                    f'HAL command age {age:.3f}s exceeded '
                    f'{self._timeout:.3f}s; forcing simulated stop'
                )
            self._last_command_nonzero = False
        # Keep forcing zero for as long as the heartbeat is missing, and log
        # only the transition. A single stop is not enough: the Gazebo
        # differential drive integrates its last command forever, so one sample
        # lost while the bridge re-matches would leave the robot running.
        self._publish_stop()

    def _publish_stop(self) -> None:
        self._publisher.publish(Twist())

    def destroy_node(self) -> None:
        """Publish a final stop before releasing ROS entities."""
        if rclpy.ok(context=self.context):
            self._publish_stop()
        super().destroy_node()


def main() -> None:
    """Run the simulation command watchdog."""
    rclpy.init()
    node = CommandWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
