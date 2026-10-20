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

from galileo_interfaces.msg import DriveCommand
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class CommandWatchdog(Node):
    """Forward fresh commands and continuously stop Gazebo when they expire."""

    def __init__(self) -> None:
        super().__init__('sim_command_watchdog')
        read_only = ParameterDescriptor(
            read_only=True,
            description='Loaded at startup; restart the node to apply a new value.',
        )
        self.declare_parameter('command_timeout', 0.0, read_only)
        self.declare_parameter('check_period', 0.0, read_only)
        self._timeout = float(self.get_parameter('command_timeout').value)
        period = float(self.get_parameter('check_period').value)
        if not all(math.isfinite(v) and v > 0.0 for v in (self._timeout, period)):
            raise ValueError('watchdog timing must be loaded from hal_sim.yaml')
        if period >= self._timeout:
            raise ValueError('check_period must be shorter than command_timeout')
        # Already due: until the HAL proves it is alive, the output stays zero.
        self._deadline = time.monotonic()
        self._expired = True
        self._last_command_nonzero = False
        self._session = ''
        self._sequence = -1
        self._retired_sessions: set[str] = set()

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
            'sim/cmd_vel',
            bridge_qos,
        )
        self.create_subscription(
            DriveCommand,
            'sim/cmd_vel_raw',
            self._on_command,
            raw_qos,
        )
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(
            period,
            self._stop_when_expired,
            clock=self._steady_clock,
        )
        self._publish_stop()

    def _on_command(self, message: DriveCommand) -> None:
        now = time.monotonic()
        if not all(math.isfinite(value) for value in (
            message.linear, message.angular, message.valid_until,
        )) or not message.session_id:
            self._deadline = now
            self._publish_stop()
            return
        if message.session_id in self._retired_sessions:
            return
        if message.session_id != self._session:
            # New publishers establish their session with zero. A delayed
            # command from an old HAL can never restart the drive.
            if self._session and (message.linear != 0.0 or message.angular != 0.0):
                self._publish_stop()
                return
            if self._session:
                self._retired_sessions.add(self._session)
            self._session = message.session_id
            self._sequence = -1
        if message.sequence <= self._sequence:
            return
        self._sequence = message.sequence
        self._deadline = min(message.valid_until, now + self._timeout)
        if self._deadline <= now:
            self._publish_stop()
            return
        output = Twist()
        output.linear.x = message.linear
        output.angular.z = message.angular
        self._last_command_nonzero = abs(message.linear) + abs(message.angular) > 0.0
        self._expired = False
        self._publisher.publish(output)

    def _stop_when_expired(self) -> None:
        # Zero is republished on every tick, not once: the Gazebo differential
        # drive integrates its last command forever, so a single stop lost while
        # the bridge re-matches would leave the robot running.
        if time.monotonic() < self._deadline:
            return
        # The stop leaves before the warning: rclpy reads the caller's source
        # to log, which cost 40 to 70 ms on the CI runner on a first call.
        self._publish_stop()
        if not self._expired:
            self._expired = True
            if self._last_command_nonzero:
                self.get_logger().warning(
                    'HAL command heartbeat stopped for more than '
                    f'{self._timeout:.3f}s; forcing simulated stop'
                )
            self._last_command_nonzero = False

    def _publish_stop(self) -> None:
        self._publisher.publish(Twist())

    def destroy_node(self) -> None:
        """Publish a final stop before releasing ROS entities."""
        if rclpy.ok(context=self.context):
            try:
                self._publish_stop()
            except Exception:
                if rclpy.ok(context=self.context):
                    raise
        super().destroy_node()


def main() -> None:
    """Run the simulation command watchdog."""
    rclpy.init()
    node = CommandWatchdog()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
