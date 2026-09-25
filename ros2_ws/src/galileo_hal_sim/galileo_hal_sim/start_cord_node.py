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

"""Simulated start cord: the operator's hand on it, published as the HAL's."""

from __future__ import annotations

from typing import Any

from galileo_interfaces.msg import StartCord
from galileo_interfaces.srv import SimSetStartCord
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


# The contract promises at least 1 Hz, so that the age tells a live board
# from a silent one (ADR-029).
HEARTBEAT_PERIOD = 1.0


class SimStartCord(Node):
    """Hold the simulated cord; only the simulation's hands move it."""

    def __init__(self) -> None:
        super().__init__('sim_start_cord')
        # The team inserts the cord while preparing: a simulation starts there.
        self._state: int = StartCord.INSERTED
        self._publisher = self.create_publisher(
            StartCord, 'match_io/start_cord',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(SimSetStartCord, 'sim/start_cord', self._on_set)
        self.create_timer(
            HEARTBEAT_PERIOD, self._publish, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self._publish()

    def _on_set(self, request: Any, response: Any) -> Any:
        self._state = StartCord.INSERTED if request.inserted else StartCord.REMOVED
        self._publish()
        response.accepted = True
        response.detail = 'start cord inserted' if request.inserted else 'start cord pulled'
        self.get_logger().info(response.detail)
        return response

    def _publish(self) -> None:
        message = StartCord()
        message.stamp = self.get_clock().now().to_msg()
        message.state = self._state
        self._publisher.publish(message)


def main() -> None:
    """Serve the simulated start cord."""
    rclpy.init()
    node = SimStartCord()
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
