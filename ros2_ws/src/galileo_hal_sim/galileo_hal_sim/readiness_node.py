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

"""One-shot startup check for a ready HAL backend."""

from __future__ import annotations

import math
import time
from typing import Optional

from galileo_interfaces.msg import HalStatus
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class HalReadinessCheck(Node):
    """Exit successfully on READY and fail after a bounded startup window."""

    def __init__(self) -> None:
        super().__init__('hal_readiness_check')
        descriptor = ParameterDescriptor(read_only=True)
        self.declare_parameter('timeout', 10.0, descriptor)
        self.timeout = float(self.get_parameter('timeout').value)
        if not math.isfinite(self.timeout) or self.timeout <= 0.0:
            raise ValueError('timeout must be finite and positive')
        self.status: Optional[HalStatus] = None
        self.create_subscription(
            HalStatus,
            'hal/status',
            self._on_status,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

    def _on_status(self, message: HalStatus) -> None:
        self.status = message


def main(args: Optional[list[str]] = None) -> int:
    """Return nonzero when the HAL never reaches READY."""
    rclpy.init(args=args)
    node = HalReadinessCheck()
    deadline = time.monotonic() + node.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.status is not None and node.status.state == HalStatus.READY:
                node.get_logger().info('HAL reached READY')
                return 0
        detail = node.status.detail if node.status is not None else 'no HAL status received'
        node.get_logger().error(f'HAL startup timed out: {detail}')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
