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

"""How every HAL process runs its node."""

from __future__ import annotations

from typing import Callable

import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node


def spin(make_node: Callable[[], Node]) -> None:
    """Run a HAL node on a single, cheap executor thread until shutdown."""
    rclpy.init()
    node = make_node()
    # Actions are coroutines that yield at every control period, so
    # measurements, public pose, health, e-stop and cancellation interleave
    # with them in arrival order. A multi-threaded rclpy executor spent most of
    # the HAL's CPU waking its pool; this one leaves it to the backend.
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
