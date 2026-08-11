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

"""Planar primitives shared by every layer; one definition, no ROS dependency."""

from __future__ import annotations

import math
from typing import Any


def normalize_angle(angle: float) -> float:
    """Return ``angle`` normalized to ``[-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(quaternion: Any) -> float:
    """Return the planar heading carried by any ROS quaternion message."""
    sine = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cosine = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sine, cosine)
