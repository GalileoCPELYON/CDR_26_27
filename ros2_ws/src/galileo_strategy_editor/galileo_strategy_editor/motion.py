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

"""Time the robot needs to move: the optimistic model the timeline uses."""

from __future__ import annotations

from dataclasses import dataclass
import math

from galileo_config.geometry import normalize_angle, Pose


@dataclass(frozen=True)
class Motion:
    """Speed limits the timing estimate assumes."""

    v_max: float
    w_max: float
    linear_accel: float
    angular_accel: float


def ramp(distance: float, speed: float, accel: float) -> float:
    """Seconds to cover ``distance`` from rest to rest, trapezoidal profile."""
    distance = abs(distance)
    ramp_length = speed * speed / accel
    if distance >= ramp_length:
        return distance / speed + speed / accel
    return 2.0 * math.sqrt(distance / accel)


def leg_duration(start: Pose, target: Pose, motion: Motion) -> float:
    """Turn to face, drive straight, turn to the final heading (ADR-004)."""
    distance = math.hypot(target.x - start.x, target.y - start.y)
    if distance < 1e-6:
        return ramp(normalize_angle(target.theta - start.theta),
                    motion.w_max, motion.angular_accel)
    heading = math.atan2(target.y - start.y, target.x - start.x)
    return (
        ramp(normalize_angle(heading - start.theta), motion.w_max, motion.angular_accel)
        + ramp(distance, motion.v_max, motion.linear_accel)
        + ramp(normalize_angle(target.theta - heading), motion.w_max, motion.angular_accel)
    )
