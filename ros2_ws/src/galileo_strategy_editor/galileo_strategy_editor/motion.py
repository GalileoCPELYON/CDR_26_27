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
from functools import lru_cache
import math
from typing import List, Optional, Tuple

from galileo_config.configuration import ProjectConfig
from galileo_config.field_map import Rectangle
from galileo_config.geometry import normalize_angle, Pose
from galileo_config.routes import NoRoute, plan_route


@dataclass(frozen=True)
class Roads:
    """The initial stones navigation drives around, as it sees them (ADR-041)."""

    obstacles: Tuple[Rectangle, ...]
    clearance: float
    length: float
    width: float

    @classmethod
    def of(cls, config: ProjectConfig) -> 'Roads':
        """Take the same stones, turning radius and table as navigation_parameters."""
        return cls(config.field.game_map.stone_groups, config.robot.footprint_radius,
                   config.field.length_x, config.field.width_y)

    def waypoints(self, start: Pose, target: Pose) -> List[Pose]:
        """Return the waypoints navigation would drive from ``start`` to ``target``."""
        return list(_waypoints(self, start, target))


# Every repaint and every timeline estimate asks again for the same legs.
@lru_cache(maxsize=1024)
def _waypoints(roads: Roads, start: Pose, target: Pose) -> Tuple[Pose, ...]:
    try:
        return tuple(plan_route(
            start, target, roads.obstacles, roads.clearance, roads.length, roads.width))
    except NoRoute:
        # Navigation would refuse the leg; the editor already reports the
        # place, so the straight line stands in for it.
        return (target,)


@dataclass(frozen=True)
class Motion:
    """Speed limits the timing estimate assumes, and the stones routes go around."""

    v_max: float
    w_max: float
    linear_accel: float
    angular_accel: float
    roads: Optional[Roads] = None


def ramp(distance: float, speed: float, accel: float) -> float:
    """Seconds to cover ``distance`` from rest to rest, trapezoidal profile."""
    distance = abs(distance)
    ramp_length = speed * speed / accel
    if distance >= ramp_length:
        return distance / speed + speed / accel
    return 2.0 * math.sqrt(distance / accel)


def leg_duration(start: Pose, target: Pose, motion: Motion) -> float:
    """Drive the route navigation plans: each waypoint is one GoToPose."""
    if motion.roads is None:
        return _go_to_pose(start, target, motion)
    total, here = 0.0, start
    for waypoint in motion.roads.waypoints(start, target):
        total, here = total + _go_to_pose(here, waypoint, motion), waypoint
    return total


def _go_to_pose(start: Pose, target: Pose, motion: Motion) -> float:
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
