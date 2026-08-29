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

"""Pure route planning: a table pose becomes an ordered list of waypoints."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List

from galileo_config.geometry import is_finite_pose, Pose


@dataclass(frozen=True)
class RouteConfig:
    """Shape of the routes the planner is allowed to produce."""

    max_segment_length: float
    arrival_tolerance: float


def validate_route_config(config: RouteConfig) -> None:
    """Reject a configuration that could not produce a finite route."""
    values = {
        'route.max_segment_length': config.max_segment_length,
        'route.arrival_tolerance': config.arrival_tolerance,
    }
    invalid = [
        name
        for name, value in values.items()
        if not math.isfinite(value) or value <= 0.0
    ]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    if config.arrival_tolerance >= config.max_segment_length:
        raise ValueError(
            'route.arrival_tolerance must stay below '
            'route.max_segment_length'
        )


def plan_straight_route(
    start: Pose,
    target: Pose,
    config: RouteConfig,
) -> List[Pose]:
    """Return the waypoints leading from ``start`` to ``target``."""
    # The straight line is the whole plan for now: the table is empty until
    # galileo_perception exists, and a planner that invents detours nobody can
    # yet observe would be untestable. What the split buys today is real: each
    # waypoint re-aims the robot, so heading error stops compounding over the
    # whole leg.
    if not is_finite_pose(start) or not is_finite_pose(target):
        raise ValueError('route endpoints must be finite')
    dx = target.x - start.x
    dy = target.y - start.y
    distance = math.hypot(dx, dy)
    if distance <= config.arrival_tolerance:
        # Already standing there: the route is the final heading alone.
        return [target]
    segments = max(1, math.ceil(distance / config.max_segment_length))
    heading = math.atan2(dy, dx)
    route = [
        Pose(
            x=start.x + dx * index / segments,
            y=start.y + dy * index / segments,
            theta=heading,
        )
        for index in range(1, segments)
    ]
    route.append(target)
    return route
