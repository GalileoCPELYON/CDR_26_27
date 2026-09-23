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

from galileo_config.geometry import is_finite_pose, is_pose_within_field, Pose
from galileo_config.walls import Wall


@dataclass(frozen=True)
class RouteConfig:
    """Shape of the routes the planner is allowed to produce."""

    max_segment_length: float
    departure_clearance: float
    max_departure_length: float


def validate_route_config(config: RouteConfig) -> None:
    """Reject a configuration that could not produce a finite route."""
    values = {
        'route.max_segment_length': config.max_segment_length,
        'route.departure_clearance': config.departure_clearance,
        'route.max_departure_length': config.max_departure_length,
    }
    invalid = [
        name
        for name, value in values.items()
        if not math.isfinite(value) or value <= 0.0
    ]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    if config.departure_clearance >= config.max_departure_length:
        raise ValueError('departure clearance must be shorter than its travel limit')


def plan_wall_departure(
    start: Pose,
    last_contact_wall: int,
    field_length: float,
    field_width: float,
    footprint_radius: float,
    config: RouteConfig,
) -> float | None:
    """
    Return a bounded reverse distance only when it clears the contacted wall.

    The remembered wall is a hint, never a latched state: the current pose must
    still be inside that wall's turning envelope. No rotation is attempted here.
    A missing safe straight retreat leaves admission to the HAL unchanged.
    """
    if is_pose_within_field(start, field_length, field_width, footprint_radius):
        return None
    if not is_pose_within_field(start, field_length, field_width, 0.0):
        return None
    try:
        wall = Wall(last_contact_wall)
    except ValueError:
        return None
    reverse_x = -math.cos(start.theta)
    reverse_y = -math.sin(start.theta)
    if wall is Wall.WEST:
        contact_is_close = start.x < footprint_radius
        away_from_contact = reverse_x
    elif wall is Wall.EAST:
        contact_is_close = start.x > field_length - footprint_radius
        away_from_contact = -reverse_x
    elif wall is Wall.SOUTH:
        contact_is_close = start.y < footprint_radius
        away_from_contact = reverse_y
    else:
        contact_is_close = start.y > field_width - footprint_radius
        away_from_contact = -reverse_y
    if not contact_is_close or away_from_contact <= 0.0:
        return None

    clearance = footprint_radius + config.departure_clearance
    required = 0.0
    for position, direction, upper in (
        (start.x, reverse_x, field_length),
        (start.y, reverse_y, field_width),
    ):
        if position < clearance and direction > 0.0:
            required = max(required, (clearance - position) / direction)
        elif position > upper - clearance and direction < 0.0:
            required = max(required, (position - (upper - clearance)) / -direction)
        elif position < footprint_radius or position > upper - footprint_radius:
            return None
    if required <= 0.0 or required > config.max_departure_length:
        return None
    end = Pose(start.x + required * reverse_x, start.y + required * reverse_y, start.theta)
    if not is_pose_within_field(end, field_length, field_width, clearance):
        return None
    return -required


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
