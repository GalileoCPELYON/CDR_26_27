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

"""Pure wall-departure planning; routes around the stones live in galileo_config.routes."""

from __future__ import annotations

from dataclasses import dataclass
import math

from galileo_config.geometry import is_pose_within_field, Pose
from galileo_config.walls import Wall


@dataclass(frozen=True)
class RouteConfig:
    """Shape of the routes the planner is allowed to produce."""

    departure_clearance: float
    max_departure_length: float


def validate_route_config(config: RouteConfig) -> None:
    """Reject a configuration that could not produce a finite route."""
    values = {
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
    Return a bounded straight distance only when it clears the contacted wall.

    Signed along the heading: the robot drives off the wall whichever way it
    faces it, forward after docking with its rear face (ADR-065), backward
    after touching it with its front. The remembered wall is a hint, never a
    latched state: the current pose must still be inside that wall's turning
    envelope. No rotation is attempted here. A missing safe straight
    departure leaves admission to the HAL unchanged.
    """
    if is_pose_within_field(start, field_length, field_width, footprint_radius):
        return None
    if not is_pose_within_field(start, field_length, field_width, 0.0):
        return None
    try:
        wall = Wall(last_contact_wall)
    except ValueError:
        return None
    # The wall's normal into the table, and whether it is close.
    if wall is Wall.WEST:
        contact_is_close, normal = start.x < footprint_radius, (1.0, 0.0)
    elif wall is Wall.EAST:
        contact_is_close, normal = start.x > field_length - footprint_radius, (-1.0, 0.0)
    elif wall is Wall.SOUTH:
        contact_is_close, normal = start.y < footprint_radius, (0.0, 1.0)
    else:
        contact_is_close, normal = start.y > field_width - footprint_radius, (0.0, -1.0)
    along = math.cos(start.theta) * normal[0] + math.sin(start.theta) * normal[1]
    if not contact_is_close or along == 0.0:
        return None
    sign = 1.0 if along > 0.0 else -1.0
    away_x = sign * math.cos(start.theta)
    away_y = sign * math.sin(start.theta)

    clearance = footprint_radius + config.departure_clearance
    required = 0.0
    for position, direction, upper in (
        (start.x, away_x, field_length),
        (start.y, away_y, field_width),
    ):
        if position < clearance and direction > 0.0:
            required = max(required, (clearance - position) / direction)
        elif position > upper - clearance and direction < 0.0:
            required = max(required, (position - (upper - clearance)) / -direction)
        elif position < footprint_radius or position > upper - footprint_radius:
            return None
    if required <= 0.0 or required > config.max_departure_length:
        return None
    end = Pose(start.x + required * away_x, start.y + required * away_y, start.theta)
    if not is_pose_within_field(end, field_length, field_width, clearance):
        return None
    return sign * required
