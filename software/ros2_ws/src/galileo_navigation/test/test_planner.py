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

"""Tests for the pure wall-departure planner."""

import math

from galileo_config.geometry import is_pose_within_field, Pose
from galileo_config.walls import Wall
from galileo_navigation import (
    plan_wall_departure,
    RouteConfig,
    validate_route_config,
)
import pytest


CONFIG = RouteConfig(
    departure_clearance=0.05,
    max_departure_length=0.25,
)


def test_an_unusable_route_configuration_is_rejected() -> None:
    validate_route_config(CONFIG)

    with pytest.raises(ValueError, match='must be positive'):
        validate_route_config(RouteConfig(0.0, 0.25))
    with pytest.raises(ValueError, match='departure clearance'):
        validate_route_config(RouteConfig(0.25, 0.25))


@pytest.mark.parametrize(
    'wall,start,forward',
    [
        # Docked with the rear face (ADR-065): off the wall is forward.
        (Wall.WEST, Pose(0.125, 1.0, 0.0), True),
        (Wall.EAST, Pose(2.875, 1.0, math.pi), True),
        (Wall.SOUTH, Pose(1.0, 0.125, math.pi / 2.0), True),
        (Wall.NORTH, Pose(1.0, 1.875, -math.pi / 2.0), True),
        # Touched with the front: off the wall is backward.
        (Wall.WEST, Pose(0.125, 1.0, math.pi), False),
        (Wall.EAST, Pose(2.875, 1.0, 0.0), False),
        (Wall.SOUTH, Pose(1.0, 0.125, -math.pi / 2.0), False),
        (Wall.NORTH, Pose(1.0, 1.875, math.pi / 2.0), False),
    ],
)
def test_wall_departure_clears_all_four_edges(wall: Wall, start: Pose, forward: bool) -> None:
    radius = math.hypot(0.125, 0.11)
    distance = plan_wall_departure(start, int(wall), 3.0, 2.0, radius, CONFIG)

    assert distance is not None and CONFIG.max_departure_length >= abs(distance) > 0.0
    assert (distance > 0.0) is forward
    end = Pose(
        start.x + distance * math.cos(start.theta),
        start.y + distance * math.sin(start.theta),
        start.theta,
    )
    assert is_pose_within_field(
        end, 3.0, 2.0, radius + CONFIG.departure_clearance - 1e-9,
    )


def test_wall_departure_requires_current_contact_geometry() -> None:
    radius = math.hypot(0.125, 0.11)
    start = Pose(1.0, 0.125, -math.pi / 2.0)

    assert plan_wall_departure(start, -1, 3.0, 2.0, radius, CONFIG) is None
    assert plan_wall_departure(start, int(Wall.NORTH), 3.0, 2.0, radius, CONFIG) is None
    assert plan_wall_departure(
        Pose(1.0, 0.25, -math.pi / 2.0), int(Wall.SOUTH),
        3.0, 2.0, radius, CONFIG,
    ) is None
    # Along the wall, no straight move leaves it.
    assert plan_wall_departure(
        Pose(1.0, 0.125, 0.0), int(Wall.SOUTH),
        3.0, 2.0, radius, CONFIG,
    ) is None


def test_wall_departure_refuses_a_long_or_corner_scraping_retreat() -> None:
    radius = math.hypot(0.125, 0.11)
    assert plan_wall_departure(
        Pose(1.0, 0.125, -math.pi / 2.0), int(Wall.SOUTH),
        3.0, 2.0, radius, RouteConfig(0.05, 0.06),
    ) is None
    assert plan_wall_departure(
        Pose(0.125, 0.125, math.pi), int(Wall.WEST),
        3.0, 2.0, radius, CONFIG,
    ) is None
