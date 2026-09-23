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

"""Tests for the pure straight-line route planner."""

import math

from galileo_config.geometry import is_pose_within_field, Pose
from galileo_config.walls import Wall
from galileo_navigation import (
    plan_straight_route,
    plan_wall_departure,
    RouteConfig,
    validate_route_config,
)
import pytest


CONFIG = RouteConfig(
    departure_clearance=0.05,
    max_departure_length=0.25,
)


def test_a_short_leg_is_a_single_waypoint() -> None:
    """The route contains the requested terminal pose."""
    route = plan_straight_route(
        Pose(0.25, 0.25, 0.0),
        Pose(0.65, 0.25, 1.0),
    )

    assert route == [Pose(0.65, 0.25, 1.0)]


def test_a_long_straight_leg_has_no_artificial_stop() -> None:
    """One GoToPose reaches the target with continuous heading correction."""
    route = plan_straight_route(
        Pose(0.5, 1.0, 0.0),
        Pose(2.3, 1.0, math.pi),
    )

    assert route == [Pose(2.3, 1.0, math.pi)]


def test_a_diagonal_leg_preserves_the_requested_final_heading() -> None:
    route = plan_straight_route(
        Pose(0.2, 0.2, 0.0),
        Pose(1.2, 1.2, -1.0),
    )

    assert route == [Pose(1.2, 1.2, -1.0)]


def test_a_target_already_reached_becomes_a_final_heading() -> None:
    """Standing on the target still owes the requested orientation."""
    route = plan_straight_route(
        Pose(1.0, 1.0, 0.0),
        Pose(1.005, 1.0, 2.0),
    )

    assert route == [Pose(1.005, 1.0, 2.0)]


def test_a_route_inside_the_table_never_leaves_it() -> None:
    """The sole waypoint is the validated target inside the table."""
    start = Pose(0.2, 0.2, 0.0)
    target = Pose(2.8, 1.8, 0.0)
    route = plan_straight_route(start, target)

    for waypoint in route:
        assert is_pose_within_field(waypoint, 3.0, 2.0, 0.166)


def test_non_finite_endpoints_are_rejected() -> None:
    with pytest.raises(ValueError, match='must be finite'):
        plan_straight_route(
            Pose(math.nan, 0.0, 0.0),
            Pose(1.0, 1.0, 0.0),
        )


def test_an_unusable_route_configuration_is_rejected() -> None:
    validate_route_config(CONFIG)

    with pytest.raises(ValueError, match='must be positive'):
        validate_route_config(RouteConfig(0.0, 0.25))
    with pytest.raises(ValueError, match='departure clearance'):
        validate_route_config(RouteConfig(0.25, 0.25))


@pytest.mark.parametrize(
    'wall,start',
    [
        (Wall.WEST, Pose(0.125, 1.0, math.pi)),
        (Wall.EAST, Pose(2.875, 1.0, 0.0)),
        (Wall.SOUTH, Pose(1.0, 0.125, -math.pi / 2.0)),
        (Wall.NORTH, Pose(1.0, 1.875, math.pi / 2.0)),
    ],
)
def test_wall_departure_clears_all_four_edges(wall: Wall, start: Pose) -> None:
    radius = math.hypot(0.125, 0.11)
    distance = plan_wall_departure(start, int(wall), 3.0, 2.0, radius, CONFIG)

    assert distance is not None and -CONFIG.max_departure_length <= distance < 0.0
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
    assert plan_wall_departure(
        Pose(1.0, 0.125, math.pi / 2.0), int(Wall.SOUTH),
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
