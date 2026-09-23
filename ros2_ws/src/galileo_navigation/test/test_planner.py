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

from galileo_config.geometry import is_pose_within_field, normalize_angle, Pose
from galileo_config.walls import Wall
from galileo_navigation import (
    plan_straight_route,
    plan_wall_departure,
    RouteConfig,
    validate_route_config,
)
import pytest


CONFIG = RouteConfig(
    max_segment_length=0.6,
    departure_clearance=0.05,
    max_departure_length=0.25,
)


def test_a_short_leg_is_a_single_waypoint() -> None:
    """Nothing is gained by splitting a leg shorter than one segment."""
    route = plan_straight_route(
        Pose(0.25, 0.25, 0.0),
        Pose(0.65, 0.25, 1.0),
        CONFIG,
    )

    assert route == [Pose(0.65, 0.25, 1.0)]


def test_a_long_leg_is_split_into_equal_segments() -> None:
    """Each waypoint re-aims the robot, bounding compounding heading error."""
    route = plan_straight_route(
        Pose(0.5, 1.0, 0.0),
        Pose(2.3, 1.0, math.pi),
        CONFIG,
    )

    assert len(route) == 3
    assert [round(waypoint.x, 6) for waypoint in route] == [1.1, 1.7, 2.3]
    assert all(waypoint.y == 1.0 for waypoint in route)
    for waypoint in route[:-1]:
        assert math.isclose(waypoint.theta, 0.0, abs_tol=1e-12)
    # Only the final waypoint carries the requested heading.
    assert math.isclose(route[-1].theta, math.pi)
    for waypoint in route:
        assert math.hypot(waypoint.x - 0.5, waypoint.y - 1.0) <= 1.8


def test_no_segment_ever_exceeds_the_configured_length() -> None:
    """The split is a bound, not an average."""
    for distance in (0.61, 1.19, 1.21, 2.4, 2.75):
        start = Pose(0.125, 0.5, 0.0)
        target = Pose(start.x + distance, 0.5, 0.0)
        route = plan_straight_route(start, target, CONFIG)
        previous = start
        for waypoint in route:
            assert math.hypot(
                waypoint.x - previous.x,
                waypoint.y - previous.y,
            ) <= CONFIG.max_segment_length + 1e-9
            previous = waypoint
        assert math.isclose(route[-1].x, target.x)


def test_intermediate_waypoints_point_along_the_travel(
) -> None:
    """A diagonal leg keeps the robot aimed where it is actually going."""
    route = plan_straight_route(
        Pose(0.2, 0.2, 0.0),
        Pose(1.2, 1.2, -1.0),
        CONFIG,
    )
    expected = math.atan2(1.0, 1.0)

    for waypoint in route[:-1]:
        assert math.isclose(
            normalize_angle(waypoint.theta - expected),
            0.0,
            abs_tol=1e-12,
        )
    assert math.isclose(route[-1].theta, -1.0)


def test_a_target_already_reached_becomes_a_final_heading() -> None:
    """Standing on the target still owes the requested orientation."""
    route = plan_straight_route(
        Pose(1.0, 1.0, 0.0),
        Pose(1.005, 1.0, 2.0),
        CONFIG,
    )

    assert route == [Pose(1.005, 1.0, 2.0)]


def test_a_route_inside_the_table_never_leaves_it() -> None:
    """Waypoints sit on the segment, so a valid target keeps them valid."""
    start = Pose(0.2, 0.2, 0.0)
    target = Pose(2.8, 1.8, 0.0)
    route = plan_straight_route(start, target, CONFIG)

    for waypoint in route:
        assert is_pose_within_field(waypoint, 3.0, 2.0, 0.166)


def test_non_finite_endpoints_are_rejected() -> None:
    with pytest.raises(ValueError, match='must be finite'):
        plan_straight_route(
            Pose(math.nan, 0.0, 0.0),
            Pose(1.0, 1.0, 0.0),
            CONFIG,
        )


def test_an_unusable_route_configuration_is_rejected() -> None:
    validate_route_config(CONFIG)

    with pytest.raises(ValueError, match='must be positive'):
        validate_route_config(RouteConfig(0.0, 0.05, 0.25))
    with pytest.raises(ValueError, match='departure clearance'):
        validate_route_config(RouteConfig(0.6, 0.25, 0.25))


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
        3.0, 2.0, radius, RouteConfig(0.6, 0.05, 0.06),
    ) is None
    assert plan_wall_departure(
        Pose(0.125, 0.125, math.pi), int(Wall.WEST),
        3.0, 2.0, radius, CONFIG,
    ) is None
