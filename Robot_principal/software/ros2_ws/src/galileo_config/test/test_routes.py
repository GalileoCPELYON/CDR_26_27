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

"""Routes around the initial stones: straight when clear, around the quarries otherwise."""

import math
from typing import Sequence

from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import (
    Circle,
    Obstacle,
    point_distance,
    Rectangle,
    segment_distance,
)
from galileo_config.geometry import is_pose_within_field, Pose
from galileo_config.routes import NoRoute, plan_route
import pytest


RADIUS = math.hypot(0.125, 0.11)
# Half the robot's width and navigation's margin: what a translation sweeps.
PASSING = 0.13


def test_a_short_leg_is_a_single_waypoint() -> None:
    """The route contains the requested terminal pose."""
    route = plan_route(
        Pose(0.25, 0.25, 0.0),
        Pose(0.65, 0.25, 1.0),
        [], RADIUS, PASSING, 3.0, 2.0,
    )

    assert route == [Pose(0.65, 0.25, 1.0)]


def test_a_long_straight_leg_has_no_artificial_stop() -> None:
    """One GoToPose reaches the target with continuous heading correction."""
    route = plan_route(
        Pose(0.5, 1.0, 0.0),
        Pose(2.3, 1.0, math.pi),
        [], RADIUS, PASSING, 3.0, 2.0,
    )

    assert route == [Pose(2.3, 1.0, math.pi)]


def test_a_diagonal_leg_preserves_the_requested_final_heading() -> None:
    route = plan_route(
        Pose(0.2, 0.2, 0.0),
        Pose(1.2, 1.2, -1.0),
        [], RADIUS, PASSING, 3.0, 2.0,
    )

    assert route == [Pose(1.2, 1.2, -1.0)]


def test_a_target_already_reached_becomes_a_final_heading() -> None:
    """Standing on the target still owes the requested orientation."""
    route = plan_route(
        Pose(1.0, 1.0, 0.0),
        Pose(1.005, 1.0, 2.0),
        [], RADIUS, PASSING, 3.0, 2.0,
    )

    assert route == [Pose(1.005, 1.0, 2.0)]


def test_a_route_inside_the_table_never_leaves_it() -> None:
    """The sole waypoint is the validated target inside the table."""
    start = Pose(0.2, 0.2, 0.0)
    target = Pose(2.8, 1.8, 0.0)
    route = plan_route(start, target, [], RADIUS, PASSING, 3.0, 2.0)

    for waypoint in route:
        assert is_pose_within_field(waypoint, 3.0, 2.0, 0.166)


def test_non_finite_endpoints_are_rejected() -> None:
    with pytest.raises(ValueError, match='must be finite'):
        plan_route(
            Pose(math.nan, 0.0, 0.0),
            Pose(1.0, 1.0, 0.0),
            [], RADIUS, PASSING, 3.0, 2.0,
        )


def _stones() -> list[Rectangle]:
    return list(load_project_config(*installed_config_paths()).field.game_map.stone_groups)


def _assert_clear(start: Pose, route: list[Pose], stones: Sequence[Obstacle]) -> None:
    for a, b in zip([start, *route], route):
        for stone in stones:
            assert segment_distance(stone, (a.x, a.y), (b.x, b.y)) >= PASSING - 1e-9
            assert point_distance(stone, (b.x, b.y)) >= RADIUS - 1e-9
        assert is_pose_within_field(b, 3.0, 2.0, RADIUS)


def test_a_clear_leg_stays_one_straight_waypoint() -> None:
    start, target = Pose(0.25, 1.0, 0.0), Pose(2.75, 1.0, 0.0)
    assert plan_route(start, target, _stones(), RADIUS, PASSING, 3.0, 2.0) == [target]


def test_a_leg_through_a_quarry_goes_around_it() -> None:
    stones = _stones()
    # Straight, this crosses the south centre quarry at x = 1.5.
    start, target = Pose(0.25, 1.0, 0.0), Pose(2.70, 0.40, 0.0)
    route = plan_route(start, target, stones, RADIUS, PASSING, 3.0, 2.0)
    assert len(route) > 1 and route[-1] == target
    _assert_clear(start, route, stones)
    # Each corner already faces the next leg: no turn on arrival.
    for corner, following in zip(route, route[1:]):
        assert corner.theta == pytest.approx(
            math.atan2(following.y - corner.y, following.x - corner.x))
    straight = math.dist((start.x, start.y), (target.x, target.y))
    length = sum(math.dist((a.x, a.y), (b.x, b.y)) for a, b in zip([start, *route], route))
    assert length < 1.2 * straight


def test_a_target_the_robot_could_not_turn_at_is_refused() -> None:
    with pytest.raises(NoRoute, match='from stones'):
        plan_route(Pose(1.0, 1.0, 0.0), Pose(1.35, 0.5, 0.0), _stones(), RADIUS, PASSING, 3.0, 2.0)


def test_a_robot_too_close_may_leave_but_not_get_closer() -> None:
    stone = Rectangle((1.5, 1.0), (0.33, 0.11), math.pi / 2.0)
    near = Pose(1.32, 1.0, math.pi)
    assert plan_route(near, Pose(0.8, 1.0, 0.0), [stone], RADIUS, PASSING, 3.0, 2.0) == [
        Pose(0.8, 1.0, 0.0)]
    # Sliding along the stones would bring it closer: it goes around instead.
    route = plan_route(near, Pose(1.40, 1.6, 0.0), [stone], RADIUS, PASSING, 3.0, 2.0)
    assert len(route) > 1


def test_an_enclosed_target_has_no_route() -> None:
    walls = [Rectangle((1.0, 1.0 + dy), (0.8, 0.05), 0.0) for dy in (-0.45, 0.45)] + [
        Rectangle((1.0 + dx, 1.0), (0.05, 0.95), 0.0) for dx in (-0.4, 0.4)]
    with pytest.raises(NoRoute, match='no route'):
        plan_route(Pose(2.5, 1.0, 0.0), Pose(1.0, 1.0, 0.0), walls, RADIUS, PASSING, 3.0, 2.0)


def test_the_robot_passes_between_two_towers_it_could_not_turn_between() -> None:
    """The castle gate: 300 mm between tower circles, enough to drive, not to turn."""
    towers = [Circle((0.85, 0.75), 0.1), Circle((0.85, 1.25), 0.1)]
    start, home = Pose(1.2, 1.0, math.pi), Pose(0.25, 1.0, 0.0)
    assert plan_route(start, home, towers, RADIUS, PASSING, 3.0, 2.0) == [home]
    with pytest.raises(NoRoute, match='to turn there'):
        plan_route(start, Pose(0.85, 1.0, 0.0), towers, RADIUS, PASSING, 3.0, 2.0)


def test_a_route_goes_around_a_built_tower() -> None:
    tower = Circle((1.5, 1.0), 0.1)
    start, target = Pose(1.0, 1.0, 0.0), Pose(2.0, 1.0, 0.0)
    route = plan_route(start, target, [tower], RADIUS, PASSING, 3.0, 2.0)
    assert len(route) > 1 and route[-1] == target
    _assert_clear(start, route, [tower])


def test_passing_may_not_exceed_turning() -> None:
    with pytest.raises(ValueError, match='passing clearance'):
        plan_route(Pose(1, 1, 0), Pose(2, 1, 0), [], RADIUS, RADIUS + 0.01, 3.0, 2.0)


def test_two_corners_in_a_row_merge_where_their_legs_meet() -> None:
    # The diagonal north wall built, the robot backed off it (castle theme):
    # the shortest way south wraps two octagon corners 16 cm apart, each a
    # stop and a turn on the spot. Navigation's clearances for this robot.
    wall = Rectangle((0.675, 1.425), (0.4, 0.2), -math.pi / 4.0)
    turning, passing = 0.1953, 0.17
    start, target = Pose(0.902, 1.652, -2.3562), Pose(0.75, 0.31, -1.5708)
    route = plan_route(start, target, [wall], turning, passing, 3.0, 2.0)
    assert len(route) == 2 and route[-1] == target
    corner = route[0]
    assert point_distance(wall, (corner.x, corner.y)) >= turning
    for a, b in ((start, corner), (corner, target)):
        assert segment_distance(wall, (a.x, a.y), (b.x, b.y)) >= passing - 1e-9
    assert corner.theta == pytest.approx(math.atan2(target.y - corner.y, target.x - corner.x))
