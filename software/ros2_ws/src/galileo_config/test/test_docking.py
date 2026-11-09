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

"""The edge a recalibration docks when the robot chooses it (ADR-055)."""

import math
from typing import Dict, Sequence, Tuple

from galileo_config import installed_config_paths, load_project_config
from galileo_config.docking import choose_wall, DockingTable
from galileo_config.field_map import Obstacle, point_distance, Rectangle, segment_distance
from galileo_config.geometry import Pose
from galileo_config.routes import NoRoute
from galileo_config.walls import Wall
import pytest


TURNING = 0.195
HALF_WIDTH = 0.15
PASSING = 0.17
SPANS: Dict[Wall, Tuple[float, float]] = {
    Wall.NORTH: (0.2, 2.8), Wall.SOUTH: (0.2, 2.8), Wall.EAST: (0.2, 1.8), Wall.WEST: (0.2, 1.8)}


def _table(**spans: Tuple[float, float]) -> DockingTable:
    return DockingTable(3.0, 2.0, 0.125, {
        **SPANS, **{Wall[name.upper()]: span for name, span in spans.items()}})


def _choose(
    start: Pose, obstacles: Sequence[Obstacle] = (), table: DockingTable = _table(),
    bounds: Tuple[float, float] = (0.0, 0.0),
) -> Tuple[Wall, Pose]:
    choice = choose_wall(table, start, obstacles, TURNING, PASSING, HALF_WIDTH, bounds)
    return choice.wall, choice.approach


def test_the_nearest_edge_is_backed_onto_from_the_robots_projection() -> None:
    wall, approach = _choose(Pose(0.5, 1.1, 0.3))
    assert wall is Wall.WEST
    assert approach == pytest.approx(Pose(TURNING, 1.1, 0.0))
    wall, approach = _choose(Pose(2.0, 1.7, 0.0))
    assert wall is Wall.NORTH
    assert approach == pytest.approx(Pose(2.0, 2.0 - TURNING, -math.pi / 2.0))


def test_the_envelope_moves_the_approach_away_from_the_edge() -> None:
    # The robot must be able to turn wherever it really is in its envelope.
    _, approach = _choose(Pose(2.6, 1.0, 0.0), bounds=(0.04, 0.01))
    assert approach == pytest.approx(Pose(3.0 - TURNING - 0.04, 1.0, math.pi))


def test_an_edge_whose_span_leaves_no_room_is_not_docked() -> None:
    # Nearest the west edge, but its span ends before there is room to turn.
    wall, _ = _choose(Pose(0.5, 1.1, 0.0), table=_table(west=(0.0, 0.1)))
    assert wall is not Wall.WEST
    # Out of span along the edge: the approach slides back inside it.
    wall, approach = _choose(Pose(0.5, 1.3, 0.0), table=_table(west=(0.6, 1.2)))
    assert wall is Wall.WEST and approach.y == pytest.approx(1.2)


def test_the_docking_band_never_crosses_a_stone() -> None:
    # A stack between the robot and the west edge: docking slides along it.
    stack = Rectangle((0.06, 1.0), (0.11, 0.32), 0.0)
    wall, approach = _choose(Pose(0.6, 1.0, 0.0), [stack])
    assert wall is Wall.WEST
    edge = (0.0, approach.y)
    assert segment_distance(stack, (approach.x, approach.y), edge) >= HALF_WIDTH
    assert point_distance(stack, (approach.x, approach.y)) >= TURNING
    # As close to the robot's projection as that allows.
    corner = math.sqrt(TURNING ** 2 - (TURNING - 0.115) ** 2)
    assert abs(approach.y - 1.0) == pytest.approx(0.16 + corner, abs=0.011)


def test_a_wall_of_stones_along_an_edge_rules_it_out() -> None:
    lining = Rectangle((0.06, 1.0), (0.11, 2.0), 0.0)
    wall, _ = _choose(Pose(0.5, 1.0, 0.0), [lining])
    assert wall is not Wall.WEST


def test_without_a_dockable_edge_every_edge_says_why() -> None:
    # Enclosed by stones: no route leaves.
    ring = [Rectangle((1.5, 1.0 + dy), (1.2, 0.05), 0.0) for dy in (-0.4, 0.4)] + [
        Rectangle((1.5 + dx, 1.0), (0.05, 0.85), 0.0) for dx in (-0.6, 0.6)]
    with pytest.raises(NoRoute) as caught:
        _choose(Pose(1.5, 1.0, 0.0), ring)
    message = str(caught.value)
    assert message.startswith('no dockable edge')
    for wall in Wall:
        assert f'{wall.name.lower()}:' in message
    # No span with room to turn anywhere.
    narrow = _table(north=(0.0, 0.1), south=(0.0, 0.1), east=(0.0, 0.1), west=(0.0, 0.1))
    with pytest.raises(NoRoute, match='leaves no room to turn'):
        _choose(Pose(1.5, 1.0, 0.0), table=narrow)


def test_the_shortest_route_wins_not_the_nearest_edge() -> None:
    # The west edge is nearer, but a fence leaves room to turn there only
    # beyond its ends: the way round is longer than down to the south edge.
    fence = Rectangle((0.35, 1.0), (0.05, 1.0), 0.0)
    wall, approach = _choose(Pose(0.55, 0.9, 0.0), [fence])
    assert wall is Wall.SOUTH and approach.x == pytest.approx(0.55)


def test_from_the_inner_south_quarry_the_south_edge_is_docked_west_of_the_quarries() -> None:
    # The walls theme takes the inner south stack after the outer one; with
    # every initial stone still crued, the band reaches the edge only west
    # of the outer quarry.
    config = load_project_config(*installed_config_paths())
    robot = config.robot
    choice = choose_wall(
        config.field.docking_table(robot.bumper_offset), Pose(1.25, 0.31, -math.pi / 2.0),
        config.field.game_map.stone_groups, robot.footprint_radius,
        robot.empty_footprint.half_width + 0.02, robot.empty_footprint.half_width,
        (0.0, 0.0),
    )
    assert choice.wall is Wall.SOUTH
    assert choice.approach.y == pytest.approx(robot.footprint_radius)
    assert 0.38 <= choice.approach.x <= 0.42


def test_a_docking_table_needs_every_edge_within_the_table() -> None:
    with pytest.raises(ValueError):
        DockingTable(3.0, 2.0, 0.125, {Wall.NORTH: (0.2, 2.8)})
    with pytest.raises(ValueError):
        _table(east=(0.2, 2.5))
