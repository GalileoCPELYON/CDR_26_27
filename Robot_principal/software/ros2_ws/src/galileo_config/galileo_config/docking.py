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

"""
Where a table edge can be docked, and which edge to dock from here (ADR-055).

One definition for every layer: the theme and start-sequence checks at load
time, and navigation's choice of the edge during the match. The robot turns
on the spot to put its back to the edge, then backs straight until its rear
face touches it (ADR-065): the band it sweeps is its width, up to the edge.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Iterator, List, Mapping, Optional, Sequence, Tuple

from galileo_config.field_map import EPSILON, Obstacle, Point, point_distance, segment_distance
from galileo_config.geometry import Pose
from galileo_config.routes import NoRoute, plan_route
from galileo_config.walls import ContactAxis, Wall, wall_contact, WallContact


# Between two approach points tried along an edge, sliding away from the
# robot's own projection on it until one clears the stones.
SEARCH_STEP = 0.01


@dataclass(frozen=True)
class DockingTable:
    """The table edges and the spans configured free for docking along them."""

    length_x: float
    width_y: float
    # From the reference point to the rear face, the face that docks.
    dock_offset: float
    # Tangential span of each edge (field.yaml `docking`).
    spans: Mapping[Wall, Tuple[float, float]]

    def __post_init__(self) -> None:
        if set(self.spans) != set(Wall):
            raise ValueError('every edge needs a docking span')
        for wall, (lower, upper) in self.spans.items():
            if not (math.isfinite(lower) and math.isfinite(upper)
                    and 0.0 <= lower <= upper <= self._extent(wall)):
                raise ValueError(f'invalid docking span for {wall.name}')

    def contact(self, wall: Wall) -> WallContact:
        """Return what a flush contact on ``wall`` pins down."""
        return wall_contact(self.length_x, self.width_y, wall, self.dock_offset)

    def _extent(self, wall: Wall) -> float:
        """Return the length of ``wall``."""
        return self.width_y if wall in (Wall.EAST, Wall.WEST) else self.length_x

    def along(self, wall: Wall, pose: Pose) -> float:
        """Return where ``pose`` stands along ``wall``, which a contact leaves free."""
        return pose.y if self.contact(wall).axis is ContactAxis.X else pose.x

    def within_span(self, wall: Wall, pose: Pose) -> bool:
        """Return whether docking ``wall`` from ``pose`` stays in its free span."""
        lower, upper = self.spans[wall]
        return lower <= self.along(wall, pose) <= upper

    def edge_point(self, wall: Wall, pose: Pose) -> Point:
        """Return where the rear face meets ``wall`` backing straight to it from ``pose``."""
        contact = self.contact(wall)
        if contact.axis is ContactAxis.X:
            reach = self.dock_offset * math.cos(contact.push)
            return (contact.coordinate + reach, pose.y)
        reach = self.dock_offset * math.sin(contact.push)
        return (pose.x, contact.coordinate + reach)

    def corridor_clear(
        self, wall: Wall, pose: Pose, obstacles: Sequence[Obstacle], half_width: float,
    ) -> bool:
        """Return whether docking ``wall`` from ``pose`` drives into no obstacle."""
        edge = self.edge_point(wall, pose)
        return all(segment_distance(obstacle, (pose.x, pose.y), edge) >= half_width
                   for obstacle in obstacles)

    def approaches(
        self, wall: Wall, toward: Pose, standoff: float, margin: float,
    ) -> Iterator[Pose]:
        """
        Yield the points, back to ``wall``, to dock it from, nearest ``toward`` first.

        Each lies ``standoff`` from the edge, at least ``margin`` from the
        others, and inside the docking span; none if the span leaves no room.
        """
        contact = self.contact(wall)
        lower, upper = self.spans[wall]
        lower = max(lower, margin)
        upper = min(upper, self._extent(wall) - margin)
        if lower > upper:
            return
        across = (self._extent_across(wall) - standoff if wall in (Wall.EAST, Wall.NORTH)
                  else standoff)
        origin = min(upper, max(lower, self.along(wall, toward)))
        tried = [origin]
        step = 1
        while True:
            more = [origin + sign * step * SEARCH_STEP for sign in (-1.0, 1.0)]
            more = [value for value in more if lower <= value <= upper]
            if not more:
                break
            tried.extend(more)
            step += 1
        # The grid may stop short of a bound: try the bounds themselves last.
        tried.extend(value for value in (lower, upper) if value not in tried)
        for value in tried:
            yield (Pose(across, value, contact.heading) if contact.axis is ContactAxis.X
                   else Pose(value, across, contact.heading))

    def _extent_across(self, wall: Wall) -> float:
        """Return the table dimension a contact on ``wall`` measures."""
        return self.length_x if wall in (Wall.EAST, Wall.WEST) else self.width_y


@dataclass(frozen=True)
class WallChoice:
    """The edge to dock, the point to dock it from, and the route there."""

    wall: Wall
    approach: Pose
    route: Tuple[Pose, ...]
    length: float


def _route_length(start: Pose, route: Sequence[Pose]) -> float:
    points = [(start.x, start.y), *((pose.x, pose.y) for pose in route)]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def choose_wall(
    table: DockingTable,
    start: Pose,
    obstacles: Sequence[Obstacle],
    turning: float,
    passing: float,
    half_width: float,
    bounds: Tuple[float, float],
) -> WallChoice:
    """
    Return the edge reached by the shortest route that can be docked (ADR-055).

    An approach stands ``turning`` plus the position bound across the edge
    from it, so that the robot can turn to face it wherever it really is in
    its envelope (``bounds``, x and y); it keeps ``turning`` from every
    obstacle, its docking band (``half_width``) touches none, and it lies in
    the edge's docking span. Along each edge, the approach nearest the
    robot's projection is kept; routes are navigation's own (``passing``).
    Raise NoRoute, saying why for each edge, when none can be docked.
    """
    if not (math.isfinite(turning) and turning > 0.0 and 0.0 < half_width <= turning):
        raise ValueError('turning and half-width must be positive, half-width at most turning')
    if not all(math.isfinite(bound) and bound >= 0.0 for bound in bounds):
        raise ValueError('position bounds must be finite and non-negative')
    choices: List[WallChoice] = []
    problems: Dict[Wall, str] = {}
    for wall in Wall:
        across, tangent = (bounds if table.contact(wall).axis is ContactAxis.X
                           else (bounds[1], bounds[0]))
        approach = _clear_approach(
            table, wall, start, obstacles, turning + across, turning + tangent,
            turning, half_width)
        if isinstance(approach, str):
            problems[wall] = approach
            continue
        try:
            route = plan_route(start, approach, obstacles, turning, passing,
                               table.length_x, table.width_y)
        except NoRoute as error:
            problems[wall] = str(error)
            continue
        choices.append(WallChoice(wall, approach, tuple(route), _route_length(start, route)))
    if not choices:
        raise NoRoute('no dockable edge: ' + '; '.join(
            f'{wall.name.lower()}: {problem}' for wall, problem in problems.items()))
    return min(choices, key=lambda choice: (choice.length, int(choice.wall)))


def _clear_approach(
    table: DockingTable, wall: Wall, start: Pose, obstacles: Sequence[Obstacle],
    standoff: float, margin: float, turning: float, half_width: float,
) -> Pose | str:
    """Return the first approach of ``wall`` clear of the obstacles, or why there is none."""
    found: Optional[Pose] = None
    candidates = 0
    for approach in table.approaches(wall, start, standoff, margin):
        candidates += 1
        if (_clearance(obstacles, (approach.x, approach.y)) >= turning - EPSILON
                and table.corridor_clear(wall, approach, obstacles, half_width)):
            found = approach
            break
    if found is not None:
        return found
    if not candidates:
        return 'its docking span leaves no room to turn'
    return 'every approach turns into, or docks through, stones'


def _clearance(obstacles: Sequence[Obstacle], point: Point) -> float:
    return min((point_distance(obstacle, point) for obstacle in obstacles), default=math.inf)
