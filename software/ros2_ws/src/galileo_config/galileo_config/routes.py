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
Routes clear of the stones, shared by navigation and the strategy editor.

A route is the list of GoToPose waypoints navigation sends: the straight leg
when it stays clear of every stone the robot believes on the table, otherwise
the shortest way around them (ADR-041, ADR-042), two corners in a row merged
into one where their legs meet when that stays clear: every waypoint is a
full stop and a turn on the spot. The editor draws and times the same one,
around the initial stones.
"""

from __future__ import annotations

import heapq
import math
from typing import List, Sequence, Tuple

from galileo_config.field_map import (
    Circle,
    EPSILON,
    Obstacle,
    Point,
    point_distance,
    segment_distance,
)
from galileo_config.geometry import is_finite_pose, is_pose_within_field, Pose


# A merged corner may lengthen the route by this much: a stop and a turn on
# the spot cost about a second (ADR-061), some 0.3 m at cruising speed.
MERGE_DETOUR = 0.3


class NoRoute(Exception):
    """No route keeps the robot clear of the obstacles; nothing should move."""


def _clearance(obstacles: Sequence[Obstacle], point: Point) -> float:
    return min((point_distance(obstacle, point) for obstacle in obstacles), default=math.inf)


def _leg_is_clear(
    obstacles: Sequence[Obstacle], start: Point, end: Point, required: Sequence[float],
) -> bool:
    return all(segment_distance(obstacle, start, end) >= needed - EPSILON
               for obstacle, needed in zip(obstacles, required))


def _leaving(obstacles: Sequence[Obstacle], start: Point, clearance: float) -> List[float]:
    """Return what each obstacle requires of a leg from ``start``: never closer."""
    return [min(clearance, point_distance(obstacle, start)) for obstacle in obstacles]


def leg_keeps_clear(
    obstacles: Sequence[Obstacle], start: Point, end: Point, clearance: float,
) -> bool:
    """Return whether a straight leg keeps ``clearance``, or at least gets no closer."""
    return _leg_is_clear(obstacles, start, end, _leaving(obstacles, start, clearance))


def _corners(obstacle: Obstacle, distance: float) -> List[Point]:
    """Return the octagon around ``obstacle`` whose sides lie ``distance`` away."""
    if isinstance(obstacle, Circle):
        reach = (obstacle.radius + distance) / math.cos(math.pi / 8.0)
        return [(obstacle.center[0] + reach * math.cos(k * math.pi / 4.0),
                 obstacle.center[1] + reach * math.sin(k * math.pi / 4.0)) for k in range(8)]
    a, b = obstacle.size[0] / 2.0, obstacle.size[1] / 2.0
    chamfer = distance * math.tan(math.pi / 8.0)
    local = [(a + distance, b + chamfer), (a + chamfer, b + distance),
             (-a - chamfer, b + distance), (-a - distance, b + chamfer),
             (-a - distance, -b - chamfer), (-a - chamfer, -b - distance),
             (a + chamfer, -b - distance), (a + distance, -b - chamfer)]
    c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
    return [(obstacle.center[0] + c * x - s * y, obstacle.center[1] + s * x + c * y)
            for x, y in local]


def plan_route(
    start: Pose,
    target: Pose,
    obstacles: Sequence[Obstacle],
    turning: float,
    passing: float,
    field_length: float,
    field_width: float,
) -> List[Pose]:
    """
    Return the waypoints of a route clear of every obstacle.

    The robot turns on the spot at each waypoint, sweeping a circle of radius
    ``turning``, and translates between them, sweeping a band of half-width
    ``passing`` (its half-width and a margin; its ends are the turning
    circles). The straight leg is kept whenever it is clear, since every
    waypoint is a full stop; otherwise the shortest route around the
    obstacles' octagons is taken. A robot already too close may leave, never
    get closer.
    """
    if not is_finite_pose(start) or not is_finite_pose(target):
        raise ValueError('route endpoints must be finite')
    if not 0.0 < passing <= turning:
        raise ValueError('passing clearance must be positive and at most the turning one')
    origin, goal = (start.x, start.y), (target.x, target.y)
    if _clearance(obstacles, goal) < turning - EPSILON:
        raise NoRoute(
            f'target lies {_clearance(obstacles, goal):.3f} m from stones, '
            f'{turning:.3f} m needed to turn there')
    everywhere = [passing] * len(obstacles)
    leaving = _leaving(obstacles, origin, passing)
    if _leg_is_clear(obstacles, origin, goal, leaving):
        return [target]
    # Corners must leave room to turn. Octagon sides are tangent to that
    # distance around each obstacle, pushed out a hair so that sliding along
    # one never counts as touching.
    margin = turning * (1.0 + 1e-3) + 1e-4
    nodes = [
        corner for obstacle in obstacles for corner in _corners(obstacle, margin)
        if is_pose_within_field(Pose(*corner, 0.0), field_length, field_width, turning)
        and _clearance(obstacles, corner) >= turning
    ]
    points = [origin, *nodes, goal]
    best = [math.inf] * len(points)
    previous = [-1] * len(points)
    best[0] = 0.0
    queue = [(0.0, 0)]
    while queue:
        cost, index = heapq.heappop(queue)
        if cost > best[index]:
            continue
        if index == len(points) - 1:
            break
        required = leaving if index == 0 else everywhere
        for other in range(1, len(points)):
            step = math.dist(points[index], points[other])
            if (other == index or cost + step >= best[other]
                    or not _leg_is_clear(obstacles, points[index], points[other], required)):
                continue
            best[other], previous[other] = cost + step, index
            heapq.heappush(queue, (cost + step, other))
    if math.isinf(best[-1]):
        raise NoRoute('no route stays clear of the stones')
    path = [len(points) - 1]
    while path[-1] != 0:
        path.append(previous[path[-1]])
    corners = _merged(
        [points[index] for index in reversed(path[1:-1])], origin, goal, obstacles,
        (leaving, everywhere), turning, field_length, field_width)
    # Each corner already faces the next leg: its final turn is the next start turn.
    ahead = [*corners[1:], goal]
    return [
        Pose(x, y, math.atan2(nxt[1] - y, nxt[0] - x)) for (x, y), nxt in zip(corners, ahead)
    ] + [target]


def _meeting(before: Point, first: Point, second: Point, after: Point) -> Point | None:
    """
    Return where the leg into ``first`` and the leg out of ``second`` meet.

    None unless they meet past both corners: the leg from ``before`` carried
    on beyond ``first``, the one into ``after`` drawn back beyond ``second``.
    """
    ux, uy = first[0] - before[0], first[1] - before[1]
    vx, vy = second[0] - after[0], second[1] - after[1]
    cross = ux * vy - uy * vx
    if abs(cross) < EPSILON:
        return None
    dx, dy = after[0] - before[0], after[1] - before[1]
    along = (dx * vy - dy * vx) / cross
    back = (dx * uy - dy * ux) / cross
    if along < 1.0 or back < 1.0:
        return None
    return (before[0] + along * ux, before[1] + along * uy)


def _merged(
    corners: List[Point], origin: Point, goal: Point, obstacles: Sequence[Obstacle],
    required: Tuple[List[float], List[float]], turning: float, field_length: float,
    field_width: float,
) -> List[Point]:
    """Replace two corners in a row by the one where their legs meet, when it stays clear."""
    leaving, everywhere = required
    index = 0
    while index + 1 < len(corners):
        before = corners[index - 1] if index else origin
        after = corners[index + 2] if index + 2 < len(corners) else goal
        first, second = corners[index], corners[index + 1]
        meeting = _meeting(before, first, second, after)
        detour = None if meeting is None else (
            math.dist(before, meeting) + math.dist(meeting, after)
            - math.dist(before, first) - math.dist(first, second) - math.dist(second, after))
        if (meeting is not None and detour is not None and detour <= MERGE_DETOUR
                and is_pose_within_field(Pose(*meeting, 0.0), field_length, field_width,
                                         turning)
                and _clearance(obstacles, meeting) >= turning
                and _leg_is_clear(obstacles, before, meeting, leaving if index == 0
                                  else everywhere)
                and _leg_is_clear(obstacles, meeting, after, everywhere)):
            corners[index:index + 2] = [meeting]
            # The new corner may merge with the one before it.
            index = max(index - 1, 0)
        else:
            index += 1
    return corners
