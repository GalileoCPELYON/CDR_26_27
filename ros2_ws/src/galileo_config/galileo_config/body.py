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
What the robot occupies and how fast it may go, loaded or not (ADR-045).

The HAL publishes one of these on ``robot/load``; every layer that keeps the
robot clear of something, or times its moves, derives what it needs from
here, so there is one definition of the turning radius of a footprint.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence, Tuple

Point = Tuple[float, float]


def convex_hull(points: Iterable[Point]) -> Tuple[Point, ...]:
    """Return the counter-clockwise convex hull of ``points``, without collinear ones."""
    ordered = sorted(set(points))
    if len(ordered) < 3:
        raise ValueError('a footprint needs at least three distinct points')

    def cross(o: Point, a: Point, b: Point) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def half(sequence: Sequence[Point]) -> list[Point]:
        chain: list[Point] = []
        for point in sequence:
            while len(chain) >= 2 and cross(chain[-2], chain[-1], point) <= 0.0:
                chain.pop()
            chain.append(point)
        return chain

    lower, upper = half(ordered), half(list(reversed(ordered)))
    return tuple(lower[:-1] + upper[:-1])


def rectangle(front: float, rear: float, half_width: float) -> Tuple[Point, ...]:
    """Return the corners of a box from ``-rear`` to ``front`` and ``±half_width``."""
    return ((front, half_width), (-rear, half_width), (-rear, -half_width), (front, -half_width))


@dataclass(frozen=True)
class Footprint:
    """
    Ground projection of the robot, in base_footprint: the wheel axis at the origin.

    The robot turns on the spot about that origin, so the circle it sweeps is
    the distance of the farthest vertex; it drives along x, sweeping a band
    as wide as its widest point.
    """

    vertices: Tuple[Point, ...]

    def __post_init__(self) -> None:
        if len(self.vertices) < 3 or not all(
                math.isfinite(value) for vertex in self.vertices for value in vertex):
            raise ValueError('a footprint needs at least three finite vertices')
        if convex_hull(self.vertices) != convex_hull(self.vertices + ((0.0, 0.0),)):
            raise ValueError('a footprint must contain its own wheel axis')

    @property
    def radius(self) -> float:
        """Return the radius of the circle the footprint sweeps turning on the spot."""
        return max(math.hypot(x, y) for x, y in self.vertices)

    @property
    def front(self) -> float:
        """Return how far the footprint reaches ahead of the wheel axis."""
        return max(x for x, _ in self.vertices)

    @property
    def rear(self) -> float:
        """Return how far the footprint reaches behind the wheel axis."""
        return -min(x for x, _ in self.vertices)

    @property
    def half_width(self) -> float:
        """Return the half-width of the band the footprint sweeps driving straight."""
        return max(abs(y) for _, y in self.vertices)

    def contains(self, other: 'Footprint') -> bool:
        """Return whether ``other`` lies entirely within this footprint."""
        return convex_hull(self.vertices) == convex_hull(self.vertices + other.vertices)


@dataclass(frozen=True)
class MotionLimits:
    """Caps on the pace of the base, absolute values; braking included."""

    linear_speed: float
    angular_speed: float
    linear_acceleration: float
    angular_acceleration: float

    def __post_init__(self) -> None:
        if not all(math.isfinite(value) and value > 0.0 for value in self.values):
            raise ValueError('motion limits must be finite and positive')

    @property
    def values(self) -> Tuple[float, float, float, float]:
        """Return the four caps, in declaration order."""
        return (self.linear_speed, self.angular_speed,
                self.linear_acceleration, self.angular_acceleration)

    def capped(self, other: 'MotionLimits') -> 'MotionLimits':
        """Return the stricter of the two, cap by cap: a cap never raises a limit."""
        return MotionLimits(*(min(mine, theirs)
                              for mine, theirs in zip(self.values, other.values)))
