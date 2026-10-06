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

"""A LiDAR turn computed from geometry, without rendering (ADR-038)."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import List, Optional, Sequence, Tuple

from galileo_config.geometry import Pose

# Centre and radius of a vertical cylinder taller than the scan plane.
Circle = Tuple[float, float, float]


@dataclass(frozen=True)
class Beams:
    """One turn of the sensor: as many beams as samples, one step apart."""

    samples: int
    range_min: float
    range_max: float
    noise_stddev: float

    @property
    def angle_min(self) -> float:
        """Return the first beam's angle; the last stops one step short of it."""
        return -math.pi

    @property
    def angle_increment(self) -> float:
        """Return the angle between two beams."""
        return 2.0 * math.pi / self.samples


def _hit(x: float, y: float, dx: float, dy: float, circle: Circle) -> Optional[float]:
    """Return how far along the unit ray the circle is first met, if it is."""
    cx, cy, radius = circle
    along = (cx - x) * dx + (cy - y) * dy
    square = along * along - ((cx - x) ** 2 + (cy - y) ** 2 - radius * radius)
    if square < 0.0:
        return None
    root = math.sqrt(square)
    for distance in (along - root, along + root):
        if distance > 0.0:
            return distance
    return None


def cast(
    laser: Pose, circles: Sequence[Circle], beams: Beams, draw: random.Random,
) -> List[float]:
    """
    Return the ranges a LiDAR at ``laser`` measures of ``circles``.

    Only these cylinders stand above the scan plane: the borders and the
    robot's own chassis are below it (ADR-007). A beam that meets nothing
    within range reads infinity, as the real driver reports it.
    """
    ranges: List[float] = []
    for index in range(beams.samples):
        angle = laser.theta + beams.angle_min + index * beams.angle_increment
        dx, dy = math.cos(angle), math.sin(angle)
        nearest = min(
            (hit for hit in (_hit(laser.x, laser.y, dx, dy, c) for c in circles)
             if hit is not None),
            default=math.inf,
        )
        if math.isfinite(nearest):
            nearest += draw.gauss(0.0, beams.noise_stddev)
        ranges.append(
            nearest if beams.range_min <= nearest <= beams.range_max else math.inf,
        )
    return ranges
