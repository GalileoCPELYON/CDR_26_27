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

"""What one LiDAR turn shows: points, those on the table, and obstacles."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

from galileo_config.geometry import Pose

Point = Tuple[float, float]


@dataclass(frozen=True)
class Scan:
    """The geometry of one ``sensor_msgs/LaserScan`` and its ranges."""

    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Sequence[float]


@dataclass(frozen=True)
class Obstacle:
    """The circle around the visible points of one obstacle."""

    x: float
    y: float
    radius: float


def scan_points(scan: Scan) -> List[Point]:
    """Return every valid return of ``scan``, in the LiDAR frame."""
    points: List[Point] = []
    for index, distance in enumerate(scan.ranges):
        # Out of range reads inf on the real driver and in simulation: nothing.
        if not (math.isfinite(distance) and scan.range_min <= distance <= scan.range_max):
            continue
        angle = scan.angle_min + index * scan.angle_increment
        points.append((distance * math.cos(angle), distance * math.sin(angle)))
    return points


def transform(points: Sequence[Point], frame: Pose) -> List[Point]:
    """Express ``points`` of the frame ``frame`` in that frame's parent."""
    cosine, sine = math.cos(frame.theta), math.sin(frame.theta)
    return [
        (frame.x + cosine * x - sine * y, frame.y + sine * x + cosine * y)
        for x, y in points
    ]


def on_table(point: Point, length: float, width: float, margin: float) -> bool:
    """Return whether ``point`` lies at least ``margin`` inside the table edges."""
    # Beyond the borders stand the public and the referees: never obstacles.
    x, y = point
    return margin <= x <= length - margin and margin <= y <= width - margin


def obstacles(points: Sequence[Point], gap: float) -> List[Obstacle]:
    """Group points closer than ``gap`` to one another into obstacles."""
    # Single linkage over a few dozen returns: a quadratic pass is cheaper
    # than any index, and does not depend on the scan order.
    groups: List[List[Point]] = []
    for point in points:
        near = [
            group for group in groups
            if any(math.hypot(point[0] - x, point[1] - y) <= gap for x, y in group)
        ]
        merged = [point]
        for group in near:
            merged.extend(group)
            groups.remove(group)
        groups.append(merged)
    found = []
    for group in groups:
        x = sum(point[0] for point in group) / len(group)
        y = sum(point[1] for point in group) / len(group)
        radius = max(math.hypot(px - x, py - y) for px, py in group)
        found.append(Obstacle(x, y, radius))
    return sorted(found, key=lambda obstacle: (obstacle.x, obstacle.y))
