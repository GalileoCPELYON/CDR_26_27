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

"""The computed LiDAR sees cylinders where they stand, like the real driver reports."""

import math
import random

from galileo_config.geometry import Pose
from galileo_sim_opponents.lidar import Beams, cast
from galileo_sim_opponents.opponents_node import opponent_sdf, seen_radius
import pytest

BEAMS = Beams(samples=360, range_min=0.05, range_max=12.0, noise_stddev=0.0)


def _index(angle: float) -> int:
    return round((angle - BEAMS.angle_min) / BEAMS.angle_increment) % BEAMS.samples


def test_an_empty_table_returns_nothing() -> None:
    ranges = cast(Pose(1.0, 1.0, 0.0), [], BEAMS, random.Random(0))
    assert len(ranges) == BEAMS.samples and all(math.isinf(r) for r in ranges)


def test_a_cylinder_is_seen_at_its_bearing_and_near_face() -> None:
    ranges = cast(Pose(1.0, 1.0, 0.0), [(2.0, 1.0, 0.2)], BEAMS, random.Random(0))
    assert ranges[_index(0.0)] == pytest.approx(0.8)
    assert math.isinf(ranges[_index(math.pi / 2.0)])
    seen = [i for i, r in enumerate(ranges) if math.isfinite(r)]
    half_width = math.asin(0.2 / 1.0)
    assert all(abs(BEAMS.angle_min + i * BEAMS.angle_increment) <= half_width for i in seen)


def test_bearings_are_in_the_sensor_frame() -> None:
    # The sensor faces +y: the same cylinder is now on its right.
    ranges = cast(Pose(1.0, 1.0, math.pi / 2.0), [(2.0, 1.0, 0.2)], BEAMS, random.Random(0))
    assert ranges[_index(-math.pi / 2.0)] == pytest.approx(0.8)


def test_the_nearest_cylinder_hides_the_one_behind() -> None:
    circles = [(3.0, 1.0, 0.2), (2.0, 1.0, 0.2)]
    ranges = cast(Pose(1.0, 1.0, 0.0), circles, BEAMS, random.Random(0))
    assert ranges[_index(0.0)] == pytest.approx(0.8)


def test_beyond_range_reads_infinity() -> None:
    near = Beams(samples=360, range_min=0.05, range_max=0.5, noise_stddev=0.0)
    ranges = cast(Pose(1.0, 1.0, 0.0), [(2.0, 1.0, 0.2)], near, random.Random(0))
    assert all(math.isinf(r) for r in ranges)


def test_noise_follows_the_datasheet_deviation() -> None:
    noisy = Beams(samples=360, range_min=0.05, range_max=12.0, noise_stddev=0.015)
    draw = random.Random(1)
    errors = [
        cast(Pose(1.0, 1.0, 0.0), [(2.0, 1.0, 0.2)], noisy, draw)[_index(0.0)] - 0.8
        for _ in range(400)
    ]
    mean = sum(errors) / len(errors)
    deviation = math.sqrt(sum((e - mean) ** 2 for e in errors) / len(errors))
    assert abs(mean) < 0.003 and deviation == pytest.approx(0.015, rel=0.15)


def test_an_opponent_stands_on_the_floor_its_mast_above_its_body() -> None:
    sdf = opponent_sdf(0.19, 0.35, 0.04, 0.43)
    assert '<radius>0.19</radius>' in sdf and '<pose>0 0 0.175 0 0 0</pose>' in sdf
    assert '<radius>0.04</radius>' in sdf and '<pose>0 0 0.39 0 0 0</pose>' in sdf


def test_the_scan_plane_cuts_the_body_the_mast_or_nothing() -> None:
    shape = (0.19, 0.35, 0.04, 0.43)
    assert seen_radius(0.30, *shape) == 0.19
    # Mounted in our own mast, the LiDAR only sees theirs (rules F.6).
    assert seen_radius(0.38, *shape) == 0.04
    assert seen_radius(0.50, *shape) == 0.0
