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

"""A LiDAR turn read into table points and obstacles."""

import math

from galileo_config.geometry import Pose
from galileo_perception.scene import obstacles, on_table, Scan, scan_points, transform
import pytest


def _scan(ranges: list) -> Scan:
    return Scan(-math.pi, 2.0 * math.pi / len(ranges), 0.05, 12.0, ranges)


def test_only_valid_returns_become_points_at_their_bearing() -> None:
    ranges = [math.inf] * 8
    ranges[4] = 1.0   # angle 0: straight ahead
    ranges[6] = 2.0   # angle pi/2: to the left
    ranges[0] = 0.01  # under range_min: the sensor itself
    ranges[2] = math.nan
    points = scan_points(_scan(ranges))
    assert points == [pytest.approx((1.0, 0.0)), pytest.approx((0.0, 2.0))]


def test_points_follow_the_frame_they_are_expressed_in() -> None:
    placed = transform([(1.0, 0.0)], Pose(2.0, 1.0, math.pi / 2.0))
    assert placed == [pytest.approx((2.0, 2.0))]


def test_beyond_the_borders_is_not_the_table() -> None:
    assert on_table((1.5, 1.0), 3.0, 2.0, 0.03)
    assert not on_table((1.5, 1.99), 3.0, 2.0, 0.03)
    assert not on_table((-0.2, 1.0), 3.0, 2.0, 0.03)


def test_close_returns_make_one_obstacle_distant_ones_two() -> None:
    arc = [(1.0 + 0.1 * math.cos(a), 1.0 + 0.1 * math.sin(a))
           for a in (math.pi * 0.8, math.pi, math.pi * 1.2)]
    found = obstacles([*arc, (2.5, 0.5)], gap=0.1)
    assert len(found) == 2
    # The centroid of the visible arc, in front of the hidden centre.
    assert found[0].x == pytest.approx(0.913, abs=0.001)
    assert found[0].y == pytest.approx(1.0, abs=0.01)
    assert 0.0 < found[0].radius < 0.1
    assert (found[1].x, found[1].y, found[1].radius) == (2.5, 0.5, 0.0)


def test_single_linkage_joins_a_chain_seen_in_any_order() -> None:
    chain = [(0.0, 0.0), (0.16, 0.0), (0.08, 0.0)]
    assert len(obstacles(chain, gap=0.1)) == 1
