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

"""Tests for the pure hand-placement logic."""

import math
import random

from galileo_config.geometry import Pose
from galileo_sim_operator.placement import hand_placement, set_pose_request

NOMINAL = Pose(0.22, 0.22, 0.0)


def test_every_draw_stays_inside_the_declared_envelope() -> None:
    draw = random.Random(1)
    for _ in range(1000):
        pose = hand_placement(NOMINAL, 0.04, 0.1, draw)
        assert abs(pose.x - NOMINAL.x) <= 0.04
        assert abs(pose.y - NOMINAL.y) <= 0.04
        assert abs(pose.theta - NOMINAL.theta) <= 0.1


def test_a_seed_replays_the_same_placement() -> None:
    first = hand_placement(NOMINAL, 0.04, 0.1, random.Random('essai'))
    again = hand_placement(NOMINAL, 0.04, 0.1, random.Random('essai'))
    assert first == again


def test_blue_heading_stays_normalized_around_pi() -> None:
    pose = hand_placement(Pose(2.78, 0.22, math.pi), 0.0, 0.1, random.Random(3))
    assert -math.pi <= pose.theta <= math.pi
    assert abs(abs(pose.theta) - math.pi) <= 0.1


def test_teleport_request_carries_a_unit_quaternion() -> None:
    request = set_pose_request('galileo', Pose(0.2, 0.3, math.pi / 2.0))
    assert 'name: "galileo"' in request
    assert 'x: 0.200000 y: 0.300000 z: 0.0' in request
    assert 'z: 0.707106781 w: 0.707106781' in request
