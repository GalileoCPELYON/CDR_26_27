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
from galileo_sim_operator.placement import (
    create_request, hand_placement, parse_stones, placement_request, set_pose_request,
    set_pose_vector_request,
)
import pytest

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
    assert 'x: 0.200000 y: 0.300000 z: 0.000000' in request
    assert 'z: 0.707106781 w: 0.707106781' in request


def test_stone_placements_are_read_one_per_line() -> None:
    stones = parse_stones('a 1 2 0.05 0 0 1.5\n\nb 3 4 0.16 0 0 0\n')
    assert [stone.name for stone in stones] == ['a', 'b']
    assert (stones[0].x, stones[0].z, stones[0].yaw) == (1.0, 0.05, 1.5)
    assert parse_stones('') == ()


@pytest.mark.parametrize('text', ['a 1 2 3', 'a 1 2 3 0 0 nan', 'a 1 2 3 0 0 0\na 1 2 3 0 0 0'])
def test_malformed_stone_placements_are_refused(text: str) -> None:
    with pytest.raises(ValueError):
        parse_stones(text)


def test_table_reset_moves_the_robot_and_every_stone_in_one_request() -> None:
    stones = parse_stones('a 1 2 0.05 0 0 3.141592653589793\nb 3 4 0.16 0 0 0')
    request = set_pose_vector_request('galileo', Pose(0.2, 0.3, 0.0), stones)
    assert request.count('pose: {') == 3
    assert request.startswith('pose: {name: "galileo" ')
    assert 'name: "a" position: {x: 1.000000 y: 2.000000 z: 0.050000}' in request
    assert 'orientation: {x: 0.000000000 y: 0.000000000 z: 1.000000000 w: 0.000000000}' in request
    assert 'name: "b" position: {x: 3.000000 y: 4.000000 z: 0.160000}' in request


def test_a_model_is_quoted_whole_into_one_create_request() -> None:
    request = create_request('<model name="grail">\n<pose>0 0 0 0 0 0</pose>\\</model>')
    assert request == (
        'sdf: "<model name=\\"grail\\">\\n<pose>0 0 0 0 0 0</pose>\\\\</model>" '
        'allow_renaming: false'
    )


def test_the_grail_stands_back_where_its_colour_puts_it() -> None:
    (blue,) = parse_stones('blue 2.75 0.83 -0.003 0 0 3.14159265\n')
    request = placement_request(blue)
    assert request.startswith('name: "blue" ')
    assert 'x: 2.750000 y: 0.830000 z: -0.003000' in request
