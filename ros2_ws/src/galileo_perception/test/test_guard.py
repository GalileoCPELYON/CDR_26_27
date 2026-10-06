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

"""The robot stops short of what it drives toward, and only of that."""

from dataclasses import replace

from galileo_perception.guard import at_rest, Body, Guard, hazard
import pytest

BODY = Body(front=0.125, rear=0.125, half_width=0.11, radius=0.17)
GUARD = Guard(
    base_distance=0.10, reaction_time=0.30, deceleration=1.5, lateral_margin=0.05,
    moving_speed=0.02, turning_speed=0.2, turning_margin=0.03,
)


def test_the_stopping_distance_grows_with_speed() -> None:
    assert GUARD.stopping_distance(0.0) == pytest.approx(0.10)
    assert GUARD.stopping_distance(0.4) == pytest.approx(0.10 + 0.12 + 0.16 / 3.0)


def test_an_obstacle_ahead_stops_a_robot_driving_toward_it() -> None:
    ahead = [(0.125 + 0.20, 0.0)]
    assert 'ahead' in hazard(ahead, 0.4, 0.0, BODY, GUARD)
    # Slower, the same obstacle is still beyond the stopping distance.
    assert hazard(ahead, 0.05, 0.0, BODY, GUARD) == ''


def test_what_is_behind_or_aside_does_not_stop_a_forward_move() -> None:
    assert hazard([(-0.30, 0.0)], 0.4, 0.0, BODY, GUARD) == ''
    assert hazard([(0.30, 0.11 + 0.06)], 0.4, 0.0, BODY, GUARD) == ''
    assert 'behind' in hazard([(-0.30, 0.0)], -0.4, 0.0, BODY, GUARD)


def test_a_robot_at_rest_is_never_held_so_it_can_move_away() -> None:
    touching = [(0.13, 0.0), (-0.13, 0.0), (0.0, 0.12)]
    assert hazard(touching, 0.0, 0.0, BODY, GUARD) == ''
    assert hazard(touching, 0.01, 0.1, BODY, GUARD) == ''


def test_turning_in_place_stops_only_for_what_the_chassis_would_sweep() -> None:
    assert 'turning' in hazard([(0.0, 0.18)], 0.0, 1.0, BODY, GUARD)
    assert hazard([(0.0, 0.25)], 0.0, 1.0, BODY, GUARD) == ''


def test_at_rest_means_neither_driving_nor_turning() -> None:
    assert at_rest(0.01, 0.1, GUARD)
    assert not at_rest(-0.05, 0.0, GUARD)
    assert not at_rest(0.0, -0.5, GUARD)


def test_a_seen_mast_keeps_room_for_the_body_around_it() -> None:
    """The scan cuts an opponent's mast; its body spreads below the plane."""
    wide = replace(GUARD, opponent_reach=0.20)
    mast = [(0.55, 0.0)]
    assert hazard(mast, 0.4, 0.0, BODY, GUARD) == ''
    assert 'ahead' in hazard(mast, 0.4, 0.0, BODY, wide)
    assert 'ahead' in hazard([(0.40, 0.11 + 0.06 + 0.15)], 0.4, 0.0, BODY, wide)
    assert 'turning' in hazard([(0.0, 0.35)], 0.0, 1.0, BODY, wide)
