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


"""Footprints and caps the HAL publishes on robot/load (ADR-047)."""

import math

from galileo_config.body import convex_hull, Footprint, MotionLimits, Pace, rectangle
from galileo_config.geometry import Pose
import pytest


def test_a_footprint_reads_its_turn_its_faces_and_its_band() -> None:
    chassis, stack = rectangle(0.125, 0.125, 0.15), rectangle(0.245, -0.125, 0.16)
    footprint = Footprint(convex_hull(chassis + stack))
    assert footprint.front == 0.245 and footprint.rear == 0.125
    assert footprint.half_width == 0.16
    assert footprint.radius == pytest.approx(math.hypot(0.245, 0.16))
    assert footprint.contains(Footprint(rectangle(0.125, 0.125, 0.15)))
    assert not Footprint(rectangle(0.125, 0.125, 0.15)).contains(footprint)


def test_a_footprint_must_hold_its_wheel_axis() -> None:
    with pytest.raises(ValueError, match='wheel axis'):
        Footprint(rectangle(0.3, -0.1, 0.1))
    with pytest.raises(ValueError, match='three'):
        Footprint(((0.0, 0.0), (0.1, 0.0)))


def test_a_cap_never_raises_a_limit() -> None:
    nominal = MotionLimits(0.4, 2.0, 0.8, 4.0)
    capped = nominal.capped(MotionLimits(0.2, 3.0, 0.4, 2.0))
    assert capped == MotionLimits(0.2, 2.0, 0.4, 2.0)
    with pytest.raises(ValueError):
        MotionLimits(0.2, 0.0, 0.4, 2.0)


LOADED = Footprint(convex_hull(rectangle(0.125, 0.125, 0.15) + rectangle(0.245, -0.135, 0.16)))


def test_a_turn_sweeps_only_its_arc() -> None:
    # Standing still: the footprint itself, facing south.
    west, east, south, north = LOADED.swept(-math.pi / 2.0, 0.0)
    assert (west, east, south, north) == pytest.approx((0.16, 0.16, 0.245, 0.125))
    # A full turn sweeps the whole circle.
    assert LOADED.swept(0.0, 2.0 * math.pi) == pytest.approx((LOADED.radius,) * 4)
    # Turning from west to south swings a stack corner through due west.
    assert LOADED.swept(math.pi, math.pi / 2.0)[0] == pytest.approx(LOADED.radius)
    # From south to east it never does: the rear corner reaches furthest west.
    assert LOADED.swept(-math.pi / 2.0, math.pi / 2.0)[0] == pytest.approx(math.hypot(0.125, 0.15))


def test_a_stack_turned_near_an_edge_fits_only_through_a_small_arc() -> None:
    """ADR-047: 0.24 m from the west edge, a few degrees fit, a full turn does not."""
    near = Pose(0.24, 0.63, math.radians(-100.0))
    assert LOADED.turn_fits(near, math.radians(10.0), 3.0, 2.0)
    assert not LOADED.turn_fits(near, math.radians(-80.0), 3.0, 2.0)
    assert not LOADED.turn_fits(Pose(0.24, 0.63, 0.0), 2.0 * math.pi, 3.0, 2.0)
    assert not LOADED.turn_fits(Pose(0.1, 0.63, math.pi), 0.0, 3.0, 2.0)


def test_a_pace_caps_only_what_it_names_and_never_raises_a_limit() -> None:
    profile = MotionLimits(1.0, 3.0, 0.8, 4.0)
    assert Pace(linear_speed=0.15, linear_acceleration=2.0).limits(profile) == MotionLimits(
        0.15, 3.0, 0.8, 4.0)
    with pytest.raises(ValueError):
        Pace()
    with pytest.raises(ValueError):
        Pace(angular_speed=-1.0)
