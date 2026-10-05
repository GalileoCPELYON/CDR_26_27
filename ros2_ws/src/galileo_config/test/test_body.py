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


"""Footprints and caps the HAL publishes on robot/load (ADR-045)."""

import math

from galileo_config.body import convex_hull, Footprint, MotionLimits, rectangle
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
