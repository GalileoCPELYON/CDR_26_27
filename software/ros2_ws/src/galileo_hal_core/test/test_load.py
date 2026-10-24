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


"""What the pumps tell of the load, and what the drive must then respect (ADR-047)."""

from galileo_config.body import Footprint, MotionLimits, rectangle
from galileo_hal_core.load import LoadTracker, pumps_hold
from galileo_interfaces.msg import LoadState
import pytest

EMPTY = Footprint(rectangle(0.125, 0.125, 0.15))
LOADED = Footprint(rectangle(0.245, 0.125, 0.16))
NOMINAL = MotionLimits(0.4, 2.0, 0.8, 4.0)
CARRYING = MotionLimits(0.2, 1.0, 0.4, 2.0)
PUMPS = ('low', 'high')


def test_a_pump_on_or_still_moving_may_hold_a_stone() -> None:
    assert pumps_hold([('low', 0.0, False), ('high', 0.0, False), ('lift', 0.02, True)],
                      PUMPS) is False
    assert pumps_hold([('low', 1.0, False), ('high', 0.0, False)], PUMPS) is True
    # Venting: commanded off, the valve not yet open.
    assert pumps_hold([('low', 0.0, True), ('high', 0.0, False)], PUMPS) is True
    assert pumps_hold([('low', 0.0, False)], PUMPS) is None


def test_unknown_counts_as_carrying_until_the_pumps_are_heard() -> None:
    tracker = LoadTracker(PUMPS, EMPTY, LOADED, CARRYING)
    assert tracker.state == LoadState.UNKNOWN
    assert tracker.body(NOMINAL).footprint == LOADED
    assert not tracker.observe([('low', 1.0, False)])
    assert tracker.observe([('low', 0.0, False), ('high', 0.0, False)])
    body = tracker.body(NOMINAL)
    assert (body.state, body.footprint, body.limits) == (LoadState.EMPTY, EMPTY, NOMINAL)
    assert tracker.observe([('low', 0.0, False), ('high', 1.0, False)])
    body = tracker.body(MotionLimits(0.15, 2.0, 0.8, 4.0))
    assert body.limits == MotionLimits(0.15, 1.0, 0.4, 2.0)
    assert tracker.revision == 2
    assert not tracker.observe([('low', 1.0, False), ('high', 1.0, False)])


def test_a_robot_without_a_gripper_never_carries() -> None:
    tracker = LoadTracker((), EMPTY, EMPTY, None)
    assert tracker.state == LoadState.EMPTY
    assert not tracker.observe([])
    with pytest.raises(ValueError, match='caps'):
        LoadTracker(PUMPS, EMPTY, LOADED, None)
    with pytest.raises(ValueError, match='contain'):
        LoadTracker(PUMPS, LOADED, EMPTY, CARRYING)


def test_a_pump_on_its_way_leaves_the_load_settling() -> None:
    tracker = LoadTracker(PUMPS, EMPTY, LOADED, CARRYING)
    tracker.observe([('low', 1.0, False), ('high', 0.0, False)])
    assert tracker.state == LoadState.CARRYING and not tracker.settling
    assert not tracker.observe([('low', 0.0, True), ('high', 0.0, False), ('lift', 0.0, True)])
    assert tracker.settling
    assert tracker.observe([('low', 0.0, False), ('high', 0.0, False), ('lift', 0.0, True)])
    assert tracker.state == LoadState.EMPTY and not tracker.settling
