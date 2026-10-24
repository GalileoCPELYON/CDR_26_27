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
from galileo_hal_core.load import LoadTracker, pumps_hold, Reach
from galileo_interfaces.msg import LoadState
import pytest

EMPTY = Footprint(rectangle(0.125, 0.125, 0.15))
LOADED = Footprint(rectangle(0.245, 0.125, 0.16))
REACHING = Footprint(rectangle(0.365, 0.125, 0.16))
NOMINAL = MotionLimits(0.4, 2.0, 0.8, 4.0)
CARRYING = MotionLimits(0.2, 1.0, 0.4, 2.0)
PUMPS = ('low', 'high')
SLIDE = Reach('slide', 0.06, REACHING)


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


def test_a_robot_without_a_head_never_reaches() -> None:
    tracker = LoadTracker(PUMPS, EMPTY, LOADED, CARRYING)
    tracker.observe([('low', 1.0, False), ('high', 0.0, False), ('slide', 0.12, False)])
    assert not tracker.reaching
    assert tracker.body(NOMINAL).footprint == LOADED


def test_a_load_reaches_while_the_head_is_out_or_not_yet_measured() -> None:
    tracker = LoadTracker(PUMPS, EMPTY, LOADED, CARRYING, SLIDE)
    # Pumps and slide unheard: a stone may hang on the plate, ahead of it too.
    assert tracker.state == LoadState.UNKNOWN and tracker.reaching
    assert tracker.body(NOMINAL).footprint == REACHING
    # Heard empty: the robot alone, whatever the slide.
    assert tracker.observe([('low', 0.0, False), ('high', 0.0, False), ('slide', 0.12, False)])
    assert (tracker.state, tracker.body(NOMINAL).footprint) == (LoadState.EMPTY, EMPTY)
    assert not tracker.reaching
    # Holding with the head out, then in, then out again: each change is a revision.
    assert tracker.observe([('low', 1.0, False), ('high', 0.0, False), ('slide', 0.12, False)])
    assert tracker.reaching and tracker.body(NOMINAL).footprint == REACHING
    assert tracker.observe([('low', 1.0, False), ('high', 0.0, False), ('slide', 0.0, False)])
    body = tracker.body(NOMINAL)
    assert (body.state, body.footprint, body.limits) == (LoadState.CARRYING, LOADED, CARRYING)
    assert tracker.observe([('low', 1.0, False), ('high', 0.0, False), ('slide', 0.07, False)])
    assert tracker.reaching
    assert tracker.revision == 4
    # Moving without crossing the threshold, or reporting again, changes nothing.
    assert not tracker.observe([('low', 1.0, False), ('high', 0.0, False), ('slide', 0.1, True)])
    assert tracker.revision == 4


def test_the_threshold_itself_is_not_yet_reaching() -> None:
    tracker = LoadTracker(PUMPS, EMPTY, LOADED, CARRYING, SLIDE)
    tracker.observe([('low', 1.0, False), ('high', 0.0, False), ('slide', 0.06, False)])
    assert not tracker.reaching


def test_a_slide_alone_changes_nothing_until_the_pumps_are_heard() -> None:
    tracker = LoadTracker(PUMPS, EMPTY, LOADED, CARRYING, SLIDE)
    assert tracker.observe([('slide', 0.0, False)])
    assert tracker.state == LoadState.UNKNOWN
    assert tracker.body(NOMINAL).footprint == LOADED
    assert not tracker.observe([('slide', 0.0, False)])


def test_the_reaching_footprint_must_contain_the_loaded_one() -> None:
    with pytest.raises(ValueError, match='reaching'):
        LoadTracker(PUMPS, EMPTY, LOADED, CARRYING, Reach('slide', 0.06, EMPTY))
