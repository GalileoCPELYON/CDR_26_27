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

"""The interlocks of the drawer gripper of the CAD (ADR-068, ADR-075)."""

from typing import Dict

from galileo_hal_core.gripper_guard import Actuated, GripperGuard
import pytest


GUARD = GripperGuard(
    lift='lift', plate='plate', drawer='drawer', turning=(0.038, 0.093),
    turning_loaded=(0.082, 0.093), loaded_lift_max=0.018,
    circuits=('vacuum_low_left', 'vacuum_low_right', 'vacuum_high_left'),
    plate_circuits=('vacuum_low_left', 'vacuum_low_right'), drawer_out=0.14,
    lift_tolerance=0.002, plate_tolerance=0.03, drawer_tolerance=0.002,
    construction=frozenset({'lintel'}),
)


def _state(**values: float) -> Dict[str, Actuated]:
    state = {name: Actuated(0.0, 0.0, False)
             for name in ('lift', 'plate', 'drawer', 'vacuum_low_left', 'vacuum_low_right',
                          'vacuum_high_left')}
    for name, value in values.items():
        state[name] = Actuated(value, value, False)
    return state


def test_the_plate_turns_only_with_the_drawer_out() -> None:
    assert 'drawer out' in GUARD.refusal('plate', 1.5708, _state(lift=0.05).__getitem__)
    assert 'drawer out' in GUARD.refusal(
        'plate', 1.5708, _state(lift=0.05, drawer=0.1).__getitem__)
    assert GUARD.refusal('plate', 1.5708, _state(lift=0.05, drawer=0.14).__getitem__) == ''
    sliding = _state(lift=0.05)
    sliding['drawer'] = Actuated(0.14, 0.139, True)
    assert 'drawer out' in GUARD.refusal('plate', 1.5708, sliding.__getitem__)
    # Staying where it is needs nothing.
    assert GUARD.refusal('plate', 0.0, _state().__getitem__) == ''


def test_the_plate_turns_only_in_the_band_that_applies() -> None:
    assert 'empty only' in GUARD.refusal(
        'plate', 1.5708, _state(lift=0.03, drawer=0.14).__getitem__)
    assert 'empty only' in GUARD.refusal(
        'plate', 1.5708, _state(lift=0.1, drawer=0.14).__getitem__)
    moving = _state(drawer=0.14)
    moving['lift'] = Actuated(0.05, 0.04, True)
    assert 'empty only' in GUARD.refusal('plate', 1.5708, moving.__getitem__)
    # Holding the pair on its own rows, the narrower band.
    pair = _state(lift=0.05, drawer=0.14, vacuum_low_left=1.0)
    assert 'holding stones' in GUARD.refusal('plate', 1.5708, pair.__getitem__)
    pair = _state(lift=0.087, drawer=0.14, vacuum_low_left=1.0)
    assert GUARD.refusal('plate', 1.5708, pair.__getitem__) == ''
    # The lintel head's row alone leaves the plate empty.
    lintel = _state(lift=0.05, drawer=0.14, vacuum_high_left=0.5)
    assert GUARD.refusal('plate', 0.0, _state(lift=0.05, drawer=0.14, plate=1.5708,
                                              vacuum_high_left=0.5).__getitem__) == ''
    assert GUARD.refusal('plate', 1.5708, lintel.__getitem__) == ''


def test_the_drawer_comes_in_only_with_the_plate_at_0() -> None:
    turned = _state(lift=0.05, drawer=0.14, plate=1.5708)
    assert 'back at 0' in GUARD.refusal('drawer', 0.0, turned.__getitem__)
    assert GUARD.refusal('drawer', 0.14, turned.__getitem__) == ''
    assert GUARD.refusal('drawer', 0.0, _state(drawer=0.14).__getitem__) == ''
    turning = _state(drawer=0.14)
    turning['plate'] = Actuated(0.0, 0.5, True)
    assert 'back at 0' in GUARD.refusal('drawer', 0.0, turning.__getitem__)


def test_the_lift_waits_for_a_turning_plate() -> None:
    turning = _state(lift=0.087, drawer=0.14)
    turning['plate'] = Actuated(1.5708, 0.5, True)
    assert 'stop turning' in GUARD.refusal('lift', 0.0, turning.__getitem__)
    # Turned and still, the plate is ahead of the frame: the lift sets the
    # pillars down.
    turned = _state(lift=0.087, drawer=0.14, plate=1.5708)
    assert GUARD.refusal('lift', 0.0, turned.__getitem__) == ''


@pytest.mark.parametrize('circuit', [1.0, 0.5])
def test_a_held_stack_stays_under_350_mm(circuit: float) -> None:
    holding = _state(vacuum_low_left=circuit)
    assert '350 mm' in GUARD.refusal('lift', 0.05, holding.__getitem__)
    assert GUARD.refusal('lift', 0.015, holding.__getitem__) == ''
    venting = _state()
    venting['vacuum_low_right'] = Actuated(0.0, 0.0, True)
    assert '350 mm' in GUARD.refusal('lift', 0.05, venting.__getitem__)


def test_no_circuit_sucks_above_the_loaded_lift() -> None:
    high = _state(lift=0.05)
    assert '350 mm' in GUARD.refusal('vacuum_low_left', 1.0, high.__getitem__)
    assert GUARD.refusal('vacuum_low_left', 0.0, high.__getitem__) == ''
    assert GUARD.refusal('vacuum_low_left', 1.0, _state(lift=0.015).__getitem__) == ''


def test_a_construction_position_takes_held_stones_higher() -> None:
    holding = _state(vacuum_low_left=1.0)
    # By its name only: the same height as a bare value stays refused.
    assert GUARD.refusal('lift', 0.05, holding.__getitem__, 'lintel') == ''
    assert '350 mm' in GUARD.refusal('lift', 0.05, holding.__getitem__, 'up')
    assert '350 mm' in GUARD.refusal('lift', 0.05, holding.__getitem__)
    # It lifts nothing else: no circuit starts sucking up there.
    high = _state(lift=0.05)
    assert '350 mm' in GUARD.refusal('vacuum_low_left', 1.0, high.__getitem__, 'suction')
