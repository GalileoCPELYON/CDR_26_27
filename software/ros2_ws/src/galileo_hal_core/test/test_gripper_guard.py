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

"""The interlocks of the gripper of the CAD (ADR-068)."""

from typing import Dict

from galileo_hal_core.gripper_guard import Actuated, GripperGuard
import pytest


GUARD = GripperGuard(
    lift='lift', plate='plate', turning=(0.004, 0.016), loaded_lift_max=0.018,
    circuits=('vacuum_low_left', 'vacuum_low_right'), lift_tolerance=0.002,
    plate_tolerance=0.03, construction=frozenset({'lintel'}),
)


def _state(**values: float) -> Dict[str, Actuated]:
    state = {name: Actuated(0.0, 0.0, False)
             for name in ('lift', 'plate', 'vacuum_low_left', 'vacuum_low_right')}
    for name, value in values.items():
        state[name] = Actuated(value, value, False)
    return state


def test_the_plate_turns_only_in_the_turning_band() -> None:
    assert 'turns only' in GUARD.refusal('plate', 1.5708, _state(lift=0.0).__getitem__)
    assert 'turns only' in GUARD.refusal('plate', 1.5708, _state(lift=0.05).__getitem__)
    assert GUARD.refusal('plate', 1.5708, _state(lift=0.01).__getitem__) == ''
    moving = _state(lift=0.01)
    moving['lift'] = Actuated(0.01, 0.005, True)
    assert 'turns only' in GUARD.refusal('plate', 1.5708, moving.__getitem__)
    # Staying where it is needs no band.
    assert GUARD.refusal('plate', 0.0, _state(lift=0.05).__getitem__) == ''


def test_the_lift_keeps_a_turned_plate_in_the_band() -> None:
    turned = _state(lift=0.01, plate=1.5708)
    assert 'back at 0' in GUARD.refusal('lift', 0.0, turned.__getitem__)
    assert GUARD.refusal('lift', 0.015, turned.__getitem__) == ''
    assert GUARD.refusal('lift', 0.05, _state(lift=0.01).__getitem__) == ''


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
