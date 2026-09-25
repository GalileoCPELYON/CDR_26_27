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

"""Simulated actuators: targets, travel, verdicts and holds, without ROS."""

from types import MappingProxyType

from galileo_config.configuration import ActuatorConfig
from galileo_hal_sim.actuators import ActuatorBank, Code
from galileo_interfaces.action import MoveActuator
import pytest

ARM = ActuatorConfig(
    feedback=True, minimum=0.0, maximum=2.0, speed=2.0, tolerance=0.05,
    initial='haut', positions=MappingProxyType({'haut': 1.6, 'bas': 0.2}),
)
PUMP = ActuatorConfig(
    feedback=False, minimum=0.0, maximum=1.0, speed=4.0, tolerance=0.0,
    initial='arret', positions=MappingProxyType({'arret': 0.0, 'aspire': 1.0}),
)


def _bank() -> ActuatorBank:
    return ActuatorBank({'bras': ARM, 'ventouse': PUMP})


def _run(bank: ActuatorBank, start: float, end: float, step: float = 0.02) -> list:
    endings, now = [], start
    while now < end:
        now += step
        bank.advance(step)
        endings += bank.settle(now)
    return endings


def test_codes_match_the_contract() -> None:
    for code in Code:
        assert getattr(MoveActuator.Result, code.name) == code.value


def test_actuators_start_at_their_initial_position() -> None:
    bank = _bank()
    assert bank.values == {'bras': 1.6, 'ventouse': 0.0}


def test_named_positions_and_bounded_values_resolve_everything_else_is_refused() -> None:
    bank = _bank()
    assert bank.resolve('bras', 'bas', 0.0) == (0.2, 'bas')
    assert bank.resolve('bras', '', 1.0)[0] == 1.0
    for actuator, position, value in (
        ('pince', 'bas', 0.0), ('bras', 'milieu', 0.0), ('bras', '', 2.5),
        ('bras', '', float('nan')),
    ):
        target, reason = bank.resolve(actuator, position, value)
        assert target is None and reason, (actuator, position, value)


def test_a_closed_loop_move_is_reached_once_measured_there() -> None:
    bank = _bank()
    move, replaced = bank.start('bras', 0.2, now=0.0)
    assert replaced is None and bank.moving('bras')
    endings = _run(bank, 0.0, 1.0)
    assert [(e.code, e.move) for e in endings] == [(Code.REACHED, move)]
    # 1.4 rad at 2 rad/s: reached once within tolerance, a little early.
    assert abs(endings[0].value - 0.2) <= ARM.tolerance
    assert not bank.moving('bras')


def test_an_open_loop_move_counts_as_commanded_after_its_travel() -> None:
    bank = _bank()
    bank.start('ventouse', 1.0, now=0.0)
    assert _run(bank, 0.0, 0.2) == [], 'the travel takes 0.25 s'
    (ending,) = _run(bank, 0.2, 0.3)
    assert ending.code is Code.COMMANDED and ending.value == 1.0


def test_a_jammed_closed_loop_move_is_blocked_and_holds_there() -> None:
    bank = _bank()
    bank.jams['bras'] = (0.0, 1.0)
    bank.start('bras', 0.2, now=0.0)
    (ending,) = _run(bank, 0.0, 2.0)
    assert ending.code is Code.BLOCKED and ending.value == pytest.approx(1.0)
    assert bank.commands['bras'] == pytest.approx(1.0), 'no more pushing on the jam'


def test_a_new_goal_preempts_the_one_before() -> None:
    bank = _bank()
    first, _ = bank.start('bras', 0.2, now=0.0)
    second, replaced = bank.start('bras', 1.0, now=0.1)
    assert replaced is not None and replaced.move == first
    assert replaced.code is Code.PREEMPTED
    assert bank.commands['bras'] == 1.0 and second.ident != first.ident


def test_an_interruption_ends_every_move_holding_what_is_measured() -> None:
    bank = _bank()
    bank.start('bras', 0.2, now=0.0)
    bank.start('ventouse', 1.0, now=0.0)
    _run(bank, 0.0, 0.1)
    endings = {e.move.actuator: e for e in bank.interrupt('armed')}
    assert {e.code for e in endings.values()} == {Code.INTERRUPTED}
    assert bank.commands['bras'] == pytest.approx(bank.values['bras'])
    # The pump command already went out: an open-loop board carries it out.
    assert bank.commands['ventouse'] == 1.0
    assert not bank.moving('bras') and not bank.moving('ventouse')


def test_cancel_ends_only_its_own_move() -> None:
    bank = _bank()
    arm, _ = bank.start('bras', 0.2, now=0.0)
    bank.start('ventouse', 1.0, now=0.0)
    ending = bank.cancel(arm.ident)
    assert ending is not None and ending.code is Code.CANCELED
    assert bank.cancel(arm.ident) is None
    assert bank.moving('ventouse')
