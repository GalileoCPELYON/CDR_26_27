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

"""Simulated mechanisms: travel at speed, jams, and the verdicts they lead to."""

from types import MappingProxyType
from typing import List, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_core.actuators import ActuatorBank, Code, Ending
from galileo_hal_sim.mechanisms import SimulatedMechanisms
import pytest

ARM = ActuatorConfig(
    feedback=True, minimum=0.0, maximum=2.0, speed=2.0, tolerance=0.05,
    initial='up', positions=MappingProxyType({'up': 1.6, 'down': 0.2}),
)
PUMP = ActuatorConfig(
    feedback=False, minimum=0.0, maximum=1.0, speed=4.0, tolerance=0.0,
    initial='idle', positions=MappingProxyType({'idle': 0.0, 'suction': 1.0}),
)


def _board() -> Tuple[ActuatorBank, SimulatedMechanisms]:
    mechanisms = SimulatedMechanisms({'arm': ARM, 'vacuum': PUMP})
    return ActuatorBank({'arm': ARM, 'vacuum': PUMP}, mechanisms), mechanisms


def _run(
    bank: ActuatorBank, mechanisms: SimulatedMechanisms, start: float, end: float,
) -> List[Ending]:
    endings, now = [], start
    mechanisms.update(now)
    while now < end:
        now += 0.02
        mechanisms.update(now)
        endings += bank.settle(now)
    return endings


def test_actuators_start_at_their_initial_position() -> None:
    _, mechanisms = _board()
    assert mechanisms.values == {'arm': 1.6, 'vacuum': 0.0}


def test_a_mechanism_moves_toward_its_command_at_its_speed() -> None:
    _, mechanisms = _board()
    mechanisms.command('arm', 0.2)
    mechanisms.advance(0.5)
    assert mechanisms.values['arm'] == pytest.approx(0.6)
    mechanisms.advance(1.0)
    assert mechanisms.values['arm'] == pytest.approx(0.2)


def test_a_closed_loop_move_is_reached_once_measured_there() -> None:
    bank, mechanisms = _board()
    move, _ = bank.start('arm', 0.2, now=0.0)
    endings = _run(bank, mechanisms, 0.0, 1.0)
    assert [(e.code, e.move) for e in endings] == [(Code.REACHED, move)]
    # 1.4 rad at 2 rad/s: reached once within tolerance, a little early.
    assert abs(endings[0].value - 0.2) <= ARM.tolerance


def test_a_closed_loop_move_waits_for_its_joint_once_the_joint_is_observed() -> None:
    # Gazebo's joint trails the ramp: reached when the joint is there, not the ramp.
    bank, mechanisms = _board()
    mechanisms.follow_joints({'arm': 'arm_joint'})
    # Not yet where the mechanism is: Gazebo has not taken the joint in hand.
    mechanisms.observe('arm_joint', 1.2)
    assert mechanisms.measure('arm') == pytest.approx(1.6)
    mechanisms.observe('arm_joint', 1.6)
    move, _ = bank.start('arm', 0.2, now=0.0)
    assert _run(bank, mechanisms, 0.0, 1.0) == [], 'the joint has not moved yet'
    mechanisms.observe('arm_joint', 0.21)
    endings = _run(bank, mechanisms, 1.0, 1.1)
    assert [(e.code, e.move) for e in endings] == [(Code.REACHED, move)]
    assert endings[0].value == pytest.approx(0.21)
    with pytest.raises(ValueError, match='unknown actuators'):
        mechanisms.follow_joints({'wheel': 'wheel_joint'})


def test_a_jammed_closed_loop_move_is_blocked_and_holds_there() -> None:
    bank, mechanisms = _board()
    mechanisms.jams['arm'] = (0.0, 1.0)
    bank.start('arm', 0.2, now=0.0)
    (ending,) = _run(bank, mechanisms, 0.0, 2.0)
    assert ending.code is Code.BLOCKED and ending.value == pytest.approx(1.0)
    assert mechanisms.commands['arm'] == pytest.approx(1.0), 'no more pushing on the jam'


def test_an_open_loop_move_is_carried_out_but_only_reported_as_commanded() -> None:
    bank, mechanisms = _board()
    bank.start('vacuum', 1.0, now=0.0)
    (ending,) = _run(bank, mechanisms, 0.0, 0.3)
    assert ending.code is Code.COMMANDED and mechanisms.values['vacuum'] == 1.0
