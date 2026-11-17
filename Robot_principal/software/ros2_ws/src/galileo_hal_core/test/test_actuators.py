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

"""Actuator verdicts over a board whose measures the test sets by hand."""

import asyncio
from types import MappingProxyType, SimpleNamespace
from typing import Any, Dict, List, Tuple

from galileo_config.configuration import ActuatorConfig
from galileo_hal_core import actuator_node
from galileo_hal_core.actuator_node import ActuatorNode
from galileo_hal_core.actuators import ActuatorBank, Code, Mechanisms
from galileo_interfaces.action import MoveActuator
from galileo_interfaces.msg import HalStatus
import pytest

ARM = ActuatorConfig(
    feedback=True, minimum=0.0, maximum=2.0, speed=2.0, tolerance=0.05,
    initial='up', positions=MappingProxyType({'up': 1.6, 'down': 0.2}),
)
PUMP = ActuatorConfig(
    feedback=False, minimum=0.0, maximum=1.0, speed=4.0, tolerance=0.0,
    initial='idle', positions=MappingProxyType({'idle': 0.0, 'suction': 1.0}),
)


class Board(Mechanisms):
    """A board that records what it is told and measures what the test says."""

    def __init__(self) -> None:
        self.measures: Dict[str, float] = {'arm': 1.6, 'vacuum': -1.0}
        self.sent: List[Tuple[str, float]] = []

    def command(self, actuator: str, target: float) -> None:
        self.sent.append((actuator, target))

    def measure(self, actuator: str) -> float:
        return self.measures[actuator]


def _bank() -> Tuple[ActuatorBank, Board]:
    board = Board()
    return ActuatorBank({'arm': ARM, 'vacuum': PUMP}, board), board


def test_codes_match_the_contract() -> None:
    for code in Code:
        assert getattr(MoveActuator.Result, code.name) == code.value


def test_closed_loop_reports_its_measure_open_loop_its_command() -> None:
    bank, board = _bank()
    assert bank.reported('arm') == 1.6
    board.measures['arm'] = 1.2
    assert bank.reported('arm') == 1.2
    # An open-loop board is never asked where it is.
    assert bank.reported('vacuum') == 0.0


def test_in_place_once_measured_at_its_command_or_travelled() -> None:
    bank, board = _bank()
    # Sagged under its weight before its first command took hold.
    board.measures['arm'] = 1.4
    assert not bank.in_place('arm')
    board.measures['arm'] = 1.58
    assert bank.in_place('arm') and bank.in_place('vacuum')
    bank.start('vacuum', 1.0, now=0.0)
    assert not bank.in_place('vacuum'), 'still travelling'
    bank.settle(0.3)
    assert bank.in_place('vacuum')


def test_named_positions_and_bounded_values_resolve_everything_else_is_refused() -> None:
    bank, _ = _bank()
    assert bank.resolve('arm', 'down', 0.0) == (0.2, 'down')
    assert bank.resolve('arm', '', 1.0)[0] == 1.0
    for actuator, position, value in (
        ('gripper', 'down', 0.0), ('arm', 'middle', 0.0), ('arm', '', 2.5),
        ('arm', '', float('nan')),
    ):
        target, reason = bank.resolve(actuator, position, value)
        assert target is None and reason, (actuator, position, value)


def test_a_closed_loop_move_is_reached_only_once_measured_there() -> None:
    bank, board = _bank()
    move, replaced = bank.start('arm', 0.2, now=0.0)
    assert replaced is None and bank.moving('arm')
    assert board.sent == [('arm', 0.2)]
    assert bank.settle(0.5) == []
    board.measures['arm'] = 0.23
    (ending,) = bank.settle(0.6)
    assert (ending.code, ending.move, ending.value) == (Code.REACHED, move, 0.23)
    assert not bank.moving('arm')


def test_a_closed_loop_move_not_measured_there_in_time_is_blocked_and_held() -> None:
    bank, board = _bank()
    bank.start('arm', 0.2, now=0.0)
    board.measures['arm'] = 1.0
    # 1.4 of travel at 2 per second, with slack and settling time.
    assert bank.settle(0.7 * 1.5 + 0.49) == []
    (ending,) = bank.settle(0.7 * 1.5 + 0.51)
    assert ending.code is Code.BLOCKED and ending.value == 1.0
    assert board.sent[-1] == ('arm', 1.0), 'no more pushing on the obstruction'


class HomingBoard(Board):
    """A board that homes the arm again on its reference, as long as the test says."""

    def __init__(self) -> None:
        super().__init__()
        self.homings: List[Tuple[str, float]] = []
        self.busy = False

    def homes(self, actuator: str) -> bool:
        return actuator == 'arm'

    def home(self, actuator: str, target: float) -> None:
        self.homings.append((actuator, target))
        self.busy = True

    def homing(self, actuator: str) -> bool:
        return actuator == 'arm' and self.busy


def test_a_homing_move_is_judged_only_once_the_homing_is_over() -> None:
    board = HomingBoard()
    bank = ActuatorBank({'arm': ARM, 'vacuum': PUMP}, board)
    board.measures['arm'] = 0.2
    move, _ = bank.start('arm', 0.2, now=0.0, home=True)
    assert board.homings == [('arm', 0.2)] and board.sent == []
    # Measured at its target already, but homing: no verdict, however long.
    assert bank.settle(0.1) == []
    assert bank.settle(30.0) == []
    board.busy = False
    (ending,) = bank.settle(30.1)
    assert ending.code is Code.REACHED and ending.move.ident == move.ident


def test_the_deadline_of_a_homing_move_counts_from_the_end_of_the_homing() -> None:
    board = HomingBoard()
    bank = ActuatorBank({'arm': ARM, 'vacuum': PUMP}, board)
    board.measures['arm'] = 1.0
    bank.start('arm', 0.2, now=0.0, home=True)
    assert bank.settle(10.0) == []
    board.busy = False
    # 0.8 of travel left at 2 per second, with slack and settling time.
    assert bank.settle(10.0 + 0.4 * 1.5 + 0.49) == []
    (ending,) = bank.settle(10.0 + 0.4 * 1.5 + 0.51)
    assert ending.code is Code.BLOCKED


def test_only_what_its_board_homes_may_be_homed() -> None:
    bank, _ = _bank()
    assert 'does not home' in bank.home_refusal('arm')
    homing = ActuatorBank({'arm': ARM, 'vacuum': PUMP}, HomingBoard())
    assert homing.home_refusal('arm') == ''
    assert 'does not home' in homing.home_refusal('vacuum')


def test_an_open_loop_move_counts_as_commanded_after_its_travel() -> None:
    bank, _ = _bank()
    bank.start('vacuum', 1.0, now=0.0)
    assert bank.settle(0.24) == [], 'the travel takes 0.25 s'
    (ending,) = bank.settle(0.26)
    assert ending.code is Code.COMMANDED and ending.value == 1.0


def test_an_open_loop_travel_starts_from_its_last_command() -> None:
    bank, _ = _bank()
    bank.start('vacuum', 1.0, now=0.0)
    bank.interrupt('armed')
    # Nothing measures the pump: it is assumed where it was last sent.
    move, _ = bank.start('vacuum', 0.0, now=1.0)
    assert move.finishes == pytest.approx(1.25)


def test_a_new_goal_preempts_the_one_before() -> None:
    bank, _ = _bank()
    first, _ = bank.start('arm', 0.2, now=0.0)
    second, replaced = bank.start('arm', 1.0, now=0.1)
    assert replaced is not None and replaced.move == first
    assert replaced.code is Code.PREEMPTED
    assert bank.commands['arm'] == 1.0 and second.ident != first.ident


def test_an_interruption_ends_every_move_holding_what_is_measured() -> None:
    bank, board = _bank()
    bank.start('arm', 0.2, now=0.0)
    bank.start('vacuum', 1.0, now=0.0)
    board.measures['arm'] = 1.3
    endings = {e.move.actuator: e for e in bank.interrupt('armed')}
    assert {e.code for e in endings.values()} == {Code.INTERRUPTED}
    assert bank.commands['arm'] == 1.3 and board.sent[-1] == ('arm', 1.3)
    # The pump command already went out: an open-loop board carries it out,
    # and moves until its travel is over.
    assert bank.commands['vacuum'] == 1.0
    assert not bank.moving('arm') and bank.moving('vacuum')
    assert bank.settle(0.24) == [] and bank.moving('vacuum')
    assert bank.settle(0.26) == [] and not bank.moving('vacuum')


def test_a_canceled_pump_vents_to_the_end_of_its_travel() -> None:
    """A row let go as the match ends still holds its stone until its valve opens."""
    bank, _ = _bank()
    bank.start('vacuum', 1.0, now=0.0)
    bank.settle(0.3)
    release, _ = bank.start('vacuum', 0.0, now=1.0)
    ending = bank.cancel(release.ident)
    assert ending is not None and ending.code is Code.CANCELED
    assert bank.commands['vacuum'] == 0.0 and bank.moving('vacuum')
    assert bank.settle(1.24) == [] and bank.moving('vacuum')
    assert bank.settle(1.26) == [] and not bank.moving('vacuum')
    # A newer goal takes over what is left of the travel.
    bank.start('vacuum', 1.0, now=2.0)
    bank.cancel(bank.start('vacuum', 0.0, now=2.1)[0].ident)
    move, _ = bank.start('vacuum', 1.0, now=2.2)
    assert bank.settle(2.46)[0].move == move and not bank.moving('vacuum')


def test_cancel_ends_only_its_own_move() -> None:
    bank, _ = _bank()
    arm, _ = bank.start('arm', 0.2, now=0.0)
    bank.start('vacuum', 1.0, now=0.0)
    ending = bank.cancel(arm.ident)
    assert ending is not None and ending.code is Code.CANCELED
    assert bank.cancel(arm.ident) is None
    assert bank.moving('vacuum')


def _refusal(**status: Any) -> str:
    fields: Dict[str, Any] = {
        'motion_permitted': False, 'inhibit_causes': [], 'emergency_stop_active': False,
        'state': HalStatus.DEGRADED, 'detail': 'withheld',
    }
    fields.update(status)
    node: Any = SimpleNamespace(_status=HalStatus(**fields), _status_received=0.0)
    return ActuatorNode._refusal(node, 0.1)


def test_perception_stops_the_base_not_the_mechanisms() -> None:
    assert _refusal(inhibit_causes=['perception']) == ''
    assert _refusal(inhibit_causes=['match', 'perception'])
    assert _refusal(inhibit_causes=['perception'], emergency_stop_active=True)
    assert _refusal(inhibit_causes=['perception'], state=HalStatus.FAULT)
    assert _refusal(motion_permitted=True, state=HalStatus.READY) == ''


def _rest_refusal(statuses: List[HalStatus], monkeypatch: pytest.MonkeyPatch,
                  drawer: bool = False) -> str:
    """Ask to switch the pump on, or move the drawer, while the HAL publishes statuses."""
    bank, _ = _bank()
    clock = [0.0]
    monkeypatch.setattr(actuator_node.time, 'monotonic', lambda: clock[0])

    def next_status() -> HalStatus:
        return statuses.pop(0) if len(statuses) > 1 else statuses[0]

    async def sleep(duration: float) -> None:
        clock[0] += duration
        node._status = next_status()

    node: Any = SimpleNamespace(_bank=bank, _status=next_status(), _sleep=sleep)
    node._at_rest = lambda: ActuatorNode._at_rest(node)
    if drawer:
        return asyncio.run(ActuatorNode._drawer_refusal(node, 'drawer'))
    return asyncio.run(ActuatorNode._pump_refusal(node, 'vacuum', True))


def _pump_refusal(statuses: List[HalStatus], monkeypatch: pytest.MonkeyPatch) -> str:
    """Ask to switch the pump on while the HAL publishes statuses, one per control period."""
    return _rest_refusal(statuses, monkeypatch)


def test_a_pump_switches_only_at_rest_and_outside_any_route(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    idle = HalStatus(motion_active=False, lease_id='')
    driving = HalStatus(motion_active=True, lease_id='route')
    between = HalStatus(motion_active=False, lease_id='route')
    assert _pump_refusal([idle], monkeypatch) == ''
    assert 'stands still' in _pump_refusal([driving], monkeypatch)
    # Between two motions of one route the base stops, the route goes on.
    assert 'outside any route' in _pump_refusal([driving, between], monkeypatch)
    # A route that ends within the wait lets the pump switch.
    assert _pump_refusal([driving, between, idle], monkeypatch) == ''


def test_the_drawer_moves_only_at_rest_and_outside_any_route(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    idle = HalStatus(motion_active=False, lease_id='')
    driving = HalStatus(motion_active=True, lease_id='route')
    between = HalStatus(motion_active=False, lease_id='route')
    assert _rest_refusal([idle], monkeypatch, drawer=True) == ''
    assert 'stands still' in _rest_refusal([driving], monkeypatch, drawer=True)
    assert 'outside any route' in _rest_refusal([driving, between], monkeypatch, drawer=True)
    assert _rest_refusal([driving, between, idle], monkeypatch, drawer=True) == ''
