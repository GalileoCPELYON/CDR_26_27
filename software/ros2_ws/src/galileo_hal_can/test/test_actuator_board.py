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

"""The actuator board seen from the Pi, against a fake board that speaks the catalogue."""

import time
from typing import Callable, Dict, Iterator

from fake_actuator_board import FakeActuatorBoard, HOMING
from fake_board import LoopbackBus
from galileo_can_catalog import Catalog, load_catalog
from galileo_config.configuration import ActuatorConfig
from galileo_hal_can.actuator_board import (
    ActuatorBoard, BoardLost, circuit_mode, CIRCUITS, LinkError, VACUUM_PERIOD,
)
from galileo_hal_can.mechanisms import CanMechanisms
from galileo_hal_core.actuators import ActuatorBank, Code
import pytest


TIMEOUT = 1.0
RETRY = 0.05
HEARTBEAT = 0.35
CIRCUIT_NAMES = tuple(f'vacuum_{row}_{side}' for row in ('low', 'middle', 'high')
                      for side in ('left', 'right'))
ACTUATORS: Dict[str, ActuatorConfig] = {
    'lift': ActuatorConfig(feedback=True, minimum=0.0, maximum=0.05, speed=0.05,
                           tolerance=0.002, initial='down',
                           positions={'down': 0.0, 'rotate': 0.01, 'up': 0.05}),
    'plate': ActuatorConfig(feedback=True, minimum=0.0, maximum=1.5708, speed=3.0,
                            tolerance=0.03, initial='horizontal',
                            positions={'horizontal': 0.0, 'vertical': 1.5708}),
    **{name: ActuatorConfig(feedback=False, minimum=0.0, maximum=1.0, speed=4.0,
                            tolerance=0.0, initial='release',
                            positions={'release': 0.0, 'hold': 0.5, 'suction': 1.0})
       for name in CIRCUIT_NAMES},
}


class Link:
    """A Pi-side actuator board and a fake one joined by the loopback bus."""

    def __init__(self, catalog: Catalog, fingerprint: int = 0) -> None:
        self.catalog = catalog
        self.bus = LoopbackBus()
        self.fake = FakeActuatorBoard(catalog, self.bus.board, fingerprint=fingerprint or None)
        self.board = ActuatorBoard(catalog, self.bus.pi)
        self.bus.pi.start(self.board.on_frame)

    def run(self, seconds: float, step: Callable[[float], None]) -> None:
        """Call ``step`` every 20 ms, as the actuator node does."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            step(time.monotonic())
            time.sleep(0.02)

    def close(self) -> None:
        self.fake.close()
        self.bus.pi.close()


@pytest.fixture(scope='module')
def catalog() -> Catalog:
    return load_catalog()


@pytest.fixture
def link(catalog: Catalog) -> Iterator[Link]:
    subject = Link(catalog)
    subject.board.open_link(TIMEOUT, RETRY)
    try:
        yield subject
    finally:
        subject.close()


def mechanisms(link: Link) -> CanMechanisms:
    return CanMechanisms(ACTUATORS, link.board, 'lift', 'plate', CIRCUIT_NAMES, HEARTBEAT)


def test_link_opens_only_with_the_same_catalogue(catalog: Catalog) -> None:
    subject = Link(catalog, fingerprint=catalog.fingerprint ^ 1)
    try:
        with pytest.raises(LinkError, match='catalog_mismatch'):
            subject.board.open_link(TIMEOUT, RETRY)
    finally:
        subject.close()


def test_silent_board_refuses_the_start(catalog: Catalog) -> None:
    subject = Link(catalog)
    subject.fake.silent = True
    subject.bus.drop = lambda side, frame: side == 'board'
    try:
        with pytest.raises(LinkError, match='did not answer'):
            subject.board.open_link(0.3, RETRY)
    finally:
        subject.close()


def test_vacuum_set_keeps_the_link_open(link: Link) -> None:
    link.run(1.2, link.board.update)
    assert link.fake.link_open
    sent = link.bus.sent(link.catalog, 'pi', 'vacuum_set')
    # One at the link's opening, then one every period.
    assert len(sent) >= 1.2 / VACUUM_PERIOD - 1
    assert link.board.check(time.monotonic(), HEARTBEAT) is None


def test_lift_homes_then_reaches_its_set_point(link: Link) -> None:
    subject = mechanisms(link)
    # Not homed: unknown, read at the top of the stroke.
    assert subject.measure('lift') == pytest.approx(0.05)
    bank = ActuatorBank(ACTUATORS, subject)
    move, _ = bank.start('lift', 0.01, time.monotonic())
    endings = []

    def step(now: float) -> None:
        subject.update(now)
        endings.extend(bank.settle(now))

    link.run(HOMING + 0.6, step)
    assert [ending.code for ending in endings] == [Code.REACHED]
    assert subject.measure('lift') == pytest.approx(0.01, abs=1e-4)


def test_a_homed_lift_homes_again_when_asked_and_only_then(link: Link) -> None:
    subject = mechanisms(link)
    bank = ActuatorBank(ACTUATORS, subject)
    endings = []

    def step(now: float) -> None:
        subject.update(now)
        endings.extend(bank.settle(now))

    bank.start('lift', 0.0, time.monotonic())
    link.run(HOMING + 0.4, step)
    assert [ending.code for ending in endings] == [Code.REACHED]
    # Already where the goal sends it: measured there, yet not reached until
    # the board has homed again.
    started = time.monotonic()
    assert bank.home_refusal('lift') == ''
    bank.start('lift', 0.0, started, home=True)
    assert subject.homing('lift')
    link.run(HOMING + 0.4, step)
    assert [ending.code for ending in endings] == [Code.REACHED, Code.REACHED]
    assert link.fake.homings == 1
    assert not subject.homing('lift')
    # The homing took its time: the verdict waited for it.
    assert len(link.bus.sent(link.catalog, 'pi', 'lift_target')) >= 2
    # Repeated afterwards, the set-point carries the same count: nothing homes.
    homed_at = link.fake.received['lift_target']
    bank.start('lift', 0.01, time.monotonic())
    link.run(0.6, step)
    assert link.fake.homings == 1 and link.fake.homed
    assert link.fake.received['lift_target'] > homed_at


def test_only_the_lift_homes(link: Link) -> None:
    bank = ActuatorBank(ACTUATORS, mechanisms(link))
    assert 'does not home' in bank.home_refusal('plate')
    assert 'does not home' in bank.home_refusal('vacuum_low_left')


def test_a_lost_set_point_is_sent_again(link: Link) -> None:
    link.fake.deaf_once['plate_target'] = 1
    link.board.plate_to(1.0)
    link.run(0.8, link.board.update)
    assert link.fake.plate_target == pytest.approx(1.0, abs=1e-4)
    plate = link.board.plate()
    assert plate is not None
    assert plate.position == pytest.approx(1.0, abs=1e-3)
    # Echoed, it is not repeated any more.
    count = link.fake.received['plate_target']
    link.run(0.4, link.board.update)
    assert link.fake.received['plate_target'] == count


def test_lift_at_fault_is_not_retried_by_repetition(link: Link) -> None:
    link.fake.switch_fault = True
    link.board.lift_to(0.02)
    link.run(0.6, link.board.update)
    assert link.fake.received['lift_target'] == 1


def test_circuits_go_out_together_and_read_back(link: Link) -> None:
    subject = mechanisms(link)
    subject.command('vacuum_middle_right', 1.0)
    subject.command('vacuum_low_left', 0.5)
    link.run(0.3, subject.update)
    assert link.fake.modes['middle_right'] == 'suction'
    assert link.fake.modes['low_left'] == 'hold'
    assert link.fake.modes['high_left'] == 'release'
    assert subject.measure('vacuum_middle_right') == 1.0


def test_circuit_modes_follow_the_simulations_thresholds() -> None:
    assert [circuit_mode(v) for v in (0.0, 0.24, 0.25, 0.5, 0.74, 0.75, 1.0)] == [
        'release', 'release', 'hold', 'hold', 'hold', 'suction', 'suction']


def test_restarted_board_is_lost(link: Link) -> None:
    subject = mechanisms(link)
    link.run(0.2, subject.update)
    link.fake.reboot()
    with pytest.raises(BoardLost, match='restarted'):
        link.run(0.5, subject.update)


def test_silent_board_is_lost(link: Link) -> None:
    subject = mechanisms(link)
    link.run(0.2, subject.update)
    link.fake.silent = True
    with pytest.raises(BoardLost, match='silent'):
        link.run(1.0, subject.update)


def test_link_closed_by_the_board_is_lost(link: Link) -> None:
    subject = mechanisms(link)
    # The Pi stops repeating vacuum_set: the board closes the link.
    time.sleep(0.8)
    with pytest.raises(BoardLost, match='closed the link'):
        link.run(0.3, subject.update)
    assert link.fake.modes == dict.fromkeys(CIRCUITS, 'release')


def test_the_board_carries_exactly_robot_yamls_actuators(link: Link) -> None:
    with pytest.raises(ValueError, match='carries 6 suction circuits'):
        CanMechanisms(ACTUATORS, link.board, 'lift', 'plate', CIRCUIT_NAMES[:4], HEARTBEAT)
    extra = dict(ACTUATORS, grail_lift=ACTUATORS['lift'])
    with pytest.raises(ValueError, match='carries the lift'):
        CanMechanisms(extra, link.board, 'lift', 'plate', CIRCUIT_NAMES, HEARTBEAT)
