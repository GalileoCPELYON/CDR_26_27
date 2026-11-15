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

"""
The actuator board seen from the Pi, against its firmware on a vcan interface (ADR-069).

On the other end of the bus is lib/core of the G0B1 firmware, compiled for
the PC (actuators_host) with the simulated mechanisms of its scenario tests:
a lift on a stepper with its bottom switch, the AX-12A, the six circuits.
Skipped when the interface or the executable is missing:

    sudo modprobe vcan
    sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
    cmake --preset host && cmake --build --preset host --target actuators_host

(from software/firmware/actuators_g0b1). GALILEO_VCAN names another interface,
GALILEO_ACTUATORS_HOST another executable.
"""

import os
from pathlib import Path
import socket
import subprocess
import time
from typing import Iterator, List, Optional, Sequence, Tuple

from galileo_can_catalog import Catalog, load_catalog
from galileo_hal_can.actuator_board import ActuatorBoard, BoardLost
from galileo_hal_can.backend import board_frames
from galileo_hal_can.mechanisms import CanMechanisms
from galileo_hal_can.transport import SocketCanTransport
from galileo_hal_core.actuators import ActuatorBank, Code, Ending
import pytest
from test_actuator_board import ACTUATORS, CIRCUIT_NAMES


CHANNEL = os.environ.get('GALILEO_VCAN', 'vcan0')
FIRMWARE = Path(os.environ.get(
    'GALILEO_ACTUATORS_HOST',
    Path(__file__).resolve().parents[4]
    / 'firmware' / 'actuators_g0b1' / 'build' / 'host' / 'host' / 'actuators_host',
))


def _missing() -> Optional[str]:
    if not hasattr(socket, 'AF_CAN'):
        return 'SocketCAN needs Linux'
    if not Path('/sys/class/net', CHANNEL).exists():
        return f'no {CHANNEL} interface (modprobe vcan, then ip link add)'
    if not FIRMWARE.is_file():
        return f'no firmware executable {FIRMWARE} (cmake --build --preset host)'
    return None


pytestmark = pytest.mark.skipif(_missing() is not None, reason=str(_missing()))


class Rig:
    """The firmware on vcan, and the Pi's side of it."""

    def __init__(self, catalog: Catalog) -> None:
        self.process = subprocess.Popen(
            [str(FIRMWARE), '--channel', CHANNEL, '--lift-mm', '12'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        time.sleep(0.3)
        self.transport = SocketCanTransport(CHANNEL, board_frames(catalog, 'actuators'))
        self.board = ActuatorBoard(catalog, self.transport)
        self.transport.start(self.board.on_frame)
        self.identity = self.board.open_link(3.0, 0.05)
        self.mechanisms = CanMechanisms(
            ACTUATORS, self.board, 'lift', 'plate', CIRCUIT_NAMES, 0.35)
        self.bank = ActuatorBank(ACTUATORS, self.mechanisms)

    def run(self, actuators: Sequence[str], timeout: float) -> List[Ending]:
        """Step as the actuator node does until every move of ``actuators`` ended."""
        endings: List[Ending] = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            now = time.monotonic()
            self.mechanisms.update(now)
            endings += self.bank.settle(now)
            if {ending.move.actuator for ending in endings} >= set(actuators):
                break
            time.sleep(0.02)
        return endings

    def move(self, actuator: str, target: float, timeout: float = 5.0) -> Tuple[Code, float]:
        self.bank.start(actuator, target, time.monotonic())
        endings = self.run([actuator], timeout)
        assert len(endings) == 1, endings
        return endings[0].code, endings[0].value

    def close(self) -> None:
        self.transport.close()
        self.process.terminate()
        self.process.wait(5.0)


@pytest.fixture
def rig() -> Iterator[Rig]:
    subject = Rig(load_catalog())
    try:
        yield subject
    finally:
        subject.close()


def test_link_and_identity(rig: Rig) -> None:
    assert rig.identity.fingerprint == load_catalog().fingerprint
    # Never homed: never in place, the match would not arm.
    assert not rig.bank.in_place('lift')


def test_lift_homes_and_plate_turns(rig: Rig) -> None:
    code, value = rig.move('lift', 0.01)
    assert code is Code.REACHED and abs(value - 0.01) <= ACTUATORS['lift'].tolerance
    code, value = rig.move('plate', 1.5708)
    assert code is Code.REACHED and abs(value - 1.5708) <= ACTUATORS['plate'].tolerance
    code, _ = rig.move('lift', 0.05)
    assert code is Code.REACHED
    assert rig.bank.in_place('lift') and rig.bank.in_place('plate')


def test_circuits_and_a_silent_pi(rig: Rig) -> None:
    for name in CIRCUIT_NAMES:
        rig.bank.start(name, 1.0, time.monotonic())
    endings = rig.run(CIRCUIT_NAMES, 2.0)
    assert [ending.code for ending in endings] == [Code.COMMANDED] * len(CIRCUIT_NAMES)
    rig.run([], 0.6)
    assert set(rig.board.applied().values()) == {'suction'}
    # The Pi falls silent: the board closes the link and holds, pumps off.
    time.sleep(0.8)
    with pytest.raises(BoardLost, match='closed the link'):
        rig.run([], 0.5)
