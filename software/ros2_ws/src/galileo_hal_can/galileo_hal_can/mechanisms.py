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

"""The actuator board over SocketCAN, below MoveActuator (ADR-033, ADR-034, ADR-069)."""

from __future__ import annotations

import time
from typing import Dict, Mapping, Sequence

from galileo_config.configuration import ActuatorConfig
from galileo_hal_can.actuator_board import ActuatorBoard, BoardLost, circuit_mode, CIRCUITS
from galileo_hal_core.actuators import Mechanisms


# What a circuit's mode reads back as, in the actuator's 0-to-1 unit.
MODE_VALUES = {'release': 0.0, 'hold': 0.5, 'suction': 1.0}


class CanMechanisms(Mechanisms):
    """
    The lift, the plate and the six suction circuits of robot.yaml, on the actuator board.

    The lift is measured once homed, counted from its bottom switch; until
    then, and before the board first reports, it reads at the top of its
    stroke: unknown is the worst case for the gripper's interlocks, and
    never in place, so the match does not arm on a lift nobody homed. The
    plate reads where the AX-12A says, at its far end before it says. The
    circuits are commanded, not measured (ADR-068). A lost board ends the
    node: nothing it holds is known any more.
    """

    def __init__(
        self,
        actuators: Mapping[str, ActuatorConfig],
        board: ActuatorBoard,
        lift: str,
        plate: str,
        circuits: Sequence[str],
        heartbeat_timeout: float,
    ) -> None:
        if len(circuits) != len(CIRCUITS):
            raise ValueError(
                f'the actuator board carries {len(CIRCUITS)} suction circuits, '
                f'load.vacuums names {len(circuits)}')
        carried = {lift, plate, *circuits}
        if set(actuators) != carried or len(carried) != 2 + len(CIRCUITS):
            raise ValueError(
                f'the actuator board carries the lift, the plate and six circuits: '
                f'robot.yaml has {sorted(actuators)}')
        if not actuators[lift].feedback or not actuators[plate].feedback:
            raise ValueError('the lift and the plate are measured by the actuator board')
        if any(actuators[name].feedback for name in circuits):
            raise ValueError('the suction circuits are commanded, never measured (ADR-068)')
        self._configs = dict(actuators)
        self._board = board
        self._lift = lift
        self._plate = plate
        # Bottom to top, left then right: V1 to V6 (robot.gripper.rows).
        self._circuits: Dict[str, str] = dict(zip(circuits, CIRCUITS))
        self._heartbeat_timeout = heartbeat_timeout

    def command(self, actuator: str, target: float) -> None:
        """Send ``actuator`` toward ``target``."""
        if actuator == self._lift:
            self._board.lift_to(target)
        elif actuator == self._plate:
            self._board.plate_to(target)
        else:
            self._board.circuit(self._circuits[actuator], circuit_mode(target))

    def homes(self, actuator: str) -> bool:
        """Return whether the board homes ``actuator`` again: the lift, on its bottom switch."""
        return actuator == self._lift

    def home(self, actuator: str, target: float) -> None:
        """Home the lift again on its bottom switch, then send it to ``target``."""
        if actuator != self._lift:
            raise ValueError(f'the actuator board homes only {self._lift}, not {actuator}')
        self._board.lift_to(target, home=True)

    def homing(self, actuator: str) -> bool:
        """Return whether the lift's homing asked for is not over yet."""
        return actuator == self._lift and self._board.lift_homing()

    def measure(self, actuator: str) -> float:
        """Return where the board measures ``actuator``."""
        if actuator == self._lift:
            lift = self._board.lift()
            if lift is None or 'homed' not in lift.status:
                return self._configs[actuator].maximum
            return lift.position
        if actuator == self._plate:
            plate = self._board.plate()
            if plate is None or 'online' not in plate.status:
                return self._configs[actuator].maximum
            return plate.position
        mode = self._board.applied().get(self._circuits[actuator], 'release')
        return MODE_VALUES[mode]

    def update(self, now: float) -> None:
        """Check the board answers, and repeat what it has not taken yet."""
        steady = time.monotonic()
        lost = self._board.check(steady, self._heartbeat_timeout)
        if lost is not None:
            raise BoardLost(lost)
        self._board.update(steady)
