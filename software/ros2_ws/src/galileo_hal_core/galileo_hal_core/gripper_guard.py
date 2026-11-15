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

"""What the gripper's own mechanics forbid, whatever board moves it (ADR-068, ADR-075)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, FrozenSet, Tuple


@dataclass(frozen=True)
class Actuated:
    """What is known of one actuator: its last command, its report, whether it moves."""

    command: float
    reported: float
    moving: bool


@dataclass(frozen=True)
class GripperGuard:
    """
    The interlocks of the drawer gripper of the CAD (ADR-068, ADR-075).

    The lower plate turns only with the drawer still at the end of its
    stroke, out of the lintel head's plane and clear of the frame, and with
    the lift still in the band where the plate clears the table and the
    350 mm: the loaded band while a circuit of the plate's own rows sucks or
    holds, the empty band otherwise. The drawer leaves the end of its stroke
    only with the plate at 0, and the lift waits for a turning plate. A
    circuit that sucks or holds keeps the lift at or under loaded_lift_max,
    so that a held stack of three stones stays under 350 mm (rules F.3), and
    no circuit starts sucking above it. Only the construction positions,
    named by the goal, take held stones higher: the strategy names them over
    a construction zone, where the rules allow it (ADR-072).
    """

    lift: str
    plate: str
    drawer: str
    turning: Tuple[float, float]
    turning_loaded: Tuple[float, float]
    loaded_lift_max: float
    circuits: Tuple[str, ...]
    plate_circuits: Tuple[str, ...]
    drawer_out: float
    lift_tolerance: float
    plate_tolerance: float
    drawer_tolerance: float
    construction: FrozenSet[str] = frozenset()

    def refusal(self, actuator: str, target: float, state: Callable[[str], Actuated],
                position: str = '') -> str:
        """
        Return why ``actuator`` may not go to ``target`` now, or an empty string.

        ``position`` is the name the goal gave, empty for a bare value.
        """
        if actuator == self.plate:
            return self._plate_refusal(target, state)
        if actuator == self.drawer:
            out = self.drawer_out - self.drawer_tolerance
            if target < out and self._turned(state(self.plate)):
                return (f'{self.drawer}: comes in from {self.drawer_out:g} m only with '
                        f'{self.plate} back at 0')
            return ''
        if actuator == self.lift:
            if state(self.plate).moving:
                return f'{self.lift}: waits for {self.plate} to stop turning'
            if (target > self.loaded_lift_max and position not in self.construction
                    and any(self._on(state(circuit)) for circuit in self.circuits)):
                return (f'{self.lift}: no higher than {self.loaded_lift_max:g} m while a '
                        'circuit sucks or holds, but to a construction position: '
                        'a held stack would pass 350 mm')
            return ''
        if actuator in self.circuits and target > 0.0:
            lift = state(self.lift)
            if max(lift.command, lift.reported) > self.loaded_lift_max + self.lift_tolerance:
                return (f'{actuator}: sucks only with {self.lift} at or under '
                        f'{self.loaded_lift_max:g} m: a held stack would pass 350 mm')
        return ''

    def _plate_refusal(self, target: float, state: Callable[[str], Actuated]) -> str:
        plate = state(self.plate)
        if abs(target - plate.reported) <= self.plate_tolerance and not plate.moving:
            return ''
        drawer = state(self.drawer)
        out = self.drawer_out - self.drawer_tolerance
        if drawer.moving or min(drawer.command, drawer.reported) < out:
            return (f'{self.plate}: turns only with {self.drawer} out at '
                    f'{self.drawer_out:g} m, clear of the lintel head and the frame')
        loaded = any(self._on(state(circuit)) for circuit in self.plate_circuits)
        low, high = self.turning_loaded if loaded else self.turning
        lift = state(self.lift)
        if lift.moving or not all(
                low - self.lift_tolerance <= value <= high + self.lift_tolerance
                for value in (lift.command, lift.reported)):
            held = 'holding stones' if loaded else 'empty'
            return (f'{self.plate}: turns {held} only with {self.lift} between '
                    f'{low:g} and {high:g} m, clear of the table and of 350 mm')
        return ''

    def _turned(self, plate: Actuated) -> bool:
        return (plate.moving or abs(plate.command) > self.plate_tolerance
                or abs(plate.reported) > self.plate_tolerance)

    @staticmethod
    def _on(circuit: Actuated) -> bool:
        # A circuit venting still holds until its valve has let the air in.
        return circuit.command > 0.0 or circuit.moving
