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

"""What the gripper's own mechanics forbid, whatever board moves it (ADR-068)."""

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
    The interlocks of the gripper of the CAD (ADR-068).

    The plate turns only with the lift in its turning band, where the AX-12
    clears the frame; the lift leaves that band only with the plate at 0. A
    circuit that sucks or holds keeps the lift at or under loaded_lift_max,
    so that a held stack of three stones stays under 350 mm (rules F.3), and
    no circuit starts sucking above it. Only the construction positions,
    named by the goal, take held stones higher: the strategy names them over
    a construction zone, where the rules allow it (ADR-072).
    """

    lift: str
    plate: str
    turning: Tuple[float, float]
    loaded_lift_max: float
    circuits: Tuple[str, ...]
    lift_tolerance: float
    plate_tolerance: float
    construction: FrozenSet[str] = frozenset()

    def refusal(self, actuator: str, target: float, state: Callable[[str], Actuated],
                position: str = '') -> str:
        """
        Return why ``actuator`` may not go to ``target`` now, or an empty string.

        ``position`` is the name the goal gave, empty for a bare value.
        """
        low, high = self.turning
        if actuator == self.plate:
            plate = state(self.plate)
            if abs(target - plate.reported) <= self.plate_tolerance and not plate.moving:
                return ''
            lift = state(self.lift)
            if lift.moving or not all(
                    low - self.lift_tolerance <= value <= high + self.lift_tolerance
                    for value in (lift.command, lift.reported)):
                return (f'{self.plate}: turns only with {self.lift} between '
                        f'{low:g} and {high:g} m, where the plate clears the frame')
            return ''
        if actuator == self.lift:
            plate = state(self.plate)
            turned = (plate.moving or abs(plate.command) > self.plate_tolerance
                      or abs(plate.reported) > self.plate_tolerance)
            if turned and not low <= target <= high:
                return (f'{self.lift}: leaves {low:g} to {high:g} m only with '
                        f'{self.plate} back at 0')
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

    @staticmethod
    def _on(circuit: Actuated) -> bool:
        # A circuit venting still holds until its valve has let the air in.
        return circuit.command > 0.0 or circuit.moving
