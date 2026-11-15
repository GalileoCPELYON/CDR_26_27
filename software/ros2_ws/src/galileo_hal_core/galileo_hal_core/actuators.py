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

"""Actuator moves and their verdicts, whatever board carries them out (ADR-033)."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, replace
from enum import IntEnum
import math
from typing import Dict, List, Mapping, Optional, Tuple

from galileo_config.configuration import ActuatorConfig


class Code(IntEnum):
    """How a move ended; values are the MoveActuator.Result constants."""

    REACHED = 1
    COMMANDED = 2
    REFUSED = 3
    BLOCKED = 4
    INTERRUPTED = 5
    PREEMPTED = 6
    CANCELED = 7


TRAVEL_SLACK = 1.5
SETTLE_TIME = 0.5


@dataclass(frozen=True)
class Move:
    """One commanded move of one actuator."""

    ident: int
    actuator: str
    target: float
    # Open loop: the travel is over and the command counts as carried out.
    finishes: float
    # Closed loop: past this, a measure still away from the target is a block.
    deadline: float


@dataclass(frozen=True)
class Ending:
    """The verdict on a move, with the value to report."""

    move: Move
    code: Code
    detail: str
    value: float


class Mechanisms(ABC):
    """The actuator board, emulated or real: it moves, and measures what it can."""

    @abstractmethod
    def command(self, actuator: str, target: float) -> None:
        """Send ``actuator`` toward ``target``."""

    @abstractmethod
    def measure(self, actuator: str) -> float:
        """Return where a closed-loop actuator is measured to be."""

    def update(self, now: float) -> None:
        """Bring measures up to date before every verdict; a pushing board needs nothing."""

    def homes(self, actuator: str) -> bool:
        """Return whether the board can home ``actuator`` again on its reference."""
        return False

    def home(self, actuator: str, target: float) -> None:
        """Forget where ``actuator`` is, home it on its reference, then send it to ``target``."""
        raise NotImplementedError(f'{actuator} cannot be homed')

    def homing(self, actuator: str) -> bool:
        """Return whether a homing asked for is not over: not taken, or not ended."""
        return False


class ActuatorBank:
    """
    Every actuator of robot.yaml, and the verdict on each of its moves.

    A closed-loop actuator reports its measure; an open-loop one only what it
    was commanded, never a measure: its move is COMMANDED once its travel is
    over, not REACHED.
    """

    def __init__(self, actuators: Mapping[str, ActuatorConfig], mechanisms: Mechanisms) -> None:
        self._configs = dict(actuators)
        self._mechanisms = mechanisms
        # What each board was last told; the board boots at the initial position.
        self.commands: Dict[str, float] = {
            name: config.positions[config.initial] for name, config in self._configs.items()
        }
        self._moves: Dict[str, Move] = {}
        # Open-loop commands whose goal ended before their travel did: the
        # board carries them out all the same, until then.
        self._travels: Dict[str, float] = {}
        self._last_ident = 0

    @property
    def names(self) -> Tuple[str, ...]:
        return tuple(self._configs)

    def moving(self, actuator: str) -> bool:
        return actuator in self._moves or actuator in self._travels

    def measured(self, actuator: str) -> bool:
        """Return whether the board measures this actuator (closed loop)."""
        return self._configs[actuator].feedback

    def in_place(self, actuator: str) -> bool:
        """Return whether the actuator is where it was last told: measured, or travelled."""
        if self.moving(actuator):
            return False
        config = self._configs[actuator]
        if not config.feedback:
            return True
        error = self._mechanisms.measure(actuator) - self.commands[actuator]
        return abs(error) <= config.tolerance

    def reported(self, actuator: str) -> float:
        """Return the measure in closed loop, the command in open loop."""
        if self._configs[actuator].feedback:
            return self._mechanisms.measure(actuator)
        return self.commands[actuator]

    def resolve(self, actuator: str, position: str, value: float) -> Tuple[Optional[float], str]:
        """Return the target of a goal, or None and why it is refused."""
        config = self._configs.get(actuator)
        if config is None:
            return None, f'unknown actuator {actuator!r}'
        if position:
            if position not in config.positions:
                return None, f'{actuator} has no position {position!r}'
            return config.positions[position], position
        if not math.isfinite(value) or not config.minimum <= value <= config.maximum:
            return None, (
                f'{actuator}: {value:g} lies outside [{config.minimum:g}, {config.maximum:g}]'
            )
        return value, f'{value:g}'

    def lowest(self, actuator: str) -> float:
        """Return the bottom of ``actuator``'s stroke."""
        return self._configs[actuator].minimum

    def home_refusal(self, actuator: str) -> str:
        """Return why ``actuator`` may not be homed, or an empty string."""
        if not self._configs[actuator].feedback or not self._mechanisms.homes(actuator):
            return f'{actuator}: its board does not home it'
        return ''

    def start(
        self, actuator: str, target: float, now: float, home: bool = False,
    ) -> Tuple[Move, Optional[Ending]]:
        """
        Command ``target``; the move it replaces, if any, ends preempted.

        With ``home``, the board first homes the actuator on its reference;
        the move's deadline counts from the end of the homing.
        """
        config = self._configs[actuator]
        previous = self._moves.pop(actuator, None)
        self._travels.pop(actuator, None)
        replaced = None if previous is None else Ending(
            previous, Code.PREEMPTED, 'replaced by a newer goal', self.reported(actuator),
        )
        # From what is known of the actuator: its measure, or in open loop the
        # last command, which the board is assumed to have carried out.
        travel = config.travel_time(self.reported(actuator), target)
        self._last_ident += 1
        move = Move(
            self._last_ident, actuator, target,
            finishes=now + travel, deadline=now + travel * TRAVEL_SLACK + SETTLE_TIME,
        )
        self.commands[actuator] = target
        if home:
            self._mechanisms.home(actuator, target)
        else:
            self._mechanisms.command(actuator, target)
        self._moves[actuator] = move
        return move, replaced

    def settle(self, now: float) -> List[Ending]:
        """End the moves that are over: reached, carried out or blocked."""
        for name, finishes in list(self._travels.items()):
            if now >= finishes:
                del self._travels[name]
        endings = []
        for name, move in list(self._moves.items()):
            config = self._configs[name]
            if config.feedback:
                if self._mechanisms.homing(name):
                    # Measured only once homed: the travel left counts from then.
                    travel = config.travel_time(self.reported(name), move.target)
                    self._moves[name] = replace(
                        move, deadline=now + travel * TRAVEL_SLACK + SETTLE_TIME)
                    continue
                value = self._mechanisms.measure(name)
                if abs(value - move.target) <= config.tolerance:
                    ending = Ending(move, Code.REACHED, 'reached', value)
                elif now >= move.deadline:
                    # Stop pushing against whatever holds it.
                    self._hold(name)
                    ending = Ending(
                        move, Code.BLOCKED,
                        f'stopped at {value:.3f}, {move.target:.3f} not reached in time', value,
                    )
                else:
                    continue
            elif now >= move.finishes:
                ending = Ending(
                    move, Code.COMMANDED,
                    'commanded for its whole travel; open loop, not measured', move.target,
                )
            else:
                continue
            del self._moves[name]
            endings.append(ending)
        return endings

    def interrupt(self, reason: str) -> List[Ending]:
        """End every move at once, each actuator holding where it is."""
        endings = [self._halt(move, Code.INTERRUPTED, reason) for move in self._moves.values()]
        self._moves.clear()
        return endings

    def cancel(self, ident: int) -> Optional[Ending]:
        """End one move on request, the actuator holding where it is."""
        for name, move in self._moves.items():
            if move.ident == ident:
                del self._moves[name]
                return self._halt(move, Code.CANCELED, 'canceled')
        return None

    def _halt(self, move: Move, code: Code, detail: str) -> Ending:
        # Only a measured mechanism can be told to stay where it is; an
        # open-loop command already sent is carried out by the board, which
        # keeps moving until its travel is over: a pump venting still holds.
        if self._configs[move.actuator].feedback:
            self._hold(move.actuator)
        else:
            self._travels[move.actuator] = move.finishes
        return Ending(move, code, detail, self.reported(move.actuator))

    def _hold(self, actuator: str) -> None:
        value = self._mechanisms.measure(actuator)
        self.commands[actuator] = value
        self._mechanisms.command(actuator, value)
