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

"""Pure match cycle (ADR-029): what may happen in each state, and when to move on."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
import math
from typing import List, Optional, Tuple


# Values are the wire constants of MatchState, StartCord and CalibrateStart,
# restated so this module stays importable without ROS; test_constants.py pins
# each of them to the generated interfaces.
class State(IntEnum):
    """Life of one match; zero is reserved and never reached."""

    UNKNOWN = 0
    PREPARING = 1
    ARMED = 2
    RUNNING = 3
    FINISHED = 4


class End(IntEnum):
    """Why a finished match ended."""

    NONE = 0
    TIMEOUT = 1
    EMERGENCY_STOP = 2


class Cord(IntEnum):
    """Start cord as the HAL reports it; unknown is never a pull."""

    UNKNOWN = 0
    INSERTED = 1
    REMOVED = 2


class Side(IntEnum):
    """Team colour."""

    YELLOW = 0
    BLUE = 1


@dataclass(frozen=True)
class Observations:
    """What the public interfaces currently say about the robot."""

    hal_ready: bool = False
    hal_busy: bool = False
    estop_active: bool = False
    cord: Cord = Cord.UNKNOWN
    cord_fresh: bool = False
    pose_valid: bool = False
    # Largest of the published x and y position envelopes, None when unknown.
    position_bound: Optional[float] = None
    # Actuators the HAL reports away from their command (ADR-033, amendment).
    misplaced: Tuple[str, ...] = ()


@dataclass
class MatchCycle:
    """One match, from preparation to the final stop."""

    duration: float
    max_position_bound: float
    side: Side = Side.YELLOW
    state: State = State.PREPARING
    end: End = End.NONE
    # ROS time, in seconds, when the cord was pulled.
    started_at: Optional[float] = None
    # Last cord state that was not UNKNOWN: a board blackout between insertion
    # and pull neither starts the match nor hides a genuine pull.
    _last_known_cord: Cord = field(default=Cord.UNKNOWN, repr=False)

    def __post_init__(self) -> None:
        for name in ('duration', 'max_position_bound'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')

    @property
    def motion_allowed(self) -> bool:
        """Grant motion while preparing and playing, never armed or after the end."""
        return self.state in (State.PREPARING, State.RUNNING)

    def blockers(self, seen: Observations) -> List[str]:
        """Return what prevents arming now, in the operator's words."""
        if self.state is not State.PREPARING:
            return []
        problems = []
        if seen.hal_busy:
            problems.append('robot en mouvement')
        elif not seen.hal_ready:
            problems.append('HAL pas prêt')
        if seen.estop_active:
            problems.append('arrêt d’urgence engagé')
        if not seen.cord_fresh:
            problems.append('tirette : carte muette')
        elif seen.cord is not Cord.INSERTED:
            problems.append('tirette absente')
        if seen.misplaced:
            problems.append(f'actionneur pas en place : {", ".join(seen.misplaced)}')
        if not seen.pose_valid:
            problems.append('pose périmée')
        elif seen.position_bound is None or seen.position_bound > self.max_position_bound:
            # Only a completed start sequence tightens the envelope this far
            # (ADR-028): a robot merely placed by hand is not calibrated.
            bound = '?' if seen.position_bound is None else f'{seen.position_bound * 100:.1f}'
            problems.append(
                f'robot non recalé (± {bound} cm > {self.max_position_bound * 100:.1f} cm)',
            )
        return problems

    def set_side(self, side: Side) -> Tuple[bool, str]:
        """Change team while preparing only."""
        if self.state is not State.PREPARING:
            return False, 'side can only change while preparing'
        self.side = side
        return True, f'side set to {side.name.lower()}'

    def arm(self, seen: Observations) -> Tuple[bool, str]:
        """Freeze the robot until the cord is pulled."""
        problems = self.blockers(seen)
        if self.state is not State.PREPARING:
            return False, 'the match can only be armed while preparing'
        if problems:
            return False, '; '.join(problems)
        self.state = State.ARMED
        self._last_known_cord = seen.cord
        return True, 'armed: pull the start cord to play'

    def disarm(self) -> Tuple[bool, str]:
        """Go back to preparation before the start."""
        if self.state is not State.ARMED:
            return False, 'only an armed match can be disarmed'
        self.state = State.PREPARING
        return True, 'disarmed'

    def reset(self) -> Tuple[bool, str]:
        """Prepare a new match once the previous one is over."""
        if self.state is not State.FINISHED:
            return False, 'only a finished match can be reset'
        self.state = State.PREPARING
        self.end = End.NONE
        self.started_at = None
        return True, 'ready to prepare a new match'

    def remaining(self, now: float) -> float:
        """Return the playing time left, in seconds."""
        if self.state is State.RUNNING and self.started_at is not None:
            return max(0.0, self.duration - (now - self.started_at))
        return 0.0 if self.state is State.FINISHED else self.duration

    def update(self, seen: Observations, now: float) -> bool:
        """Apply the cord, the clock and the emergency stop; return True on a change."""
        before = (self.state, self.end)
        if self.state is State.ARMED and seen.cord_fresh:
            # Only an observed pull starts: insertion was required to arm.
            if self._last_known_cord is Cord.INSERTED and seen.cord is Cord.REMOVED:
                self.state = State.RUNNING
                self.started_at = now
        elif self.state is State.RUNNING:
            # The rules end the match on an emergency stop during play; while
            # armed, pressing it to spare the batteries is tolerated.
            if seen.estop_active:
                self._finish(End.EMERGENCY_STOP)
            elif self.started_at is not None and now - self.started_at >= self.duration:
                self._finish(End.TIMEOUT)
        if seen.cord is not Cord.UNKNOWN and seen.cord_fresh:
            self._last_known_cord = seen.cord
        return (self.state, self.end) != before

    def _finish(self, reason: End) -> None:
        self.state = State.FINISHED
        self.end = reason
