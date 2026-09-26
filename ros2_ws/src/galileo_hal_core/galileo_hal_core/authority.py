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

"""Session-bound motion ownership and independent expiring safety permits."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Iterable, Tuple
import uuid


# The source that stops the robot in front of an obstacle (ADR-038): a motion it
# interrupts ends PREEMPTED, which tells the strategy something is in the way.
PREEMPTING_SOURCE = 'perception'


@dataclass
class Permit:
    """Latest permission from one configured safety source."""

    sequence: int = -1
    allowed: bool = False
    deadline: float = 0.0


class MotionAuthority:
    """Guard a complete maneuver; callers serialize access with the HAL lock."""

    def __init__(self, sources: Iterable[str], max_duration: float) -> None:
        if not math.isfinite(max_duration) or max_duration <= 0.0:
            raise ValueError('authority max duration must be finite and positive')
        self.session = str(uuid.uuid4())
        self.max_duration = max_duration
        self.lease = ''
        self.lease_deadline = 0.0
        self.generation = 0
        self.permits: Dict[str, Permit] = {name: Permit() for name in sources}
        self._causes: Tuple[str, ...] = tuple(sorted(self.permits))
        # The permits whose loss caused the latest interruption; empty when
        # it was ownership that changed.
        self.interrupted_by: Tuple[str, ...] = ()

    def refresh(self, now: float) -> None:
        """Expire ownership and remember every interruption across rearming."""
        if self.lease and now >= self.lease_deadline:
            self.lease = ''
            self._interrupt(())
        causes = tuple(sorted(
            name for name, permit in self.permits.items()
            if not permit.allowed or now >= permit.deadline
        ))
        lost = tuple(sorted(set(causes) - set(self._causes)))
        if lost:
            self._interrupt(lost)
        self._causes = causes

    def _interrupt(self, permits: Tuple[str, ...]) -> None:
        self.generation += 1
        self.interrupted_by = permits

    @property
    def preempted(self) -> bool:
        """Return whether perception caused the latest interruption."""
        return PREEMPTING_SOURCE in self.interrupted_by

    def causes(self, now: float) -> Tuple[str, ...]:
        """Return each independent cause preventing motion."""
        self.refresh(now)
        return self._causes

    def permits_goal(self, lease: str, now: float) -> bool:
        """Require current ownership and every configured permission."""
        self.refresh(now)
        return lease == self.lease and not self._causes

    def owns(self, lease: str, now: float) -> bool:
        """Return whether ``lease`` is the current ownership, unowned included."""
        # Unlike permits_goal, safety permits are not required: declaring a
        # pose moves nothing, and an operator places the robot while the match
        # layer still forbids motion.
        self.refresh(now)
        return lease == self.lease

    def deadline(self, now: float) -> float:
        """Return the last instant at which current authority can drive."""
        self.refresh(now)
        if self._causes:
            return now
        deadlines = [permit.deadline for permit in self.permits.values()]
        if self.lease:
            deadlines.append(self.lease_deadline)
        return min(deadlines, default=math.inf)

    def lease_request(
        self, operation: int, session: str, lease: str,
        duration: float, motion_active: bool, now: float,
    ) -> Tuple[bool, str]:
        """Acquire, renew, release or query without reviving an expired token."""
        self.refresh(now)
        if session != self.session:
            return False, 'backend session changed'
        if operation == 3:
            return True, 'current ownership'
        if operation in (0, 1) and (
            not math.isfinite(duration) or not 0.0 < duration <= self.max_duration
        ):
            return False, 'invalid lease duration'
        if operation == 0:
            if motion_active or self.lease or self._causes:
                return False, 'motion authority is unavailable'
            self.lease = str(uuid.uuid4())
            self.lease_deadline = now + duration
            self._interrupt(())
            return True, 'lease acquired'
        if not lease or lease != self.lease:
            return False, 'lease is absent, expired or owned by another client'
        if operation == 1:
            self.lease_deadline = now + duration
            return True, 'lease renewed'
        if operation == 2:
            self.lease = ''
            self.lease_deadline = now
            self._interrupt(())
            return True, 'lease released; any active motion is inhibited'
        return False, 'unknown lease operation'

    def set_permit(
        self, session: str, source: str, sequence: int,
        allowed: bool, duration: float, now: float,
    ) -> Tuple[bool, str]:
        """Apply only a newer, session-matching update from a required source."""
        self.refresh(now)
        if session != self.session or source not in self.permits:
            return False, 'unknown source or backend session'
        permit = self.permits[source]
        if sequence <= permit.sequence:
            return False, 'old permit sequence'
        if not math.isfinite(duration) or not 0.0 < duration <= self.max_duration:
            return False, 'invalid permit duration'
        self.permits[source] = Permit(sequence, allowed, now + duration)
        self.refresh(now)
        return True, 'permit updated'
