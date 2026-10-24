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

"""What the robot carries, told from its pumps, and what follows for the drive (ADR-047)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional, Tuple

from galileo_config.body import Footprint, MotionLimits
from galileo_interfaces.msg import LoadState

# Actuator name, reported value, and whether a move is under way on it.
Report = Tuple[str, float, bool]


def pumps_hold(reports: Iterable[Report], vacuums: Tuple[str, ...]) -> Optional[bool]:
    """
    Return whether a stone may hang on the gripper, or None if a pump is unreported.

    A pump commanded on may hold a stone, whether its cups sealed or not; one
    still moving, toward on or toward off, may too: a row venting lets go only
    once its valve has opened. Off is 0, as galileo_config requires.
    """
    seen = {name: (value, moving) for name, value, moving in reports}
    if any(name not in seen for name in vacuums):
        return None
    return any(seen[name][0] > 0.0 or seen[name][1] for name in vacuums)


@dataclass(frozen=True)
class Reach:
    """
    The slide that pushes a held stone ahead of the plate (ADR-059).

    Past ``threshold`` on ``actuator``, a stone held by the head stands in
    front of those parked on the plate: the robot then occupies ``footprint``.
    """

    actuator: str
    threshold: float
    footprint: Footprint


@dataclass(frozen=True)
class Body:
    """What the HAL applies to every motion: one state, one footprint, one set of caps."""

    state: int
    footprint: Footprint
    limits: MotionLimits


class LoadTracker:
    """
    Follow the pumps and say what the robot occupies and how fast it may go.

    Unknown counts as carrying: until the pumps have been heard from, a
    stone may hang on the plate. Likewise a head slide not yet heard from
    counts as out: a load occupies its reaching footprint until the slide is
    measured back in. A robot without a gripper never carries.
    """

    def __init__(
        self,
        vacuums: Tuple[str, ...],
        empty: Footprint,
        loaded: Footprint,
        carrying: Optional[MotionLimits],
        reach: Optional[Reach] = None,
    ) -> None:
        if vacuums and carrying is None:
            raise ValueError('a gripper needs caps for carrying')
        if not loaded.contains(empty):
            raise ValueError('the loaded footprint must contain the empty one')
        if reach is not None and not reach.footprint.contains(loaded):
            raise ValueError('the reaching footprint must contain the loaded one')
        self._vacuums = vacuums
        self._empty = empty
        self._loaded = loaded
        self._carrying = carrying
        self._reach = reach
        # The last measure of the reach slide, none until it is reported.
        self._extension: Optional[float] = None
        self.state: int = LoadState.UNKNOWN if vacuums else LoadState.EMPTY
        self.revision = 0
        # A pump on its way, on or off: what it carries is about to change.
        self.settling = False

    @property
    def reaching(self) -> bool:
        """Return whether a load occupies its reaching footprint, the head out or unmeasured."""
        return (self._reach is not None and self.state != LoadState.EMPTY
                and (self._extension is None or self._extension > self._reach.threshold))

    def observe(self, reports: Iterable[Report]) -> bool:
        """Take the latest actuator report; return whether the state or the footprint changed."""
        reports = tuple(reports)
        before = (self.state, self._footprint())
        if self._reach is not None:
            for name, value, _ in reports:
                if name == self._reach.actuator:
                    self._extension = value
        holds = pumps_hold(reports, self._vacuums)
        if holds is not None:
            self.settling = any(moving for name, _, moving in reports if name in self._vacuums)
            self.state = LoadState.CARRYING if holds else LoadState.EMPTY
        if (self.state, self._footprint()) == before:
            return False
        self.revision += 1
        return True

    def body(self, nominal: MotionLimits) -> Body:
        """Return what the drive must respect now, below its own ``nominal`` profile."""
        if self.state == LoadState.EMPTY:
            return Body(self.state, self._empty, nominal)
        assert self._carrying is not None
        return Body(self.state, self._footprint(), nominal.capped(self._carrying))

    def _footprint(self) -> Footprint:
        if self.state == LoadState.EMPTY:
            return self._empty
        if self.reaching:
            assert self._reach is not None
            return self._reach.footprint
        return self._loaded
