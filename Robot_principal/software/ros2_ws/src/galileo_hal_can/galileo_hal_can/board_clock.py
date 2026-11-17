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
The motor board's millisecond clock, read on the Pi.

The board never learns the Pi's time (ADR-048): it stamps its measurements
with its own 1 kHz tick, 16 bits in the estimate frames, 32 bits in its
heartbeat. Here the 16-bit stamps are unwrapped against the heartbeat, and a
board instant becomes ROS time through the smallest transit delay seen over
the last WINDOW seconds.
"""

from __future__ import annotations

from collections import deque
from typing import Deque, Optional, Tuple

WRAP = 1 << 16
# How long the fastest transit is remembered, in seconds of the Pi's monotonic
# clock. Over a robot's bus it holds a hundred frames, so one late frame never
# moves the stamps; and a simulated ROS clock that lagged behind the board
# (ADR-054) no longer keeps every stamp that much in the past for good.
WINDOW = 2.0


class BoardClock:
    """Unwraps board stamps and maps them to ROS time, never into the future."""

    def __init__(self) -> None:
        self._uptime: Optional[int] = None
        self._uptime_at = 0.0
        # (monotonic, ROS seconds minus board seconds) of the frames still in
        # the window, candidates increasing: the first is the fastest transit.
        self._candidates: Deque[Tuple[float, float]] = deque()

    @property
    def uptime(self) -> Optional[int]:
        """Return the board uptime of the latest heartbeat, in milliseconds."""
        return self._uptime

    def heartbeat(self, uptime_ms: int, monotonic: float) -> None:
        """Anchor the unwrapping on the 32-bit uptime of a heartbeat."""
        self._uptime = uptime_ms
        self._uptime_at = monotonic

    def unwrap(self, stamp_ms: int, monotonic: float) -> Optional[int]:
        """Return the full board time of a 16-bit stamp, or None before any heartbeat."""
        if self._uptime is None:
            return None
        expected = self._uptime + round((monotonic - self._uptime_at) * 1000.0)
        # The value of the stamp nearest to what the board clock reads now.
        base = expected - WRAP // 2
        return base + (stamp_ms - base) % WRAP

    def observe(self, board_ms: int, ros_now: float, monotonic: float) -> None:
        """Learn from a frame stamped ``board_ms`` received at ``ros_now``."""
        if ros_now <= 0.0:
            # Simulated time before the first /clock (ADR-054): a zero is no
            # reception time, and would date every stamp from the epoch.
            return
        candidate = ros_now - board_ms * 1e-3
        # The lowest transit wins at once, and the current frame is always in
        # the window: a stamp is never after the reception of its frame.
        while self._candidates and self._candidates[-1][1] >= candidate:
            self._candidates.pop()
        self._candidates.append((monotonic, candidate))
        while self._candidates[0][0] < monotonic - WINDOW:
            self._candidates.popleft()

    def to_ros(self, board_ms: int) -> Optional[float]:
        """Return the ROS time of a board instant, or None before any observation."""
        if not self._candidates:
            return None
        return board_ms * 1e-3 + self._candidates[0][1]
