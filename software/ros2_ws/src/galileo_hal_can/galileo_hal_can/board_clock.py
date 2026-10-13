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
board instant becomes ROS time through the smallest transit delay seen so far.
"""

from __future__ import annotations

from typing import Optional

WRAP = 1 << 16
# How fast the offset may grow when the board clock runs slower than the Pi's:
# two crystals differ by tens of ppm, this follows them with margin.
DRIFT = 2e-4


class BoardClock:
    """Unwraps board stamps and maps them to ROS time, never into the future."""

    def __init__(self) -> None:
        self._uptime: Optional[int] = None
        self._uptime_at = 0.0
        # ROS seconds minus board seconds, at the fastest transit observed.
        self._offset: Optional[float] = None
        self._offset_at = 0.0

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
            # reception time, and the lowest offset would be kept for ever.
            return
        candidate = ros_now - board_ms * 1e-3
        if self._offset is None:
            self._offset = candidate
        else:
            # The lowest transit wins at once; a slower board clock is followed
            # at most at DRIFT, so one late frame never moves the stamps.
            self._offset = min(candidate, self._offset + DRIFT * (monotonic - self._offset_at))
        self._offset_at = monotonic

    def to_ros(self, board_ms: int) -> Optional[float]:
        """Return the ROS time of a board instant, or None before any observation."""
        if self._offset is None:
            return None
        return board_ms * 1e-3 + self._offset
