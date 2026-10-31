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

"""The board clock on the Pi: unwrapping 16-bit stamps and mapping them to ROS time."""

from galileo_hal_can.board_clock import BoardClock, WINDOW
import pytest


def test_stamps_unwrap_around_the_heartbeat_uptime() -> None:
    """A 16-bit stamp is the instant nearest to what the board clock reads now."""
    clock = BoardClock()
    assert clock.unwrap(100, 0.0) is None
    clock.heartbeat(70_000, monotonic=10.0)
    assert clock.unwrap(70_000 % 65_536, 10.0) == 70_000
    # 50 ms later the board passed 65536 * 2 = 131072: its stamps wrapped.
    clock.heartbeat(131_060, monotonic=20.0)
    assert clock.unwrap(5, 20.05) == 131_077
    assert clock.unwrap(65_530, 20.05) == 131_066


def test_the_fastest_transit_sets_the_offset_and_stamps_stay_in_the_past() -> None:
    """A late frame never pushes stamps forward; a stamp is never after its reception."""
    clock = BoardClock()
    assert clock.to_ros(0) is None
    clock.observe(1_000, ros_now=101.003, monotonic=0.0)
    clock.observe(1_020, ros_now=101.021, monotonic=0.02)
    clock.observe(1_040, ros_now=101.090, monotonic=0.04)
    assert clock.to_ros(1_020) == pytest.approx(101.021)
    stamp = clock.to_ros(1_040)
    assert stamp == pytest.approx(101.041)
    assert stamp is not None and stamp <= 101.090


def test_a_late_frame_never_moves_the_offset_within_the_window() -> None:
    """While a fast frame stays in the window, slower ones leave the stamps alone."""
    clock = BoardClock()
    clock.observe(0, ros_now=50.001, monotonic=0.0)
    clock.observe(1_000, ros_now=51.200, monotonic=WINDOW / 2)
    assert clock.to_ros(1_000) == pytest.approx(51.001)


def test_a_slower_board_clock_is_followed_as_the_window_slides() -> None:
    """Once the fastest frame leaves the window, the offset rises to the next one."""
    clock = BoardClock()
    clock.observe(0, ros_now=50.0, monotonic=0.0)
    clock.observe(10_000, ros_now=60.01, monotonic=10.0)
    assert clock.to_ros(10_000) == pytest.approx(60.01)


def test_a_simulated_ros_clock_that_lagged_is_forgotten_after_the_window() -> None:
    """A /clock received late once (ADR-054) no longer ages every later stamp."""
    clock = BoardClock()
    # The HAL's simulated clock reads 200 ms behind the board for a moment.
    clock.observe(10_000, ros_now=9.800, monotonic=0.0)
    for step in range(1, 151):
        board_ms = 10_000 + 20 * step
        clock.observe(board_ms, ros_now=board_ms * 1e-3 + 0.001, monotonic=0.02 * step)
    stamp = clock.to_ros(13_000)
    assert stamp == pytest.approx(13.001)
    assert stamp is not None and stamp <= 13.001 + 1e-9


def test_a_ros_clock_that_has_not_started_teaches_nothing() -> None:
    """Simulated time reads zero until the first /clock: no offset is learnt from it."""
    clock = BoardClock()
    clock.observe(2_000, ros_now=0.0, monotonic=0.0)
    assert clock.to_ros(2_000) is None
    clock.observe(2_020, ros_now=12.021, monotonic=0.02)
    assert clock.to_ros(2_020) == pytest.approx(12.021)
