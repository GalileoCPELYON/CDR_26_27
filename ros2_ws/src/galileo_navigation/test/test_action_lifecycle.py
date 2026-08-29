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

"""Lifecycle tests for futures delegated from navigation to the HAL."""

from concurrent.futures import Future
import threading
import time
from typing import Any

from galileo_navigation.navigation_node import Navigation


class _RouteGoal:

    def __init__(self) -> None:
        self.is_cancel_requested = False


class _CancelableGoal:

    def __init__(self, result: Future[Any]) -> None:
        self._result = result
        self.cancel_calls = 0

    def cancel_goal_async(self) -> Future[None]:
        self.cancel_calls += 1
        acknowledged: Future[None] = Future()
        acknowledged.set_result(None)

        def finish() -> None:
            # Make the wait prove it drains the terminal result instead of
            # merely sending cancellation and returning immediately.
            time.sleep(0.03)
            self._result.set_result('stopped')

        threading.Thread(target=finish, daemon=True).start()
        return acknowledged


def test_waypoint_timeout_cancels_and_drains_the_hal_goal() -> None:
    """A timed-out route may not return while its HAL motion is active."""
    result: Future[str] = Future()
    cancelable = _CancelableGoal(result)
    started = time.monotonic()

    value, timed_out = Navigation._await(
        result,
        _RouteGoal(),
        0.001,
        cancelable,
    )

    assert timed_out
    assert value == 'stopped'
    assert cancelable.cancel_calls == 1
    assert time.monotonic() - started >= 0.03


def test_late_goal_response_is_drained_before_timeout_is_reported() -> None:
    """A request with no handle yet must not be abandoned after its deadline."""
    response: Future[str] = Future()

    def answer_late() -> None:
        time.sleep(0.03)
        response.set_result('late handle')

    threading.Thread(target=answer_late, daemon=True).start()
    value, timed_out = Navigation._await(
        response,
        _RouteGoal(),
        0.001,
    )

    assert timed_out
    assert value == 'late handle'
