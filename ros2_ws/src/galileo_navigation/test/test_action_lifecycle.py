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

"""Failure-oriented coverage for navigation transactions and fresh state."""

from concurrent.futures import Future
import threading
import time
from types import SimpleNamespace
from typing import Any

from action_msgs.msg import GoalStatus
from galileo_config.geometry import Pose
from galileo_interfaces.action import NavigateTo
from galileo_interfaces.msg import LocalizationState, MotionOutcome
from galileo_navigation.navigation_node import Navigation, RouteStopped, RouteTransaction
import pytest
from rclpy.action import GoalResponse


def test_missing_response_has_a_hard_deadline() -> None:
    started = time.monotonic()
    with pytest.raises(RouteStopped) as caught:
        Navigation._await(Future(), 0.03)
    assert caught.value.code == MotionOutcome.TRANSPORT_LOST
    assert time.monotonic() - started < 0.2


def test_cancellation_is_observed_while_waiting_for_admission() -> None:
    def cancel() -> None:
        raise RouteStopped(MotionOutcome.CANCELED, 'canceled')

    with pytest.raises(RouteStopped) as caught:
        Navigation._await(Future(), 1.0, cancel)
    assert caught.value.code == MotionOutcome.CANCELED


def test_exception_after_acceptance_retains_handle_for_cleanup() -> None:
    canceled: list[bool] = []
    terminal: Future[Any] = Future()
    terminal.set_result('stopped')

    class Handle:
        accepted = True

        def get_result_async(self) -> Any:
            if not canceled:
                raise RuntimeError('result transport fault')
            return terminal

        def cancel_goal_async(self) -> None:
            canceled.append(True)

    admitted: Future[Any] = Future()
    admitted.set_result(Handle())
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0, lease='lease')
    release: Future[Any] = Future()
    release.set_result(SimpleNamespace(accepted=True, session_id='session'))
    node: Any = SimpleNamespace(
        _goto=SimpleNamespace(send_goal_async=lambda _: admitted),
        _await=Navigation._await, _transport_timeout=0.03, _waypoint_timeout=1.0,
        _tick=lambda *_: None, _lease_request=lambda *_: release,
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    with pytest.raises(RuntimeError, match='result transport fault'):
        Navigation._drive_waypoint(node, SimpleNamespace(), Pose(1., 1., 0.), tx)
    assert tx.handle is admitted.result() and tx.unsettled
    assert Navigation._settle(node, tx)
    assert canceled


def test_lost_admission_is_inhibited_until_lease_expiry_and_recovery() -> None:
    tx = RouteTransaction('session', 0, time.monotonic() + 1., lease='lease')
    tx.pending, tx.unsettled = Future(), True
    released: Future[Any] = Future()
    released.set_result(SimpleNamespace(accepted=True, session_id='session'))
    node: Any = SimpleNamespace(
        _await=Navigation._await, _lease_request=lambda *_: released,
        _transport_timeout=0.01, _lease_duration=0.01, _route_lock=threading.Lock(),
        _faulted=False, get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    started = time.monotonic()
    assert not Navigation._settle(node, tx)
    assert time.monotonic() - started >= 0.22
    assert node._faulted


def test_rejection_does_not_claim_an_obstacle() -> None:
    reply: Future[Any] = Future()
    reply.set_result(SimpleNamespace(accepted=False))
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0, lease='lease')
    node: Any = SimpleNamespace(
        _goto=SimpleNamespace(send_goal_async=lambda _: reply), _await=Navigation._await,
        _transport_timeout=0.1, _tick=lambda *_: None,
    )
    code, _ = Navigation._drive_waypoint(node, SimpleNamespace(), Pose(1., 1., 0.), tx)
    assert code == MotionOutcome.HAL_REJECTED
    assert not tx.unsettled


def test_old_source_stamp_is_rejected_even_when_just_received() -> None:
    message = LocalizationState()
    message.valid, message.session_id, message.stamp.sec = True, 'session', 1
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _localization=message,
        _pose_received=time.monotonic(), _pose_timeout=0.5, _seconds=Navigation._seconds,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
    )
    assert Navigation._snapshot(node) is None


def test_duplicate_state_does_not_renew_freshness() -> None:
    state = LocalizationState()
    state.valid, state.session_id, state.stamp.sec = True, 'session', 1
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _localization=state, _pose_received=0.0,
        _seconds=Navigation._seconds,
    )
    Navigation._on_localization(node, state)
    assert node._pose_received == 0.0


def test_route_requires_observed_correction_and_matching_session() -> None:
    state = LocalizationState()
    state.session_id, state.correction_revision = 'current', 4
    node: Any = SimpleNamespace(
        _snapshot=lambda: state, _field_length=3., _field_width=2.,
        _footprint_radius=0.2, _route_lock=threading.Lock(),
        _route_active=False, _faulted=False,
    )
    goal = NavigateTo.Goal()
    goal.target.x, goal.target.y = 1.0, 1.0
    goal.expected_session_id, goal.min_correction_revision = 'current', 5
    assert Navigation._admit_route(node, goal) == GoalResponse.REJECT
    state.correction_revision = 5
    goal.expected_session_id = 'old'
    assert Navigation._admit_route(node, goal) == GoalResponse.REJECT
    goal.expected_session_id = 'current'
    assert Navigation._admit_route(node, goal) == GoalResponse.ACCEPT


def _response(status: int, code: int, detail: str = 'done') -> Any:
    return SimpleNamespace(
        status=status, result=SimpleNamespace(outcome=SimpleNamespace(code=code, detail=detail)),
    )


def test_an_unfilled_result_is_never_read_as_success() -> None:
    """Zero is the value of a message nobody wrote, not a completed motion."""
    code, detail = Navigation._hal_verdict(
        _response(GoalStatus.STATUS_ABORTED, MotionOutcome.UNKNOWN, ''),
    )
    assert code == MotionOutcome.INTERNAL_ERROR
    assert 'no verdict' in detail


def test_success_is_refused_when_the_action_layer_disagrees() -> None:
    """Two authorities contradicting each other make neither trustworthy."""
    code, _ = Navigation._hal_verdict(
        _response(GoalStatus.STATUS_ABORTED, MotionOutcome.SUCCEEDED),
    )
    assert code == MotionOutcome.INTERNAL_ERROR


def test_a_consistent_verdict_is_propagated_untranslated() -> None:
    """Strategy must tell an obstacle from a timeout without guessing."""
    assert Navigation._hal_verdict(
        _response(GoalStatus.STATUS_SUCCEEDED, MotionOutcome.SUCCEEDED, 'ok'),
    ) == (MotionOutcome.SUCCEEDED, 'ok')
    assert Navigation._hal_verdict(
        _response(GoalStatus.STATUS_ABORTED, MotionOutcome.BLOCKED, 'obstacle'),
    ) == (MotionOutcome.BLOCKED, 'obstacle')
