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

import asyncio
from concurrent.futures import Future
import math
import threading
import time
from types import SimpleNamespace
from typing import Any, Coroutine, Optional

from action_msgs.msg import GoalStatus
from galileo_config.body import Footprint, rectangle
from galileo_config.docking import DockingTable
from galileo_config.field_map import Rectangle
from galileo_config.geometry import Pose
from galileo_config.walls import Wall
from galileo_interfaces.action import NavigateRotate, NavigateTo, NavigateTranslate
from galileo_interfaces.msg import LoadState, LocalizationState, MotionOutcome
from galileo_navigation.navigation_node import Navigation, RouteStopped, RouteTransaction
from galileo_navigation.planner import RouteConfig
from geometry_msgs.msg import Point32
import pytest
from rclpy.action import GoalResponse


def _run(coroutine: Coroutine[Any, Any, Any]) -> Any:
    """Drive a navigation coroutine without a ROS executor."""
    return asyncio.run(coroutine)


async def _wait(future: Optional[Any], timeout: float) -> None:
    """Stand in for the steady-clock timer the node waits on."""
    deadline = time.monotonic() + timeout
    while (future is None or not future.done()) and time.monotonic() < deadline:
        await asyncio.sleep(0.001)


def _node(**members: Any) -> Any:
    """Build a partial node whose waits run on asyncio."""
    node: Any = SimpleNamespace(_wait=_wait, **{
        '_obstacles': [], '_passing': PASSING, '_footprint': CHASSIS, **members})
    node._await = lambda *args: Navigation._await(node, *args)
    node._final_turn_problem = lambda *args: Navigation._final_turn_problem(node, *args)
    node._follow = lambda *args: Navigation._follow(node, *args)
    return node


def _goal(target: Pose) -> Any:
    """Stand in for a route goal handle, its feedback dropped."""
    return SimpleNamespace(publish_feedback=lambda _: None, request=SimpleNamespace(target=target))


def test_missing_response_has_a_hard_deadline() -> None:
    started = time.monotonic()
    with pytest.raises(RouteStopped) as caught:
        _run(Navigation._await(_node(), Future(), 0.03))
    assert caught.value.code == MotionOutcome.TRANSPORT_LOST
    assert time.monotonic() - started < 0.2


def test_cancellation_is_observed_while_waiting_for_admission() -> None:
    def cancel() -> None:
        raise RouteStopped(MotionOutcome.CANCELED, 'canceled')

    with pytest.raises(RouteStopped) as caught:
        _run(Navigation._await(_node(), Future(), 1.0, cancel))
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
    node = _node(
        _goto=SimpleNamespace(send_goal_async=lambda _: admitted),
        _transport_timeout=0.03, _waypoint_timeout=1.0,
        _tick=lambda *_: None, _lease_request=lambda *_: release,
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    node._drive_hal_motion = lambda *args: Navigation._drive_hal_motion(node, *args)
    with pytest.raises(RuntimeError, match='result transport fault'):
        _run(Navigation._drive_waypoint(node, _paced_goal(), Pose(1., 1., 0.), tx))
    assert tx.handle is admitted.result() and tx.unsettled
    assert _run(Navigation._settle(node, tx))
    assert canceled


def test_lost_admission_is_inhibited_until_lease_expiry_and_recovery() -> None:
    tx = RouteTransaction('session', 0, time.monotonic() + 1., lease='lease')
    tx.pending, tx.unsettled = Future(), True
    released: Future[Any] = Future()
    released.set_result(SimpleNamespace(accepted=True, session_id='session'))
    node = _node(
        _lease_request=lambda *_: released,
        _transport_timeout=0.01, _lease_duration=0.01, _route_lock=threading.Lock(),
        _faulted=False, get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    started = time.monotonic()
    assert not _run(Navigation._settle(node, tx))
    assert time.monotonic() - started >= 0.22
    assert node._faulted


def _executing_node(settled: bool) -> Any:
    """Build a node whose motion loses one reply, then settles or not."""
    state = LocalizationState()
    state.session_id = 'session'

    async def acquire(_goal: Any, tx: RouteTransaction) -> None:
        tx.lease = 'lease'

    async def settle(_tx: RouteTransaction) -> bool:
        if not settled:
            node._faulted = True
        return settled

    node: Any = SimpleNamespace(
        _snapshot=lambda: state, _route_timeout=90.0, _route_lock=threading.Lock(),
        _route_active=True, _faulted=False, _acquire=acquire, _settle=settle,
        _outcome=Navigation._outcome,
    )
    return node


async def _lose_renewal(_goal: Any, _tx: RouteTransaction) -> Any:
    """Drive a motion whose lease renewal reply never arrives."""
    raise RouteStopped(MotionOutcome.TRANSPORT_LOST, 'lease renewal response lost')


def _route_goal() -> Any:
    """Stand in for a goal handle with the default route budget."""
    return SimpleNamespace(request=SimpleNamespace(timeout=0.0), abort=lambda: None)


def test_a_lost_reply_reconciled_fails_the_motion_but_not_navigation() -> None:
    node = _executing_node(settled=True)
    result = _run(Navigation._execute(node, _route_goal(), NavigateTo.Result(), _lose_renewal))
    assert result.outcome.code == MotionOutcome.TRANSPORT_LOST
    assert not node._faulted and not node._route_active
    assert Navigation._claim(node) == GoalResponse.ACCEPT


def test_an_unreconciled_dialogue_locks_navigation_until_recovery() -> None:
    node = _executing_node(settled=False)
    result = _run(Navigation._execute(node, _route_goal(), NavigateTo.Result(), _lose_renewal))
    assert result.outcome.code == MotionOutcome.TRANSPORT_LOST
    assert 'explicit recovery' in result.outcome.detail
    assert node._faulted
    assert Navigation._claim(node) == GoalResponse.REJECT


def test_rejection_does_not_claim_an_obstacle() -> None:
    reply: Future[Any] = Future()
    reply.set_result(SimpleNamespace(accepted=False))
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0, lease='lease')
    node = _node(
        _goto=SimpleNamespace(send_goal_async=lambda _: reply),
        _transport_timeout=0.1, _tick=lambda *_: None,
    )
    node._drive_hal_motion = lambda *args: Navigation._drive_hal_motion(node, *args)
    code, _ = _run(Navigation._drive_waypoint(node, _paced_goal(), Pose(1., 1., 0.), tx))
    assert code == MotionOutcome.HAL_REJECTED
    assert not tx.unsettled


def _paced_goal(pace: str = '') -> Any:
    """Return a navigation goal handle whose request names only ``pace``."""
    return SimpleNamespace(request=SimpleNamespace(pace=pace))


def test_wall_departure_uses_the_route_lease_and_propagates_failure() -> None:
    sent = []

    def send(motion: Any) -> Future[Any]:
        sent.append(motion)
        return admitted

    admitted: Future[Any] = Future()
    terminal: Future[Any] = Future()
    terminal.set_result(_response(GoalStatus.STATUS_ABORTED, MotionOutcome.BLOCKED))
    admitted.set_result(SimpleNamespace(
        accepted=True, get_result_async=lambda: terminal,
    ))
    node = _node(
        _translate=SimpleNamespace(send_goal_async=send),
        _transport_timeout=0.1, _waypoint_timeout=0.1,
        _tick=lambda *_: None, _hal_verdict=Navigation._hal_verdict,
    )
    node._drive_hal_motion = lambda *args: Navigation._drive_hal_motion(node, *args)
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0, lease='route-lease')

    code, detail = _run(Navigation._drive_departure(node, _paced_goal('approach'), -0.10, tx))

    assert sent[0].distance == pytest.approx(-0.10)
    assert sent[0].lease_id == 'route-lease'
    # Every HAL motion of a navigation runs at the pace it asked for (ADR-062).
    assert sent[0].pace == 'approach'
    assert code == MotionOutcome.BLOCKED and detail == 'done'
    assert not tx.unsettled


def test_failed_wall_departure_never_sends_a_waypoint() -> None:
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 1.0, 0.125, -1.5707963267948966
    state.last_contact_wall = int(Wall.SOUTH)
    goal = _goal(Pose(1.2, 0.6, 0.0))
    sent = []

    async def depart(*_: Any) -> tuple[int, str]:
        return MotionOutcome.BLOCKED, 'rear path blocked'

    async def drive(*_: Any) -> tuple[int, str]:
        sent.append(True)
        return MotionOutcome.SUCCEEDED, 'ok'

    node = _node(
        _tick=lambda *_: None, _snapshot=lambda: state,
        _field_length=3.0, _field_width=2.0,
        _footprint_radius=0.1665, _route_config=RouteConfig(0.05, 0.25),
        _drive_departure=depart, _drive_waypoint=drive,
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    node._clear_wall = lambda *args: Navigation._clear_wall(node, *args)

    code, detail = _run(Navigation._drive_route(
        node, goal, RouteTransaction('session', 0, time.monotonic() + 1.0),
    ))

    assert code == MotionOutcome.BLOCKED
    assert detail == 'wall departure: rear path blocked'
    assert not sent


def test_successful_wall_departure_replans_from_observed_pose() -> None:
    contact = LocalizationState()
    contact.pose.x, contact.pose.y, contact.pose.theta = 1.0, 0.125, -1.5707963267948966
    contact.last_contact_wall = int(Wall.SOUTH)
    contact.stamp.sec = 1
    cleared = LocalizationState()
    cleared.pose.x, cleared.pose.y, cleared.pose.theta = 1.0, 0.22, contact.pose.theta
    cleared.stamp.sec = 2
    observed = [contact]
    departures: list[tuple[float, str]] = []
    waypoints: list[Pose] = []

    async def depart(_goal: Any, distance: float, tx: RouteTransaction) -> tuple[int, str]:
        departures.append((distance, tx.lease))
        observed[0] = cleared
        return MotionOutcome.SUCCEEDED, 'motion completed'

    async def drive(_goal: Any, waypoint: Pose, _tx: RouteTransaction) -> tuple[int, str]:
        waypoints.append(waypoint)
        return MotionOutcome.SUCCEEDED, 'ok'

    node: Any = _node(
        _tick=lambda *_: None, _snapshot=lambda: observed[0],
        _seconds=Navigation._seconds, _transport_timeout=0.1,
        _field_length=3.0, _field_width=2.0,
        _footprint_radius=0.1665, _route_config=RouteConfig(0.05, 0.25),
        _drive_departure=depart,
        _await_departure_pose=lambda *args: Navigation._await_departure_pose(node, *args),
        _drive_waypoint=drive,
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    node._clear_wall = lambda *args: Navigation._clear_wall(node, *args)
    goal = _goal(Pose(1.0, 1.4, 0.0))
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0, lease='route-lease')

    code, _ = _run(Navigation._drive_route(node, goal, tx))

    assert code == MotionOutcome.SUCCEEDED
    assert len(departures) == 1 and departures[0][0] < 0.0
    assert departures[0][1] == 'route-lease'
    assert waypoints == [Pose(1.0, 1.4, 0.0)]


def test_wall_departure_requires_a_new_public_pose() -> None:
    state = LocalizationState()
    state.stamp.sec = 1
    node = _node(
        _tick=lambda *_: None, _snapshot=lambda: state,
        _seconds=Navigation._seconds, _transport_timeout=0.01,
        _field_length=3.0, _field_width=2.0,
        _footprint_radius=0.1665, _route_config=RouteConfig(0.05, 0.25),
    )
    with pytest.raises(RouteStopped) as caught:
        _run(Navigation._await_departure_pose(
            node, SimpleNamespace(), RouteTransaction('session', 0, 1.0), state,
        ))
    assert caught.value.code == MotionOutcome.ODOM_STALE


def test_old_source_stamp_is_rejected_even_when_just_received() -> None:
    message = LocalizationState()
    message.valid, message.session_id, message.stamp.sec = True, 'session', 1
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _localization=message,
        _pose_received=time.monotonic(), _pose_timeout=0.5, _seconds=Navigation._seconds,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
    )
    _, stale = Navigation._freshness(node)
    assert stale.startswith('pose aged +9.000 s on the ROS clock'), stale


def test_a_silent_source_is_stale_and_says_so() -> None:
    message = LocalizationState()
    message.valid, message.session_id, message.stamp.sec = True, 'session', 10
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _localization=message,
        _pose_received=time.monotonic() - 2.0, _pose_timeout=0.5, _seconds=Navigation._seconds,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10)),
    )
    returned, stale = Navigation._freshness(node)
    assert returned is message and stale.startswith('no newer pose for 2.0'), stale


def test_duplicate_state_does_not_renew_freshness() -> None:
    state = LocalizationState()
    state.valid, state.session_id, state.stamp.sec = True, 'session', 1
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _localization=state, _pose_received=0.0,
        _seconds=Navigation._seconds,
    )
    Navigation._on_localization(node, state)
    assert node._pose_received == 0.0


# One quarry's stack, lying across y = 0.9 m in front of x = 1.5 m.
STONES = Rectangle((1.5, 0.9), (0.32, 0.11), math.pi / 2.0)
# Half the robot's width and the margin navigation.yaml adds.
PASSING = 0.13
# A chassis turning on 0.1665 m, as _footprint_radius says.
CHASSIS = Footprint(rectangle(0.125, 0.125, 0.11))


def _admission_node(state: LocalizationState) -> Any:
    node: Any = SimpleNamespace(
        _snapshot=lambda: state, _field_length=3., _field_width=2.,
        _footprint_radius=0.1665, _route_lock=threading.Lock(),
        _route_active=False, _faulted=False, _obstacles=[STONES], _passing=PASSING,
        _contact_reach=0.1, _back_contact_reach=0.0, _footprint=CHASSIS,
    )
    node._claim = lambda: Navigation._claim(node)
    node.refusals = []
    node.get_logger = lambda: SimpleNamespace(warning=node.refusals.append)
    node._refuse = lambda reason: Navigation._refuse(node, reason)
    return node


def test_route_requires_observed_correction_and_matching_session() -> None:
    state = LocalizationState()
    state.session_id, state.correction_revision = 'current', 4
    node = _admission_node(state)
    goal = NavigateTo.Goal()
    goal.target.x, goal.target.y = 1.0, 1.0
    goal.expected_session_id, goal.min_correction_revision = 'current', 5
    assert Navigation._admit_route(node, goal) == GoalResponse.REJECT
    state.correction_revision = 5
    goal.expected_session_id = 'old'
    assert Navigation._admit_route(node, goal) == GoalResponse.REJECT
    goal.expected_session_id = 'current'
    assert Navigation._admit_route(node, goal) == GoalResponse.ACCEPT


def test_a_translation_must_end_where_the_robot_can_still_turn() -> None:
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 1.0, 0.5, -1.5707963267948966
    goal = NavigateTranslate.Goal()
    goal.distance = 0.4
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.REJECT
    goal.distance = -0.4
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.ACCEPT
    goal.distance = math.nan
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.REJECT


def test_a_translation_never_brings_the_robot_closer_to_the_stones() -> None:
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 1.0, 0.9, 0.0
    goal = NavigateTranslate.Goal()
    goal.distance = 0.33
    node = _admission_node(state)
    assert Navigation._admit_translation(node, goal) == GoalResponse.REJECT
    assert node.refusals and 'closer to a stone' in node.refusals[0]
    goal.distance = 0.3
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.ACCEPT
    # Already too close, as after a wrong estimate: backing away stays allowed.
    state.pose.x = 1.33
    goal.distance = -0.1
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.ACCEPT
    goal.distance = 0.02
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.REJECT


def test_an_approach_into_contact_is_short_and_forward() -> None:
    # Facing the stack from the turning clearance, as the gripper takes it.
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 1.25, 0.9, 0.0
    goal = NavigateTranslate.Goal()
    goal.distance, goal.contact = 0.085, True
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.ACCEPT
    goal.contact = False
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.REJECT
    goal.contact = True
    for distance in (0.2, -0.05, 0.0):
        goal.distance = distance
        assert Navigation._admit_translation(
            _admission_node(state), goal) == GoalResponse.REJECT, distance


def test_a_take_along_a_border_is_admitted_past_the_turning_clearance() -> None:
    # An approach 75 mm from a stack by the south border, overshot by 11 mm:
    # driving on would end where the robot cannot turn, but it fits, and it
    # backs off from the stack before it turns.
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 0.755, 0.299, -math.pi / 2.0
    goal = NavigateTranslate.Goal()
    goal.distance, goal.contact = 0.11, True
    node = _admission_node(state)
    node._footprint_radius, node._contact_reach = 0.195, 0.15
    assert Navigation._admit_translation(node, goal) == GoalResponse.ACCEPT
    goal.contact = False
    assert Navigation._admit_translation(node, goal) == GoalResponse.REJECT
    assert 'too close to a border' in node.refusals[0]


def test_backing_into_contact_needs_a_bay_and_stays_within_its_reach() -> None:
    # The element behind, as the Graal's pallet is when the robot backs onto it.
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 1.25, 0.9, math.pi
    goal = NavigateTranslate.Goal()
    goal.distance, goal.contact = -0.085, True
    # Without a bay (reach 0), no backing into contact.
    assert Navigation._admit_translation(_admission_node(state), goal) == GoalResponse.REJECT
    node = _admission_node(state)
    node._back_contact_reach = 0.1
    assert Navigation._admit_translation(node, goal) == GoalResponse.ACCEPT
    goal.contact = False
    assert Navigation._admit_translation(node, goal) == GoalResponse.REJECT
    goal.contact, goal.distance = True, -0.15
    assert Navigation._admit_translation(node, goal) == GoalResponse.REJECT


def test_a_route_without_a_clear_path_moves_nothing() -> None:
    state = LocalizationState()
    state.pose.x, state.pose.y, state.pose.theta = 1.0, 0.9, 0.0
    sent: list[Pose] = []

    async def drive(_goal: Any, waypoint: Pose, _tx: RouteTransaction) -> tuple[int, str]:
        sent.append(waypoint)
        return MotionOutcome.SUCCEEDED, 'ok'

    node: Any = _node(
        _tick=lambda *_: None, _snapshot=lambda: state,
        _field_length=3.0, _field_width=2.0, _obstacles=[STONES],
        _footprint_radius=0.1665, _route_config=RouteConfig(0.05, 0.25),
        _clear_wall=lambda *_: _returns((Pose(1.0, 0.9, 0.0), None)),
        _drive_waypoint=drive,
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    goal = _goal(Pose(1.4, 0.9, 0.0))
    code, detail = _run(Navigation._drive_route(
        node, goal, RouteTransaction('session', 0, time.monotonic() + 1.0)))
    assert code == MotionOutcome.NO_ROUTE and 'from stones' in detail
    assert not sent
    # Beyond the stones, the route goes around them instead of through.
    goal.request.target = Pose(2.0, 0.9, 0.0)
    code, _ = _run(Navigation._drive_route(
        node, goal, RouteTransaction('session', 0, time.monotonic() + 1.0)))
    assert code == MotionOutcome.SUCCEEDED
    assert len(sent) > 1 and sent[-1] == Pose(2.0, 0.9, 0.0)


async def _returns(value: Any) -> Any:
    return value


def test_small_moves_wait_for_the_route_like_any_motion() -> None:
    node = _admission_node(LocalizationState())
    node._route_active = True
    assert Navigation._admit_rotation(node, NavigateRotate.Goal()) == GoalResponse.REJECT
    node._route_active, node._faulted = False, True
    assert Navigation._admit_translation(node, NavigateTranslate.Goal()) == GoalResponse.REJECT
    node._faulted = False
    assert Navigation._admit_rotation(node, NavigateRotate.Goal()) == GoalResponse.ACCEPT
    assert node._route_active


def test_a_rotation_backs_away_from_a_touched_wall_first() -> None:
    contact = LocalizationState()
    contact.pose.x, contact.pose.y, contact.pose.theta = 1.0, 0.125, -1.5707963267948966
    contact.last_contact_wall = int(Wall.SOUTH)
    contact.stamp.sec = 1
    cleared = LocalizationState()
    cleared.pose.x, cleared.pose.y, cleared.pose.theta = 1.0, 0.22, contact.pose.theta
    cleared.stamp.sec = 2
    observed = [contact]
    sent: list[Any] = []

    async def depart(_goal: Any, distance: float, _tx: RouteTransaction) -> tuple[int, str]:
        sent.append(('departure', distance))
        observed[0] = cleared
        return MotionOutcome.SUCCEEDED, 'ok'

    async def motion(_goal: Any, _tx: Any, client: Any, request: Any, _label: str) -> Any:
        sent.append((client, request.angle, request.lease_id))
        return MotionOutcome.SUCCEEDED, 'ok'

    node: Any = _node(
        _tick=lambda *_: None, _snapshot=lambda: observed[0],
        _seconds=Navigation._seconds, _transport_timeout=0.1,
        _field_length=3.0, _field_width=2.0,
        _footprint_radius=0.1665, _route_config=RouteConfig(0.05, 0.25),
        _drive_departure=depart, _drive_hal_motion=motion, _rotate='rotate',
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    node._await_departure_pose = lambda *args: Navigation._await_departure_pose(node, *args)
    node._clear_wall = lambda *args: Navigation._clear_wall(node, *args)
    goal = SimpleNamespace(request=SimpleNamespace(angle=1.5))
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0, lease='lease')
    assert _run(Navigation._drive_rotation(node, goal, tx))[0] == MotionOutcome.SUCCEEDED
    assert sent[0][0] == 'departure' and sent[0][1] < 0.0
    assert sent[1] == ('rotate', pytest.approx(1.5), 'lease')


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


def _acquisition(replies: list, admission_wait: float) -> Any:
    """Serve lease replies in order, the last one repeated."""
    def request(*_: Any) -> Future:
        reply: Future[Any] = Future()
        reply.set_result(replies.pop(0) if len(replies) > 1 else replies[0])
        return reply

    return _node(
        _lease_request=request, _transport_timeout=0.1, _admission_wait=admission_wait,
    )


def test_a_withheld_authority_is_awaited_until_it_returns() -> None:
    refused = SimpleNamespace(accepted=False, session_id='session', detail='unavailable')
    granted = SimpleNamespace(accepted=True, session_id='session', lease_id='lease')
    node = _acquisition([refused, refused, granted], admission_wait=1.0)
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0)
    _run(Navigation._acquire(node, SimpleNamespace(is_cancel_requested=False), tx))
    assert tx.lease == 'lease'


def test_a_withheld_authority_is_awaited_only_for_a_bounded_time() -> None:
    refused = SimpleNamespace(accepted=False, session_id='session', detail='unavailable')
    node = _acquisition([refused], admission_wait=0.12)
    tx = RouteTransaction('session', 0, time.monotonic() + 1.0)
    started = time.monotonic()
    with pytest.raises(RouteStopped) as caught:
        _run(Navigation._acquire(node, SimpleNamespace(is_cancel_requested=False), tx))
    assert caught.value.code == MotionOutcome.HAL_REJECTED
    assert 0.05 <= time.monotonic() - started < 0.3
    assert not tx.lease


def test_another_session_is_refused_without_waiting() -> None:
    other = SimpleNamespace(accepted=False, session_id='other', detail='backend session changed')
    node = _acquisition([other], admission_wait=1.0)
    started = time.monotonic()
    with pytest.raises(RouteStopped):
        _run(Navigation._acquire(
            node, SimpleNamespace(is_cancel_requested=False),
            RouteTransaction('session', 0, time.monotonic() + 1.0),
        ))
    assert time.monotonic() - started < 0.05


def _load(state: int, front: float) -> LoadState:
    message = LoadState()
    message.state = state
    message.footprint.points = [
        Point32(x=x, y=y) for x, y in ((front, 0.16), (-0.125, 0.15), (-0.125, -0.15),
                                       (front, -0.16))]
    return message


def test_a_held_stack_widens_the_room_routes_keep() -> None:
    """ADR-047: the turning circle, the band and the final turn follow robot/load."""
    state = LocalizationState()
    state.session_id = 'current'
    node = _admission_node(state)
    node._passing_margin = 0.02
    node.get_logger = lambda: SimpleNamespace(error=lambda _: None)
    node._final_turn_problem = lambda *args: Navigation._final_turn_problem(node, *args)
    goal = NavigateTo.Goal()
    goal.target.x, goal.target.y, goal.target.theta = 0.24, 0.63, -math.pi / 2.0
    target = Pose(0.24, 0.63, -math.pi / 2.0)
    from_east, from_north = Pose(0.75, 0.36, 0.0), Pose(0.32, 1.08, 0.0)
    Navigation._on_load(node, _load(LoadState.EMPTY, 0.125))
    assert node._footprint_radius == pytest.approx(math.hypot(0.125, 0.16))
    assert node._passing == pytest.approx(0.18)
    assert Navigation._admit_route(node, goal) == GoalResponse.ACCEPT
    assert Navigation._final_turn_problem(node, from_east, [target]) == ''
    node._route_active = False
    Navigation._on_load(node, _load(LoadState.CARRYING, 0.245))
    assert node._footprint_radius == pytest.approx(math.hypot(0.245, 0.16))
    # The stack fits there, facing south...
    assert Navigation._admit_route(node, goal) == GoalResponse.ACCEPT
    # ...but turning there from the east would swing it through the west edge,
    # while arriving from the north, nearly aligned, it never meets it.
    assert 'final turn' in Navigation._final_turn_problem(node, from_east, [target])
    assert Navigation._final_turn_problem(node, from_north, [target]) == ''
    # An unset load is never read as a body.
    Navigation._on_load(node, _load(LoadState.UNKNOWN, 0.125))
    assert node._footprint_radius == pytest.approx(math.hypot(0.245, 0.16))


def _wall_node(
    state: LocalizationState, load: int, obstacles: list[Any],
) -> tuple[Any, list[Pose]]:
    """Build a node that approaches a wall from ``state``, recording its waypoints."""
    sent: list[Pose] = []

    async def drive(_goal: Any, waypoint: Pose, _tx: RouteTransaction) -> tuple[int, str]:
        sent.append(waypoint)
        return MotionOutcome.SUCCEEDED, 'ok'

    here = Pose(state.pose.x, state.pose.y, state.pose.theta)
    node = _node(
        _tick=lambda *_: None, _snapshot=lambda: state,
        _load=SimpleNamespace(state=load), _obstacles=obstacles,
        _field_length=3.0, _field_width=2.0, _footprint_radius=CHASSIS.radius,
        _docking=DockingTable(3.0, 2.0, 0.125, {wall: (0.2, 1.8 if wall in (
            Wall.EAST, Wall.WEST) else 2.8) for wall in Wall}),
        _clear_wall=lambda *_: _returns((here, None)), _drive_waypoint=drive,
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    return node, sent


def _located(x: float, y: float, bound: float = 0.0) -> LocalizationState:
    state = LocalizationState()
    state.pose.x, state.pose.y = x, y
    state.error_bound_x = state.error_bound_y = bound
    return state


def test_a_wall_approach_backs_onto_the_nearest_edge_and_says_which() -> None:
    feedback: list[Any] = []
    node, sent = _wall_node(_located(1.5, 0.45, 0.02), LoadState.EMPTY, [])
    goal = SimpleNamespace(publish_feedback=feedback.append)
    code, _, choice = _run(Navigation._drive_wall_approach(
        node, goal, RouteTransaction('session', 0, time.monotonic() + 1.0)))
    assert code == MotionOutcome.SUCCEEDED and choice is not None
    assert choice.wall is Wall.SOUTH
    # Turning room and the envelope from the edge, straight below the robot,
    # its back to the edge (ADR-065).
    assert sent[-1] == pytest.approx(Pose(1.5, CHASSIS.radius + 0.02, math.pi / 2.0))
    assert feedback and all(message.wall == int(Wall.SOUTH) for message in feedback)


def test_a_wall_is_approached_while_carrying() -> None:
    # The stack hangs in front, the rear face docks (ADR-065).
    node, sent = _wall_node(_located(1.5, 0.45), LoadState.CARRYING, [])
    code, _, choice = _run(Navigation._drive_wall_approach(
        node, _goal(Pose(0., 0., 0.)), RouteTransaction('session', 0, time.monotonic() + 1.0)))
    assert code == MotionOutcome.SUCCEEDED and choice is not None and sent


def test_without_a_dockable_edge_nothing_moves() -> None:
    # A ring of stones around the robot: every edge lies beyond it.
    ring = [Rectangle((1.5, 1.0 + dy), (1.2, 0.05), 0.0) for dy in (-0.4, 0.4)] + [
        Rectangle((1.5 + dx, 1.0), (0.05, 0.85), 0.0) for dx in (-0.6, 0.6)]
    node, sent = _wall_node(_located(1.5, 1.0), LoadState.EMPTY, ring)
    code, detail, choice = _run(Navigation._drive_wall_approach(
        node, _goal(Pose(0., 0., 0.)), RouteTransaction('session', 0, time.monotonic() + 1.0)))
    assert code == MotionOutcome.NO_ROUTE and detail.startswith('no dockable edge')
    assert choice is None and not sent


def test_only_a_sensed_approach_takes_in_a_new_correction(monkeypatch: Any) -> None:
    """A stack's face may correct the pose under the approach itself (ADR-066)."""
    monkeypatch.setattr('galileo_navigation.navigation_node.rclpy.ok', lambda: True)
    state = LocalizationState()
    state.session_id, state.correction_revision = 'current', 3
    node = _node(_snapshot=lambda: state)
    goal = SimpleNamespace(is_cancel_requested=False)
    tx = RouteTransaction('current', 3, time.monotonic() + 5.0)
    state.correction_revision = 4
    with pytest.raises(RouteStopped) as caught:
        Navigation._tick(node, tx, goal)
    assert caught.value.code == MotionOutcome.POSE_CHANGED
    tx.adopts_corrections = True
    Navigation._tick(node, tx, goal)
    assert tx.revision == 4
    # Never another session, which a restarted HAL would be.
    state.session_id = 'restarted'
    with pytest.raises(RouteStopped):
        Navigation._tick(node, tx, goal)
