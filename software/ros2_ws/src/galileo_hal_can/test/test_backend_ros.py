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
The HAL contract served over the CAN backend, against a fake motor board.

The whole stack of the robot above the bus: HalNode, CanBackend, MotorBoard and
the catalogue codec, with an in-memory bus in place of SocketCAN.
"""

import math
import time
from typing import Any, Iterator

from fake_board import FakeMotorBoard, LoopbackBus, STALL
from galileo_can_catalog import load_catalog
from galileo_hal_can.backend import CanBackend
from galileo_hal_can.board import LinkError
from galileo_hal_core.hal_node import HalNode
from galileo_interfaces.action import GoToPose, Recalibrate, Translate
from galileo_interfaces.msg import HalStatus, LocalizationState, MotionOutcome
from galileo_interfaces.srv import InitializePose, MotionLease
from hal_harness import arguments, Harness, START
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter


class FakeBoardHarness(Harness):
    """The HAL, with a fake board on the other end of an in-memory bus."""

    def __init__(self) -> None:
        self.bus = LoopbackBus()
        self.board = FakeMotorBoard(load_catalog(), self.bus.board)
        super().__init__(CanBackend(lambda settings, catalog: self.bus.pi))

    def close(self) -> None:
        super().close()
        self.board.close()
        self.bus.pi.close()


@pytest.fixture
def harness() -> Iterator[FakeBoardHarness]:
    rclpy.init(args=arguments())
    subject = FakeBoardHarness()
    try:
        yield subject
    finally:
        subject.close()
        rclpy.shutdown()


def _send(harness: FakeBoardHarness, client: ActionClient, goal: Any) -> Any:
    handle = harness.result(client.send_goal_async(goal))
    assert handle.accepted
    return harness.result(handle.get_result_async()).result


def test_the_robot_starts_where_the_operator_put_it(harness: FakeBoardHarness) -> None:
    """The starting pose is declared to the board before the HAL is ready."""
    harness.ready()
    harness.wait_for(lambda: bool(harness.states), 'a pose')
    state = harness.states[-1]
    assert (state.pose.x, state.pose.y) == pytest.approx(START[:2], abs=1e-3)
    assert state.correction_revision == 1 and state.valid


def test_the_boards_stall_window_is_read_from_the_board(harness: FakeBoardHarness) -> None:
    """How long a motion may stall is the board's own, readable and never set."""
    harness.ready()
    assert harness.hal.get_parameter('board.stall_window').value == pytest.approx(STALL, abs=1e-3)
    changed = harness.hal.set_parameters([Parameter('board.stall_window', value=1.0)])
    assert not changed[0].successful


def test_a_translation_runs_on_the_board_under_its_caps(harness: FakeBoardHarness) -> None:
    """The board drives, once, under the lower of its profile and the HAL's caps."""
    harness.ready()
    goal = Translate.Goal()
    goal.distance = 0.15
    result = _send(harness, harness.translate, goal)
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
    assert list(harness.board.executed.values()) == [1]
    assert harness.board.table_pose.x == pytest.approx(START[0] + 0.15, abs=2e-3)


def test_a_sensed_approach_names_the_stack_ahead(harness: FakeBoardHarness) -> None:
    """Forward into a stack: the board stops on its ToF sensors, the face is a landmark."""
    harness.ready()
    goal = Translate.Goal()
    goal.distance, goal.sensed = 0.3, True
    result = _send(harness, harness.translate, goal)
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
    sent = harness.bus.sent(harness.board.catalog, 'pi', 'motion_approach')[-1]
    assert sent['direction'] == 'x_positive' and sent['landmark']
    # The plate face 0.1 m ahead of the reference point on the face.
    assert sent['coordinate'] == pytest.approx(0.645, abs=1e-4)
    assert sent['distance'] == pytest.approx(0.3, abs=1e-3)
    assert sent['tolerance'] == pytest.approx(0.007, abs=1e-3)
    # The sensors look ahead only.
    goal.distance = -0.1
    assert not harness.result(harness.translate.send_goal_async(goal)).accepted


def test_an_approach_nothing_saw_is_a_stall(harness: FakeBoardHarness) -> None:
    harness.ready()
    harness.board.approach_verdict = 'stalled'
    goal = Translate.Goal()
    goal.distance, goal.sensed = 0.1, True
    result = _send(harness, harness.translate, goal)
    assert result.outcome.code == MotionOutcome.BLOCKED, result.outcome.detail


def test_a_goto_reaches_its_target_in_three_phases(harness: FakeBoardHarness) -> None:
    """Rotate towards the target, drive, rotate to the final heading."""
    harness.ready()
    goal = GoToPose.Goal()
    goal.target.x, goal.target.y, goal.target.theta = 0.8, 1.2, 0.0
    result = _send(harness, harness.goto, goal)
    assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
    pose = harness.board.table_pose
    assert (pose.x, pose.y, pose.theta) == pytest.approx((0.8, 1.2, 0.0), abs=3e-3)


def test_a_declared_pose_is_published_before_the_reply(harness: FakeBoardHarness) -> None:
    """The board's revision comes back, and the HAL publishes it before answering."""
    harness.ready()
    assert harness.status is not None
    request = InitializePose.Request()
    request.session_id = harness.status.session_id
    request.pose.x, request.pose.y, request.pose.theta = 1.0, 1.5, 0.0
    request.error_bound_x = request.error_bound_y = 0.02
    request.error_bound_theta = 0.05
    reply = harness.result(harness.initialize.call_async(request))
    assert reply.accepted, reply.detail
    assert reply.correction_revision == 2
    harness.wait_for(
        lambda: any(state.correction_revision == 2 and math.isclose(state.pose.x, 1.0,
                                                                    abs_tol=1e-3)
                    for state in harness.states),
        'the declared pose',
    )


def test_an_emergency_stop_stops_the_board_at_once(harness: FakeBoardHarness) -> None:
    """The withdrawn grant reaches the board, which stops and forgets the motion."""
    harness.ready()
    goal = Translate.Goal()
    goal.distance = 1.0
    handle = harness.result(harness.translate.send_goal_async(goal))
    assert handle.accepted
    harness.wait_for(lambda: harness.board.state == 'running', 'the board driving')
    time.sleep(0.2)
    harness.call_estop(True)
    result = harness.result(handle.get_result_async()).result
    assert result.outcome.code == MotionOutcome.ESTOPPED
    harness.wait_for(lambda: harness.board.state == 'stopped', 'the board stopped')
    assert harness.board.cause == 'revoked'


def test_a_right_to_drive_bounded_by_the_lease_ends_with_the_lease() -> None:
    """The board stops before the lease runs out: the lease ended it, not the link."""
    # A wide margin makes the board stop well before the HAL sees the lease
    # deadline pass, which a 5 ms margin leaves to the scheduling.
    rclpy.init(args=arguments(**{'can.grant_margin': 0.2}))
    harness = FakeBoardHarness()
    try:
        harness.ready()
        assert harness.status is not None
        lease = harness.client.create_client(MotionLease, 'motion/lease')
        assert lease.wait_for_service(timeout_sec=3.0)
        request = MotionLease.Request()
        request.operation = MotionLease.Request.ACQUIRE
        request.session_id = harness.status.session_id
        request.duration = 0.6
        grant = harness.result(lease.call_async(request))
        assert grant.accepted, grant.detail
        goal = Translate.Goal()
        goal.distance, goal.lease_id = 1.0, grant.lease_id
        result = _send(harness, harness.translate, goal)
        assert result.outcome.code == MotionOutcome.AUTHORITY_LOST, result.outcome
        assert harness.board.cause == 'expired'
    finally:
        harness.close()
        rclpy.shutdown()


def _dock(harness: FakeBoardHarness, wall: int = Recalibrate.Goal.WALL_WEST) -> Any:
    goal = Recalibrate.Goal()
    goal.wall = wall
    return _send(harness, harness.recalibrate, goal)


@pytest.mark.parametrize('verdict, code, evidence', [
    ('confirmed', MotionOutcome.CONTACT_CONFIRMED, LocalizationState.CONTACT_CONFIRMED),
    ('inferred', MotionOutcome.CONTACT_INFERRED, LocalizationState.CONTACT_INFERRED),
])
def test_a_docking_lands_the_boards_contact_in_the_public_pose(
    harness: FakeBoardHarness, verdict: str, code: int, evidence: int,
) -> None:
    """The board judges the contact; the HAL answers once it published its revision."""
    harness.ready()
    harness.board.dock_verdict = verdict
    result = _dock(harness)
    assert result.outcome.code == code, result.outcome.detail
    contact = harness.backend.estimate()
    assert contact is not None and contact.revision == 2
    assert contact.last_contact_wall == Recalibrate.Goal.WALL_WEST
    assert harness.states[-1].correction_revision == 2
    assert harness.states[-1].last_contact_wall == Recalibrate.Goal.WALL_WEST
    # Measured by the rear switches, or inferred when they stay silent (ADR-065).
    assert harness.states[-1].contact_evidence == evidence
    # Across the edge and heading pinned (PARAMETERS: rear face 0.1 m), along kept.
    pose = harness.states[-1].pose
    assert (pose.x, pose.y) == pytest.approx((0.1, START[1]), abs=2e-3)
    sent = harness.bus.sent(harness.board.catalog, 'pi', 'motion_dock')
    assert sent[-1]['direction'] == 'x_negative'
    assert (sent[-1]['span_min'], sent[-1]['span_max']) == pytest.approx((0.3, 1.7))
    # A declaration forgets the contact.
    assert harness.status is not None
    request = InitializePose.Request()
    request.session_id = harness.status.session_id
    request.pose.x, request.pose.y, request.pose.theta = 1.0, 1.0, 0.0
    request.error_bound_x = request.error_bound_y = request.error_bound_theta = 0.05
    assert harness.result(harness.initialize.call_async(request)).accepted
    declared = harness.backend.estimate()
    assert declared is not None and declared.last_contact_wall == -1


@pytest.mark.parametrize('verdict, code', [
    ('unconfirmed', MotionOutcome.CONTACT_UNCONFIRMED),
    ('no_contact', MotionOutcome.NO_CONTACT),
])
def test_a_docking_that_proves_nothing_corrects_nothing(
    harness: FakeBoardHarness, verdict: str, code: int,
) -> None:
    """Only a contact the board believes moves the correction."""
    harness.ready()
    harness.board.dock_verdict = verdict
    result = _dock(harness)
    assert result.outcome.code == code, result.outcome.detail
    estimate = harness.backend.estimate()
    assert estimate is not None and estimate.revision == 1
    assert estimate.last_contact_wall == -1


def test_a_docking_beyond_the_boards_budget_is_refused(harness: FakeBoardHarness) -> None:
    """The board announced its approach budget: the HAL refuses before accepting."""
    harness.ready()
    goal = Recalibrate.Goal()
    goal.wall = Recalibrate.Goal.WALL_WEST
    # PARAMETERS docking span: only the west edge is free; the start stands
    # 0.4 m from it, inside the fake board's 0.5 m. Move it out of reach.
    harness.board.dock_residual = 0.0
    request = InitializePose.Request()
    assert harness.status is not None
    request.session_id = harness.status.session_id
    request.pose.x, request.pose.y, request.pose.theta = 1.0, 1.0, math.pi
    request.error_bound_x = request.error_bound_y = request.error_bound_theta = 0.05
    assert harness.result(harness.initialize.call_async(request)).accepted
    handle = harness.result(harness.recalibrate.send_goal_async(goal))
    assert not handle.accepted
    assert not harness.bus.sent(harness.board.catalog, 'pi', 'motion_dock')


def test_a_restarted_board_faults_the_hal_until_it_restarts(harness: FakeBoardHarness) -> None:
    """Rearming the emergency stop cannot bring back a correction the board forgot."""
    harness.ready()
    harness.board.reboot()
    harness.wait_for(lambda: harness.in_state(HalStatus.FAULT), 'FAULT')
    assert harness.status is not None and 'restarted' in harness.status.detail
    harness.call_estop(True)
    harness.call_estop(False)
    time.sleep(0.2)
    assert harness.in_state(HalStatus.FAULT)


def test_the_hal_does_not_start_without_its_board() -> None:
    """No answer to link_open: the HAL fails at startup instead of serving a dead robot."""
    rclpy.init(args=arguments(**{'can.link_timeout': 0.3}))
    bus = LoopbackBus()
    try:
        with pytest.raises(LinkError, match='did not answer'):
            HalNode('hal_can', CanBackend(lambda settings, catalog: bus.pi))
    finally:
        rclpy.shutdown()
