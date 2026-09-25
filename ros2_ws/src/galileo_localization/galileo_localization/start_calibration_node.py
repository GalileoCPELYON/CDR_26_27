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

"""Run the on-demand start sequence above the HAL and navigation contracts."""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from action_msgs.msg import GoalStatus
from galileo_config.geometry import is_finite_pose, is_pose_within_field, Pose
from galileo_config.walls import Wall
from galileo_interfaces.action import CalibrateStart, NavigateTo, Recalibrate
from galileo_interfaces.msg import LocalizationState, MotionOutcome
from galileo_interfaces.srv import InitializePose, MotionLease
from galileo_localization.sequence import (
    ConsistencyConfig,
    contact_inconsistency,
    Envelope,
    odom_from_base,
    StartPlan,
    validate_consistency_config,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future


SIDES = {
    CalibrateStart.Goal.SIDE_YELLOW: 'yellow',
    CalibrateStart.Goal.SIDE_BLUE: 'blue',
}
PLACEMENTS = (CalibrateStart.Goal.PLACED_AT_CORNER, CalibrateStart.Goal.KEEP_ESTIMATE)
FLOAT_PARAMETERS = (
    'field.length_x', 'field.width_y', 'robot.footprint_radius',
    'placement.position_bound', 'placement.heading_bound',
    'calibrated.position_bound', 'calibrated.heading_bound',
    'consistency.position_margin', 'consistency.heading_margin',
    'consistency.heading_agreement', 'timeout',
    'transport_timeout', 'pose_timeout', 'lease_duration', 'result_grace',
)
SUCCESS_CODES = (MotionOutcome.SUCCEEDED, MotionOutcome.CONTACT_INFERRED)


class SequenceStopped(Exception):
    """The sequence must stop and settle before reporting this outcome."""

    def __init__(self, code: int, detail: str) -> None:
        super().__init__(detail)
        self.code = code


@dataclass
class SequenceRun:
    """Every remote operation the running sequence may still owe a settlement."""

    goal: Any
    deadline: float
    session: str = ''
    lease: str = ''
    renewal: Any = None
    renew_at: float = 0.0
    renew_deadline: float = 0.0
    pending: Any = None
    child: Any = None


class StartCalibration(Node):
    """Declare or keep the pose, dock two edges, then park at the start pose."""

    def __init__(self) -> None:
        super().__init__('start_calibration')
        self._declare_parameters()
        self._load_parameters()
        self._run_lock = threading.Lock()
        self._pose_lock = threading.Lock()
        self._running = False
        self._localization: Optional[LocalizationState] = None
        # Last state of the revision a correction replaced: the envelope the
        # consistency check judges that correction against.
        self._superseded: Optional[LocalizationState] = None
        self._pose_received = 0.0
        self._server: Optional[ActionServer] = None
        self._initialize = self.create_client(InitializePose, 'localization/initialize')
        self._lease_client = self.create_client(MotionLease, 'motion/lease')
        self._recalibrate = ActionClient(self, Recalibrate, 'motion/recalibrate')
        self._navigate = ActionClient(self, NavigateTo, 'navigation/navigate_to')
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._readiness_timer = self.create_timer(
            0.2, self._advertise_when_ready, clock=self._steady_clock,
        )

    def _declare_parameters(self) -> None:
        read_only = ParameterDescriptor(
            read_only=True,
            description='Loaded at startup; restart the node to apply a new value.',
        )
        for name in FLOAT_PARAMETERS:
            self.declare_parameter(name, 0.0, read_only)
        for side in SIDES.values():
            for pose in ('placement', 'start'):
                for axis in ('x', 'y', 'theta'):
                    self.declare_parameter(f'{side}.{pose}.{axis}', math.nan, read_only)
            self.declare_parameter(
                f'{side}.stages.walls', rclpy.Parameter.Type.INTEGER_ARRAY, read_only,
            )
            for axis in ('x', 'y', 'theta'):
                self.declare_parameter(
                    f'{side}.stages.{axis}', rclpy.Parameter.Type.DOUBLE_ARRAY, read_only,
                )

    def _load_parameters(self) -> None:
        def value(name: str) -> float:
            return float(self.get_parameter(name).value)

        for name in FLOAT_PARAMETERS:
            if not math.isfinite(value(name)) or value(name) <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        self._field_length = value('field.length_x')
        self._field_width = value('field.width_y')
        footprint_radius = value('robot.footprint_radius')
        self._timeout = value('timeout')
        self._transport_timeout = value('transport_timeout')
        self._pose_timeout = value('pose_timeout')
        self._lease_duration = value('lease_duration')
        self._result_grace = value('result_grace')
        if self._lease_duration > MotionLease.Request.MAX_DURATION:
            raise ValueError('lease_duration exceeds MotionLease.MAX_DURATION')
        self._consistency = ConsistencyConfig(
            placement_position_bound=value('placement.position_bound'),
            placement_heading_bound=value('placement.heading_bound'),
            position_margin=value('consistency.position_margin'),
            heading_margin=value('consistency.heading_margin'),
            heading_agreement=value('consistency.heading_agreement'),
        )
        validate_consistency_config(self._consistency)
        self._calibrated_position_bound = value('calibrated.position_bound')
        self._calibrated_heading_bound = value('calibrated.heading_bound')
        if (self._calibrated_position_bound > self._consistency.placement_position_bound
                or self._calibrated_heading_bound > self._consistency.placement_heading_bound):
            raise ValueError('a completed sequence cannot vouch for less than a hand placement')
        self._plans: Dict[int, StartPlan] = {}
        for constant, side in SIDES.items():
            def pose(name: str, side: str = side) -> Pose:
                return Pose(*(value(f'{side}.{name}.{axis}') for axis in ('x', 'y', 'theta')))

            walls = list(self.get_parameter(f'{side}.stages.walls').value or ())
            stagings = [
                list(self.get_parameter(f'{side}.stages.{axis}').value or ())
                for axis in ('x', 'y', 'theta')
            ]
            if len(walls) < 2 or any(len(values) != len(walls) for values in stagings):
                raise ValueError(f'{side}.stages must list at least two complete contacts')
            plan = StartPlan(
                placement=pose('placement'),
                stages=tuple(
                    (Wall(int(wall)), Pose(float(x), float(y), float(theta)))
                    for wall, x, y, theta in zip(walls, *stagings)
                ),
                start=pose('start'),
            )
            if not all(is_finite_pose(item) for item in (
                plan.placement, plan.start, *(staging for _, staging in plan.stages),
            )):
                raise ValueError(f'{side} start sequence poses must be finite')
            # The first contact starts with a turn on the spot. Fail at startup,
            # not in front of the referee, if a placement anywhere inside the
            # declared envelope could scrape a wall while turning.
            if not is_pose_within_field(
                plan.placement, self._field_length, self._field_width,
                footprint_radius + self._consistency.placement_position_bound,
            ):
                raise ValueError(
                    f'{side} placement envelope leaves no room to turn next to the walls'
                )
            self._plans[constant] = plan

    @staticmethod
    def _seconds(message: LocalizationState) -> float:
        return float(message.stamp.sec) + float(message.stamp.nanosec) * 1e-9

    def _on_localization(self, message: LocalizationState) -> None:
        pose = Pose(message.pose.x, message.pose.y, message.pose.theta)
        if not message.session_id or not is_finite_pose(pose):
            return
        with self._pose_lock:
            old = self._localization
            if old is not None and old.session_id == message.session_id:
                if self._seconds(message) <= self._seconds(old):
                    return
                if message.correction_revision < old.correction_revision:
                    return
                if message.correction_revision > old.correction_revision:
                    self._superseded = old
            self._localization = message
            self._pose_received = time.monotonic()

    def _snapshot(self) -> Optional[LocalizationState]:
        with self._pose_lock:
            message, received = self._localization, self._pose_received
        if message is None or not message.valid:
            return None
        age = self.get_clock().now().nanoseconds * 1e-9 - self._seconds(message)
        if not -0.1 <= age <= self._pose_timeout:
            return None
        if time.monotonic() - received > self._pose_timeout:
            return None
        return message

    def _advertise_when_ready(self) -> None:
        if self._server is not None or self._snapshot() is None:
            return
        if not (self._initialize.service_is_ready()
                and self._lease_client.service_is_ready()
                and self._recalibrate.server_is_ready()
                and self._navigate.server_is_ready()):
            return
        self._server = ActionServer(
            self, CalibrateStart, 'localization/calibrate_start',
            execute_callback=self._execute, goal_callback=self._admit,
            cancel_callback=self._accept_cancel,
        )
        self._readiness_timer.cancel()
        self.get_logger().info('Start calibration is READY')

    def _admit(self, request: CalibrateStart.Goal) -> GoalResponse:
        # An unset placement is refused: guessing it would either declare a
        # corner pose the robot is not at, or trust an estimate nobody vouched for.
        if (request.side not in self._plans or request.placement not in PLACEMENTS
                or not math.isfinite(request.timeout)
                or request.timeout < 0.0 or self._snapshot() is None):
            return GoalResponse.REJECT
        with self._run_lock:
            if self._running:
                return GoalResponse.REJECT
            self._running = True
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle: Any) -> CalibrateStart.Result:
        budget = float(goal_handle.request.timeout) or self._timeout
        run = SequenceRun(goal_handle, time.monotonic() + min(budget, self._timeout))
        code: int = MotionOutcome.INTERNAL_ERROR
        detail = 'sequence did not execute'
        try:
            code, detail = await self._run_sequence(run)
        except SequenceStopped as error:
            code, detail = error.code, str(error)
        except Exception as error:
            code, detail = MotionOutcome.INTERNAL_ERROR, str(error)
            self.get_logger().error(f'Start calibration failed internally: {error}')
        finally:
            if not await self._settle(run):
                code = MotionOutcome.TRANSPORT_LOST
                detail = f'{detail}; a delegated step could not be confirmed stopped'
            with self._run_lock:
                self._running = False
        if code == MotionOutcome.SUCCEEDED:
            goal_handle.succeed()
            self.get_logger().info(detail)
        elif code == MotionOutcome.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
            self.get_logger().warning(f'Start calibration stopped: {detail}')
        result = CalibrateStart.Result()
        result.outcome.code, result.outcome.detail = int(code), detail
        with self._pose_lock:
            state = self._localization
        if state is not None:
            result.pose = state.pose
            result.session_id = state.session_id
            result.correction_revision = state.correction_revision
        return result

    async def _run_sequence(self, run: SequenceRun) -> Tuple[int, str]:
        plan = self._plans[int(run.goal.request.side)]
        run.session = self._require_state().session_id
        count = len(plan.stages)

        if run.goal.request.placement == CalibrateStart.Goal.PLACED_AT_CORNER:
            self._feedback(run, CalibrateStart.Feedback.STEP_DECLARE_PLACEMENT, 0, 0, count)
            await self._acquire(run)
            await self._await_revision(run, await self._declare(
                run, plan.placement, self._consistency.placement_position_bound,
                self._consistency.placement_heading_bound,
            ))
            await self._release(run)

        heading_fixed = False
        for index, (wall, staging) in enumerate(plan.stages):
            self._feedback(run, CalibrateStart.Feedback.STEP_REACH_STAGING, wall, index, count)
            code, detail = await self._navigate_to(run, staging)
            if code != MotionOutcome.SUCCEEDED:
                return code, f'{wall.name} staging: {detail}'
            self._feedback(run, CalibrateStart.Feedback.STEP_DOCK, wall, index, count)
            before = self._require_state()
            await self._acquire(run)
            docking = Recalibrate.Goal()
            docking.wall = int(wall)
            docking.lease_id = run.lease
            code, detail, reply = await self._delegate(
                run, self._recalibrate, docking, f'{wall.name} contact',
            )
            if code != MotionOutcome.CONTACT_INFERRED:
                return code, f'{wall.name} contact: {detail}'
            await self._release(run)
            after = await self._await_revision(run, int(reply.correction_revision))
            with self._pose_lock:
                superseded = self._superseded
            if (superseded is not None and superseded.session_id == before.session_id
                    and superseded.correction_revision == before.correction_revision):
                before = superseded
            problem = contact_inconsistency(
                wall,
                Envelope(
                    Pose(before.map_from_odom.x, before.map_from_odom.y,
                         before.map_from_odom.theta),
                    before.error_bound_x, before.error_bound_y, before.error_bound_theta,
                ),
                Pose(after.map_from_odom.x, after.map_from_odom.y, after.map_from_odom.theta),
                odom_from_base(
                    Pose(after.map_from_odom.x, after.map_from_odom.y,
                         after.map_from_odom.theta),
                    Pose(after.pose.x, after.pose.y, after.pose.theta),
                ),
                heading_fixed,
                self._consistency,
            )
            if problem is not None:
                return MotionOutcome.CALIBRATION_INCONSISTENT, f'{problem}; place the robot again'
            heading_fixed = True

        self._feedback(run, CalibrateStart.Feedback.STEP_REACH_START, 0, count, count)
        code, detail = await self._navigate_to(run, plan.start)
        if code != MotionOutcome.SUCCEEDED:
            return code, f'start pose: {detail}'
        # Two perpendicular edges, each judged consistent with the envelope it
        # corrected, now vouch for the pose (ADR-022 amendment). Declared once
        # parked: a declaration forgets the last contact, which navigation
        # still needs to back away from a wall before turning.
        await self._acquire(run)
        parked = self._require_state()
        await self._await_revision(run, await self._declare(
            run, Pose(parked.pose.x, parked.pose.y, parked.pose.theta),
            self._calibrated_position_bound, self._calibrated_heading_bound,
        ))
        await self._release(run)
        return (
            MotionOutcome.SUCCEEDED,
            'calibrated on two edges, parked at the start pose, envelope tightened',
        )

    def _require_state(self) -> LocalizationState:
        state = self._snapshot()
        if state is None:
            raise SequenceStopped(MotionOutcome.ODOM_STALE, 'localization is stale')
        return state

    def _tick(self, run: SequenceRun) -> None:
        if not rclpy.ok():
            raise SequenceStopped(MotionOutcome.TRANSPORT_LOST, 'ROS is shutting down')
        if run.goal.is_cancel_requested:
            raise SequenceStopped(MotionOutcome.CANCELED, 'start calibration canceled')
        now = time.monotonic()
        if now >= run.deadline:
            raise SequenceStopped(MotionOutcome.TIMEOUT, 'start calibration deadline expired')
        state = self._snapshot()
        if state is not None and state.session_id != run.session:
            raise SequenceStopped(MotionOutcome.POSE_CHANGED, 'HAL session changed')
        if run.renewal is not None:
            if run.renewal.done():
                reply = run.renewal.result()
                if (not reply.accepted or reply.session_id != run.session
                        or reply.lease_id != run.lease):
                    raise SequenceStopped(MotionOutcome.AUTHORITY_LOST, 'motion lease was lost')
                run.renewal = None
            elif now >= run.renew_deadline:
                raise SequenceStopped(MotionOutcome.TRANSPORT_LOST, 'lease renewal response lost')
        if run.lease and run.renewal is None and now >= run.renew_at:
            run.renewal = self._lease_request(MotionLease.Request.RENEW, run.session, run.lease)
            run.renew_deadline = now + self._transport_timeout
            run.renew_at = now + self._lease_duration / 3.0

    async def _wait(self, future: Optional[Future], timeout: float) -> None:
        """Yield to other callbacks until ``future`` is done or ``timeout`` elapses."""
        wake: Future[None] = Future()

        def done(_: Any = None) -> None:
            if not wake.done():
                wake.set_result(None)

        if future is not None:
            future.add_done_callback(done)
        timer = self.create_timer(max(timeout, 1e-3), done, clock=self._steady_clock)
        try:
            await wake
        finally:
            self.destroy_timer(timer)

    async def _await(
        self, future: Any, timeout: float, tick: Optional[Callable[[], None]] = None,
    ) -> Any:
        """Bound every remote wait, including one that never completes."""
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() >= deadline:
                raise SequenceStopped(MotionOutcome.TRANSPORT_LOST, 'response deadline expired')
            if tick is not None:
                tick()
            await self._wait(future, min(0.02, max(0.0, deadline - time.monotonic())))
        if tick is not None:
            tick()
        return future.result()

    def _lease_request(self, operation: int, session: str, lease: str) -> Any:
        request = MotionLease.Request()
        request.operation = operation
        request.session_id = session
        request.lease_id = lease
        request.duration = self._lease_duration
        return self._lease_client.call_async(request)

    async def _acquire(self, run: SequenceRun) -> None:
        reply = await self._await(
            self._lease_request(MotionLease.Request.ACQUIRE, run.session, ''),
            self._transport_timeout, lambda: self._tick(run),
        )
        if not reply.accepted or reply.session_id != run.session:
            raise SequenceStopped(MotionOutcome.HAL_REJECTED, f'motion lease: {reply.detail}')
        run.lease = reply.lease_id
        run.renew_at = time.monotonic() + self._lease_duration / 3.0

    async def _release(self, run: SequenceRun) -> None:
        """Hand the HAL back so navigation can take its own route lease."""
        lease, run.lease, run.renewal = run.lease, '', None
        if not lease:
            return
        reply = await self._await(
            self._lease_request(MotionLease.Request.RELEASE, run.session, lease),
            self._transport_timeout,
        )
        if not reply.accepted:
            raise SequenceStopped(MotionOutcome.AUTHORITY_LOST, 'motion lease was lost')

    async def _declare(
        self, run: SequenceRun, pose: Pose, position_bound: float, heading_bound: float,
    ) -> int:
        request = InitializePose.Request()
        request.pose.x, request.pose.y, request.pose.theta = pose.x, pose.y, pose.theta
        request.error_bound_x = position_bound
        request.error_bound_y = position_bound
        request.error_bound_theta = heading_bound
        request.session_id = run.session
        request.lease_id = run.lease
        # The HAL replies once the declared pose is on the wire, which takes
        # up to one odometry freshness budget on top of the round trip.
        reply = await self._await(
            self._initialize.call_async(request),
            self._transport_timeout + self._pose_timeout, lambda: self._tick(run),
        )
        if not reply.accepted or reply.session_id != run.session:
            raise SequenceStopped(
                MotionOutcome.HAL_REJECTED, f'pose declaration: {reply.detail}',
            )
        return int(reply.correction_revision)

    async def _await_revision(self, run: SequenceRun, revision: int) -> LocalizationState:
        """Observe a correction in this node's own subscription before using it."""
        deadline = time.monotonic() + self._transport_timeout + self._pose_timeout
        while time.monotonic() < deadline:
            self._tick(run)
            state = self._snapshot()
            if state is not None and state.correction_revision >= revision:
                return state
            await self._wait(None, 0.02)
        raise SequenceStopped(
            MotionOutcome.ODOM_STALE, f'correction revision {revision} was never observed',
        )

    async def _navigate_to(self, run: SequenceRun, target: Pose) -> Tuple[int, str]:
        # Navigation reads the same state through its own subscription and may
        # not have seen the revision this node just observed. Its rejection is
        # ambiguous, so it is retried only within one transport budget.
        retry_until = time.monotonic() + self._transport_timeout
        while True:
            state = self._require_state()
            goal = NavigateTo.Goal()
            goal.target.x, goal.target.y, goal.target.theta = target.x, target.y, target.theta
            goal.expected_session_id = run.session
            goal.min_correction_revision = state.correction_revision
            goal.timeout = max(0.1, run.deadline - time.monotonic())
            code, detail, result = await self._delegate(run, self._navigate, goal, 'navigation')
            if result is not None or time.monotonic() >= retry_until:
                return code, detail
            await self._wait(None, 0.05)

    async def _delegate(
        self, run: SequenceRun, client: Any, goal: Any, label: str,
    ) -> Tuple[int, str, Any]:
        """
        Run one delegated action to its terminal state, never trusting a blank.

        The result is None only when the goal was refused at admission.
        """
        run.pending = client.send_goal_async(goal)
        handle = await self._await(
            run.pending, self._transport_timeout, lambda: self._tick(run),
        )
        run.pending = None
        if not handle.accepted:
            return MotionOutcome.HAL_REJECTED, f'{label} was rejected', None
        run.child = handle
        response = await self._await(
            handle.get_result_async(),
            max(0.0, run.deadline - time.monotonic()) + self._result_grace,
            lambda: self._tick(run),
        )
        run.child = None
        status = int(response.status)
        code = int(response.result.outcome.code)
        detail = str(response.result.outcome.detail)
        if code == MotionOutcome.UNKNOWN:
            # An unset result is not a success (ADR-023).
            return (
                MotionOutcome.INTERNAL_ERROR,
                f'{label} returned no verdict (ROS goal status {status})',
                response.result,
            )
        if code in SUCCESS_CODES and status != GoalStatus.STATUS_SUCCEEDED:
            return (
                MotionOutcome.INTERNAL_ERROR,
                f'{label} claimed success on a goal terminated with status {status}',
                response.result,
            )
        return code, detail, response.result

    async def _settle(self, run: SequenceRun) -> bool:
        """Stop the delegated step and hand the HAL back, all within bounds."""
        settled = True
        try:
            if run.pending is not None:
                # A goal request still in flight may be accepted later and run
                # unobserved; it is settled like any other running step.
                handle = await self._await(run.pending, self._transport_timeout)
                if handle.accepted:
                    run.child = handle
            if run.child is not None:
                run.child.cancel_goal_async()
                await self._await(run.child.get_result_async(), self._result_grace)
        except SequenceStopped as error:
            self.get_logger().warning(f'Start calibration reconciliation: {error}')
            settled = False
        try:
            await self._release(run)
        except SequenceStopped as error:
            # An unreleased lease still expires on its own within one duration,
            # and the HAL inhibits motion on expiry.
            self.get_logger().warning(f'Start calibration lease release: {error}')
        return settled

    def _feedback(
        self, run: SequenceRun, step: int, wall: int, index: int, count: int,
    ) -> None:
        message = CalibrateStart.Feedback()
        message.step = step
        message.wall = int(wall)
        message.contact_index = index
        message.contact_count = count
        run.goal.publish_feedback(message)


def main() -> None:
    """Run the start sequence on one thread; its waits are coroutines."""
    rclpy.init()
    node = StartCalibration()
    # The sequence suspends at every wait, so state, replies and cancellation
    # keep flowing on the single thread of a far cheaper executor.
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
