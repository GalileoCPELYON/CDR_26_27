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

"""Execute routes and small moves under expiring HAL ownership with bounded fault recovery."""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time
from typing import Any, Awaitable, Callable, List, Optional, Tuple

from action_msgs.msg import GoalStatus
from galileo_config.body import Footprint
from galileo_config.docking import choose_wall, DockingTable, WallChoice
from galileo_config.field_map import Circle, Obstacle, Rectangle
from galileo_config.geometry import (
    is_finite_pose,
    is_pose_within_field,
    normalize_angle,
    Pose,
)
from galileo_config.routes import leg_keeps_clear, NoRoute, plan_route
from galileo_config.walls import Wall
from galileo_interfaces.action import (
    ApproachWall,
    GoToPose,
    NavigateRotate,
    NavigateTo,
    NavigateTranslate,
    Rotate,
    Translate,
)
from galileo_interfaces.msg import (
    GameElement,
    GameState,
    LoadState,
    LocalizationState,
    MotionOutcome,
)
from galileo_interfaces.srv import MotionLease
from galileo_navigation.planner import (
    plan_wall_departure,
    RouteConfig,
    validate_route_config,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_srvs.srv import Trigger


# Between two lease requests while motion authority is withheld.
ADMISSION_RETRY = 0.05


def obstacles_of(message: GameState) -> List[Obstacle]:
    """Return the shapes of the elements believed to hold stones, or the Graal (ADR-042)."""
    obstacles: List[Obstacle] = []
    for element in message.elements:
        if element.stones == 0:
            continue
        if element.shape == GameElement.CIRCLE:
            obstacles.append(Circle((element.x, element.y), element.radius))
        else:
            obstacles.append(
                Rectangle((element.x, element.y), (element.length, element.width), element.yaw))
    return obstacles


def _pace(goal: Any) -> str:
    """Return the pace every HAL motion of ``goal`` runs at (ADR-062)."""
    # The HAL checks the name; a wall approach names none, its docking has
    # the board's own profile.
    return str(getattr(goal.request, 'pace', ''))


class RouteStopped(Exception):
    """A route must stop and reconcile before reporting this outcome."""

    def __init__(self, code: int, detail: str) -> None:
        super().__init__(detail)
        self.code = code


@dataclass
class RouteTransaction:
    """Own every pending remote operation until terminal state or lease expiry."""

    session: str
    revision: int
    deadline: float
    lease: str = ''
    pending: Any = None
    handle: Any = None
    result: Any = None
    renewal: Any = None
    renew_at: float = 0.0
    renew_deadline: float = 0.0
    unsettled: bool = False
    # A sensed approach may land a stack's face in the correction (ADR-066):
    # a straight leg whose end never depended on the pose takes it in.
    adopts_corrections: bool = False


class Navigation(Node):
    """Plan from coherent localization state and own the complete route."""

    def __init__(self) -> None:
        super().__init__('navigation')
        self._declare_parameters()
        self._load_parameters()
        self._route_lock = threading.Lock()
        self._pose_lock = threading.Lock()
        self._route_active = False
        self._faulted = False
        self._localization: Optional[LocalizationState] = None
        self._pose_received = 0.0
        # Stones believed on the table: None until galileo_game has spoken.
        self._obstacles: Optional[List[Obstacle]] = None
        # What the robot occupies, from robot/load: None until the HAL has
        # spoken. Turning sweeps the footprint's circle, driving its band.
        self._load: Optional[LoadState] = None
        self._footprint: Optional[Footprint] = None
        self._footprint_radius = math.inf
        self._passing = math.inf
        self._servers: List[ActionServer] = []
        self._goto = ActionClient(self, GoToPose, 'motion/go_to_pose')
        self._translate = ActionClient(self, Translate, 'motion/translate')
        self._rotate = ActionClient(self, Rotate, 'motion/rotate')
        self._lease_client = self.create_client(MotionLease, 'motion/lease')
        self.create_service(Trigger, 'navigation/recover', self._recover)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, latched,
        )
        self.create_subscription(GameState, 'game/state', self._on_game, latched)
        self.create_subscription(LoadState, 'robot/load', self._on_load, latched)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._readiness_timer = self.create_timer(
            0.2, self._advertise_when_ready, clock=self._steady_clock,
        )

    def _declare_parameters(self) -> None:
        read_only = ParameterDescriptor(
            read_only=True,
            description='Loaded at startup; restart the node to apply a new value.',
        )
        for name in ('field.length_x', 'field.width_y', 'route.passing_margin',
                     'route.contact_reach', 'route.departure_clearance',
                     'route.max_departure_length', 'route.timeout',
                     'waypoint_timeout', 'pose_timeout', 'transport_timeout',
                     'lease_duration', 'admission_wait', 'robot.dock_offset',
                     'route.back_contact_reach'):
            self.declare_parameter(name, 0.0, read_only)
        for wall in Wall:
            for bound in ('min', 'max'):
                self.declare_parameter(f'docking.{wall.name.lower()}.{bound}', 0.0, read_only)

    def _load_parameters(self) -> None:
        def value(name: str) -> float:
            return float(self.get_parameter(name).value)

        self._field_length = value('field.length_x')
        self._field_width = value('field.width_y')
        self._passing_margin = value('route.passing_margin')
        self._waypoint_timeout = value('waypoint_timeout')
        self._route_timeout = value('route.timeout')
        self._pose_timeout = value('pose_timeout')
        self._transport_timeout = value('transport_timeout')
        self._lease_duration = value('lease_duration')
        self._admission_wait = value('admission_wait')
        self._contact_reach = value('route.contact_reach')
        # 0 without a Graal bay: no backing into contact (ADR-060).
        self._back_contact_reach = value('route.back_contact_reach')
        if not math.isfinite(self._back_contact_reach) or self._back_contact_reach < 0.0:
            raise ValueError('_back_contact_reach must be finite and not negative')
        self._route_config = RouteConfig(
            value('route.departure_clearance'),
            value('route.max_departure_length'),
        )
        for name, item in vars(self).copy().items():
            if name in ('_field_length', '_field_width', '_passing_margin',
                        '_waypoint_timeout', '_route_timeout', '_pose_timeout',
                        '_transport_timeout', '_lease_duration', '_admission_wait',
                        '_contact_reach'):
                if not math.isfinite(item) or item <= 0.0:
                    raise ValueError(f'{name} must be finite and positive')
        if self._lease_duration > MotionLease.Request.MAX_DURATION:
            raise ValueError('lease_duration exceeds MotionLease.MAX_DURATION')
        validate_route_config(self._route_config)
        # Where the HAL admits docking each edge: the choice of the edge to
        # recalibrate against keeps to it (ADR-055).
        self._docking = DockingTable(
            self._field_length, self._field_width, value('robot.dock_offset'),
            {wall: (value(f'docking.{wall.name.lower()}.min'),
                    value(f'docking.{wall.name.lower()}.max')) for wall in Wall},
        )

    def _on_game(self, message: GameState) -> None:
        self._obstacles = obstacles_of(message)

    def _on_load(self, message: LoadState) -> None:
        if message.state not in (LoadState.EMPTY, LoadState.CARRYING):
            return
        try:
            footprint = Footprint(tuple((point.x, point.y) for point in message.footprint.points))
        except ValueError as error:
            self.get_logger().error(f'robot/load ignored: {error}')
            return
        # Translating sweeps the robot's width, plus a margin for heading
        # error; turning sweeps its whole footprint (ADR-042), a held stack
        # included (ADR-047).
        self._footprint = footprint
        self._footprint_radius = footprint.radius
        self._passing = min(footprint.half_width + self._passing_margin, footprint.radius)
        self._load = message

    @staticmethod
    def _seconds(message: LocalizationState) -> float:
        return float(message.stamp.sec) + float(message.stamp.nanosec) * 1e-9

    def _on_localization(self, message: LocalizationState) -> None:
        pose = Pose(message.pose.x, message.pose.y, message.pose.theta)
        bounds = (message.error_bound_x, message.error_bound_y, message.error_bound_theta)
        if not message.session_id or not is_finite_pose(pose) or not all(
            math.isfinite(item) and item >= 0.0 for item in bounds
        ):
            return
        with self._pose_lock:
            old = self._localization
            if old is not None and old.session_id == message.session_id:
                if self._seconds(message) <= self._seconds(old):
                    return
                if message.correction_revision < old.correction_revision:
                    return
            self._localization = message
            self._pose_received = time.monotonic()

    def _snapshot(self) -> Optional[LocalizationState]:
        message, stale = self._freshness()
        return None if stale else message

    def _staleness(self) -> str:
        """Return why the latest pose cannot be used, or an empty string."""
        return self._freshness()[1]

    def _freshness(self) -> Tuple[Optional[LocalizationState], str]:
        with self._pose_lock:
            message, received = self._localization, self._pose_received
        if message is None:
            return None, 'no localization received'
        if not message.valid:
            return message, 'localization marked invalid'
        # Either clock may be the one at fault: say which check failed.
        age = self.get_clock().now().nanoseconds * 1e-9 - self._seconds(message)
        if not -0.1 <= age <= self._pose_timeout:
            return message, f'pose aged {age:+.3f} s on the ROS clock (negative: ahead of it)'
        silent = time.monotonic() - received
        if silent > self._pose_timeout:
            return message, f'no newer pose for {silent:.3f} s of wall time'
        return message, ''

    def _advertise_when_ready(self) -> None:
        # Without the believed table, no route could avoid its stones; without
        # the load, no route would know how much room the robot needs.
        if (self._servers or self._snapshot() is None or self._obstacles is None
                or self._load is None):
            return
        if (not self._goto.server_is_ready()
                or not self._translate.server_is_ready()
                or not self._rotate.server_is_ready()
                or not self._lease_client.service_is_ready()):
            return
        # Small moves for strategy sequences share the route's single lease,
        # admission and reconciliation (ADR-032): one motion client of the HAL.
        for kind, name, execute, admit in (
            (NavigateTo, 'navigation/navigate_to', self._execute_route, self._admit_route),
            (NavigateTranslate, 'navigation/translate', self._execute_translation,
             self._admit_translation),
            (NavigateRotate, 'navigation/rotate', self._execute_rotation,
             self._admit_rotation),
            (ApproachWall, 'navigation/approach_wall', self._execute_wall_approach,
             self._admit_wall_approach),
        ):
            self._servers.append(ActionServer(
                self, kind, name, execute_callback=execute, goal_callback=admit,
                cancel_callback=self._accept_cancel,
            ))
        self._readiness_timer.cancel()
        self.get_logger().info('Navigation is READY')

    def _admit_route(self, request: NavigateTo.Goal) -> GoalResponse:
        target = Pose(request.target.x, request.target.y, request.target.theta)
        # The robot must fit there; whether it can turn there depends on the
        # heading it arrives with, judged once the route is planned (ADR-047).
        if (not is_finite_pose(target) or self._footprint is None
                or not self._footprint.turn_fits(
                    target, 0.0, self._field_length, self._field_width)
                or not math.isfinite(request.timeout) or request.timeout < 0.0):
            return GoalResponse.REJECT
        state = self._snapshot()
        if state is None or state.correction_revision < request.min_correction_revision:
            return GoalResponse.REJECT
        if request.expected_session_id and request.expected_session_id != state.session_id:
            return GoalResponse.REJECT
        return self._claim()

    def _admit_wall_approach(self, request: ApproachWall.Goal) -> GoalResponse:
        # Which edge, if any, is judged once the lease is held: the refusal
        # then says why, for each edge.
        if not math.isfinite(request.timeout) or request.timeout < 0.0:
            return GoalResponse.REJECT
        state = self._snapshot()
        if state is None or state.correction_revision < request.min_correction_revision:
            return GoalResponse.REJECT
        if request.expected_session_id and request.expected_session_id != state.session_id:
            return GoalResponse.REJECT
        return self._claim()

    def _admit_translation(self, request: NavigateTranslate.Goal) -> GoalResponse:
        state = self._snapshot()
        if (state is None or not math.isfinite(request.distance)
                or not math.isfinite(request.timeout) or request.timeout < 0.0):
            return GoalResponse.REJECT
        # The heading is kept: the arrival is known now. It must still leave
        # room to turn, or the next route could not even start. Not into
        # contact: it stops on what it meets and backs straight off before
        # turning; its end needs only to lie on the table, else the 15 mm
        # an approach may overshoot by would refuse a take along a border.
        heading = state.pose.theta
        arrival = Pose(
            state.pose.x + request.distance * math.cos(heading),
            state.pose.y + request.distance * math.sin(heading),
            heading,
        )
        if request.contact:
            fits = self._footprint is not None and self._footprint.turn_fits(
                arrival, 0.0, self._field_length, self._field_width)
        else:
            fits = is_pose_within_field(
                arrival, self._field_length, self._field_width, self._footprint_radius,
            )
        if not fits:
            return self._refuse(
                f'translation of {request.distance:.3f} m from ({state.pose.x:.3f}, '
                f'{state.pose.y:.3f}) would end at ({arrival.x:.3f}, {arrival.y:.3f}), '
                'too close to a border'
            )
        if request.contact:
            # Into what lies straight ahead, a stack for the gripper, or
            # straight behind, the Graal's pallet into the bay (ADR-060):
            # short, it may end closer to the elements than passing needs.
            if not (0.0 < request.distance <= self._contact_reach
                    or -self._back_contact_reach <= request.distance < 0.0):
                return self._refuse(
                    f'contact translation of {request.distance:.3f} m beyond its reach'
                )
        # Nor may it bring the robot closer to the initial stones than turning
        # needs, unless it already stood closer and moves away.
        elif not leg_keeps_clear(
            self._obstacles or [], (state.pose.x, state.pose.y), (arrival.x, arrival.y),
            self._passing,
        ):
            return self._refuse(
                f'translation of {request.distance:.3f} m would pass closer to a '
                'stone than turning needs'
            )
        return self._claim()

    def _refuse(self, reason: str) -> GoalResponse:
        # A refused goal reaches the caller with no word of why.
        self.get_logger().warning(f'Goal refused: {reason}')
        return GoalResponse.REJECT

    def _admit_rotation(self, request: NavigateRotate.Goal) -> GoalResponse:
        if (self._snapshot() is None or not math.isfinite(request.angle)
                or not math.isfinite(request.timeout) or request.timeout < 0.0):
            return GoalResponse.REJECT
        return self._claim()

    def _claim(self) -> GoalResponse:
        """Admit one motion at a time, and none after an unreconciled fault."""
        with self._route_lock:
            if self._route_active or self._faulted:
                return GoalResponse.REJECT
            self._route_active = True
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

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

    async def _await(self, future: Any, timeout: float, tick: Any = None) -> Any:
        """Bound every RPC wait, including shutdown and a never-completing future."""
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() >= deadline:
                raise RouteStopped(
                    MotionOutcome.TRANSPORT_LOST, 'HAL response deadline expired',
                )
            if tick is not None:
                tick()
            await self._wait(future, min(0.02, max(0.0, deadline - time.monotonic())))
        if tick is not None:
            tick()
        return future.result()

    def _lease_request(self, operation: int, tx: RouteTransaction) -> Any:
        request = MotionLease.Request()
        request.operation = operation
        request.session_id = tx.session
        request.lease_id = tx.lease
        request.duration = self._lease_duration
        return self._lease_client.call_async(request)

    def _tick(self, tx: RouteTransaction, goal: Any) -> None:
        if not rclpy.ok():
            raise RouteStopped(MotionOutcome.TRANSPORT_LOST, 'ROS is shutting down')
        if goal.is_cancel_requested:
            raise RouteStopped(MotionOutcome.CANCELED, 'route canceled')
        now = time.monotonic()
        if now >= tx.deadline:
            raise RouteStopped(MotionOutcome.TIMEOUT, 'total route deadline expired')
        state = self._snapshot()
        if state is None:
            raise RouteStopped(
                MotionOutcome.ODOM_STALE, f'localization is stale: {self._staleness()}',
            )
        if (tx.adopts_corrections and state.session_id == tx.session
                and state.correction_revision > tx.revision):
            tx.revision = state.correction_revision
        if state.session_id != tx.session or state.correction_revision != tx.revision:
            raise RouteStopped(
                MotionOutcome.POSE_CHANGED, 'localization session or revision changed',
            )
        if tx.renewal is not None:
            if tx.renewal.done():
                reply = tx.renewal.result()
                if (not reply.accepted or reply.session_id != tx.session
                        or reply.lease_id != tx.lease):
                    raise RouteStopped(
                        MotionOutcome.AUTHORITY_LOST, 'motion lease was lost',
                    )
                tx.renewal = None
            elif now >= tx.renew_deadline:
                raise RouteStopped(
                    MotionOutcome.TRANSPORT_LOST, 'lease renewal response lost',
                )
        if tx.lease and tx.renewal is None and now >= tx.renew_at:
            tx.renewal = self._lease_request(MotionLease.Request.RENEW, tx)
            tx.renew_deadline = now + self._transport_timeout
            tx.renew_at = now + self._lease_duration / 3.0

    async def _settle(self, tx: RouteTransaction) -> bool:
        """Stop renewing, drain if possible, otherwise wait for independent expiry."""
        settled = not tx.unsettled
        try:
            if tx.handle is None and tx.pending is not None and tx.pending.done():
                candidate = tx.pending.result()
                if candidate.accepted:
                    tx.handle = candidate
                else:
                    settled = True
            if tx.handle is not None and tx.unsettled:
                tx.handle.cancel_goal_async()
                result = tx.result or tx.handle.get_result_async()
                await self._await(result, self._transport_timeout)
                settled = True
            if tx.lease:
                reply = await self._await(
                    self._lease_request(MotionLease.Request.RELEASE, tx),
                    self._transport_timeout,
                )
                settled = settled and reply.accepted and reply.session_id == tx.session
        except Exception as error:
            self.get_logger().warning(f'Motion reconciliation: {error}')
            settled = False
        if not settled:
            # At most one renewal is outstanding. It cannot revive an expired
            # lease; even if processed at the last instant, it can extend the
            # last grant by only one more duration. The drive watchdog enforces
            # that expiry independently of the HAL action callback.
            await self._wait(None, 2.0 * self._lease_duration + 0.2)
            with self._route_lock:
                self._faulted = True
        return settled

    @staticmethod
    def _epoch_check(request: Any) -> Callable[[LocalizationState], bool]:
        """Return whether a state is older than, or foreign to, what the goal expects."""
        def epoch_changed(state: LocalizationState) -> bool:
            return bool(
                state.correction_revision < request.min_correction_revision
                or (request.expected_session_id
                    and state.session_id != request.expected_session_id)
            )

        return epoch_changed

    async def _execute_route(self, goal_handle: Any) -> NavigateTo.Result:
        return await self._execute(
            goal_handle, NavigateTo.Result(), self._drive_route,
            self._epoch_check(goal_handle.request),
        )

    async def _execute_wall_approach(self, goal_handle: Any) -> ApproachWall.Result:
        result = ApproachWall.Result()

        async def drive(goal: Any, tx: RouteTransaction) -> Tuple[int, str]:
            code, detail, choice = await self._drive_wall_approach(goal, tx)
            if choice is not None:
                result.wall = int(choice.wall)
                result.approach.x, result.approach.y, result.approach.theta = (
                    choice.approach.x, choice.approach.y, choice.approach.theta,
                )
            return code, detail

        return await self._execute(
            goal_handle, result, drive, self._epoch_check(goal_handle.request),
        )

    async def _execute_translation(self, goal_handle: Any) -> NavigateTranslate.Result:
        return await self._execute(
            goal_handle, NavigateTranslate.Result(), self._drive_translation,
        )

    async def _execute_rotation(self, goal_handle: Any) -> NavigateRotate.Result:
        return await self._execute(goal_handle, NavigateRotate.Result(), self._drive_rotation)

    async def _acquire(self, goal_handle: Any, tx: RouteTransaction) -> None:
        """Take the motion lease, waiting a bounded moment for authority to return."""
        # Perception withholds motion while the robot still rolls toward an
        # obstacle, and grants it again once stopped (ADR-038): a step that
        # follows a preempted one must not be refused for that brief moment.
        deadline = time.monotonic() + self._admission_wait
        while True:
            reply = await self._await(
                self._lease_request(MotionLease.Request.ACQUIRE, tx), self._transport_timeout,
            )
            if reply.accepted and reply.session_id == tx.session:
                tx.lease = reply.lease_id
                return
            if (reply.session_id != tx.session or goal_handle.is_cancel_requested
                    or time.monotonic() + ADMISSION_RETRY > deadline):
                raise RouteStopped(MotionOutcome.HAL_REJECTED, reply.detail)
            await self._wait(None, ADMISSION_RETRY)

    async def _execute(
        self, goal_handle: Any, result: Any,
        drive: Callable[[Any, RouteTransaction], Awaitable[Tuple[int, str]]],
        epoch_changed: Callable[[LocalizationState], bool] = lambda _: False,
    ) -> Any:
        """Own one motion from lease to reconciliation, whatever it drives."""
        tx: Optional[RouteTransaction] = None
        code: int = MotionOutcome.INTERNAL_ERROR
        detail = 'motion did not execute'
        try:
            state = self._snapshot()
            if state is None:
                raise RouteStopped(MotionOutcome.ODOM_STALE, 'no fresh localization')
            if epoch_changed(state):
                raise RouteStopped(MotionOutcome.POSE_CHANGED, 'goal localization epoch changed')
            budget = goal_handle.request.timeout or self._route_timeout
            tx = RouteTransaction(
                state.session_id, state.correction_revision,
                time.monotonic() + min(budget, self._route_timeout),
            )
            await self._acquire(goal_handle, tx)
            code, detail = await drive(goal_handle, tx)
        except RouteStopped as error:
            code, detail = error.code, str(error)
        except Exception as error:
            code, detail = MotionOutcome.INTERNAL_ERROR, str(error)
            self.get_logger().error(f'Motion failed internally: {error}')
        finally:
            # Only a dialogue left unreconciled locks new routes (_settle does
            # it); a lost reply whose motion was stopped and lease handed back
            # fails this motion alone.
            if tx is not None and not await self._settle(tx):
                code = MotionOutcome.TRANSPORT_LOST
                detail = 'motion authority expired; navigation requires explicit recovery'
            with self._route_lock:
                self._route_active = False
        if code == MotionOutcome.SUCCEEDED:
            goal_handle.succeed()
        elif code == MotionOutcome.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        result.outcome = self._outcome(code, detail)
        return result

    async def _drive_route(self, goal: Any, tx: RouteTransaction) -> Tuple[int, str]:
        self._tick(tx, goal)
        start, failure = await self._clear_wall(goal, tx)
        if failure is not None:
            return failure
        target = Pose(goal.request.target.x, goal.request.target.y, goal.request.target.theta)
        try:
            route = plan_route(
                start, target, self._obstacles or [], self._footprint_radius,
                self._passing, self._field_length, self._field_width,
            )
        except NoRoute as error:
            return MotionOutcome.NO_ROUTE, str(error)
        return await self._follow(goal, tx, start, route, NavigateTo.Feedback())

    async def _drive_wall_approach(
        self, goal: Any, tx: RouteTransaction,
    ) -> Tuple[int, str, Optional[WallChoice]]:
        """Turn the back to the nearest dockable edge, by the shortest route (ADR-055)."""
        # A held stack hangs in front, the rear face docks (ADR-065): the
        # approach keeps the turning circle of whatever the robot carries.
        self._tick(tx, goal)
        start, failure = await self._clear_wall(goal, tx)
        if failure is not None:
            return (*failure, None)
        state = self._snapshot()
        assert state is not None and self._footprint is not None
        try:
            choice = choose_wall(
                self._docking, start, self._obstacles or [], self._footprint_radius,
                self._passing, self._footprint.half_width,
                (state.error_bound_x, state.error_bound_y),
            )
        except NoRoute as error:
            return MotionOutcome.NO_ROUTE, str(error), None
        self.get_logger().info(
            f'Docking {choice.wall.name} from ({choice.approach.x:.3f}, '
            f'{choice.approach.y:.3f}), {choice.length:.2f} m away')
        feedback = ApproachWall.Feedback()
        feedback.wall = int(choice.wall)
        code, detail = await self._follow(goal, tx, start, list(choice.route), feedback)
        return code, detail, choice

    async def _follow(
        self, goal: Any, tx: RouteTransaction, start: Pose, route: List[Pose], feedback: Any,
    ) -> Tuple[int, str]:
        """Drive a planned route waypoint by waypoint, reporting each on ``feedback``."""
        problem = self._final_turn_problem(start, route)
        if problem:
            return MotionOutcome.NO_ROUTE, problem
        self.get_logger().info(f'Route planned: {len(route)} waypoint(s)')
        for index, waypoint in enumerate(route):
            self._tick(tx, goal)
            feedback.waypoint_index, feedback.waypoint_count = index, len(route)
            feedback.waypoint.x, feedback.waypoint.y, feedback.waypoint.theta = (
                waypoint.x, waypoint.y, waypoint.theta,
            )
            goal.publish_feedback(feedback)
            code, detail = await self._drive_waypoint(goal, waypoint, tx)
            if code != MotionOutcome.SUCCEEDED:
                return code, f'waypoint {index + 1}/{len(route)}: {detail}'
        return MotionOutcome.SUCCEEDED, 'route completed'

    def _final_turn_problem(self, start: Pose, route: List[Pose]) -> str:
        """Return why the turn at the target would sweep a table edge, or nothing."""
        # Every corner keeps the whole turning circle; the target may not, so
        # only the arc it really turns through counts: a robot carrying a
        # stack can set it down near an edge by arriving nearly aligned.
        assert self._footprint is not None
        target = route[-1]
        here = route[-2] if len(route) > 1 else start
        if math.hypot(target.x - here.x, target.y - here.y) < 1e-6:
            heading = here.theta
        else:
            heading = math.atan2(target.y - here.y, target.x - here.x)
        arrival = Pose(target.x, target.y, heading)
        if self._footprint.turn_fits(arrival, normalize_angle(target.theta - heading),
                                     self._field_length, self._field_width):
            return ''
        return (f'arriving from ({here.x:.2f}, {here.y:.2f}), the final turn at the target '
                'would sweep a table edge: approach it closer to its heading')

    async def _drive_translation(self, goal: Any, tx: RouteTransaction) -> Tuple[int, str]:
        self._tick(tx, goal)
        motion = Translate.Goal()
        motion.distance = goal.request.distance
        motion.lease_id = tx.lease
        motion.pace = _pace(goal)
        # Forward into contact is the gripper meeting a stack: its ToF sensors
        # stop it short of pushing, and may measure the stack (ADR-066).
        motion.sensed = bool(goal.request.contact and goal.request.distance > 0.0)
        tx.adopts_corrections = motion.sensed
        try:
            return await self._drive_hal_motion(
                goal, tx, self._translate, motion, 'the translation')
        finally:
            tx.adopts_corrections = False

    async def _drive_rotation(self, goal: Any, tx: RouteTransaction) -> Tuple[int, str]:
        self._tick(tx, goal)
        # Right after a wall contact the robot cannot turn where it stands.
        _, failure = await self._clear_wall(goal, tx)
        if failure is not None:
            return failure
        motion = Rotate.Goal()
        motion.angle = goal.request.angle
        motion.lease_id = tx.lease
        motion.pace = _pace(goal)
        return await self._drive_hal_motion(goal, tx, self._rotate, motion, 'the rotation')

    async def _clear_wall(
        self, goal: Any, tx: RouteTransaction,
    ) -> Tuple[Pose, Optional[Tuple[int, str]]]:
        """Drive straight off a just-touched wall; return where turning may start."""
        state = self._snapshot()
        assert state is not None
        start = Pose(state.pose.x, state.pose.y, state.pose.theta)
        departure = plan_wall_departure(
            start, state.last_contact_wall,
            self._field_length, self._field_width, self._footprint_radius,
            self._route_config,
        )
        if departure is None:
            return start, None
        self.get_logger().info(f'Leaving the wall by {departure:+.3f} m')
        code, detail = await self._drive_departure(goal, departure, tx)
        if code != MotionOutcome.SUCCEEDED:
            return start, (code, f'wall departure: {detail}')
        return await self._await_departure_pose(goal, tx, state), None

    async def _drive_departure(
        self, goal: Any, distance: float, tx: RouteTransaction,
    ) -> Tuple[int, str]:
        motion = Translate.Goal()
        motion.distance = distance
        motion.lease_id = tx.lease
        motion.pace = _pace(goal)
        return await self._drive_hal_motion(goal, tx, self._translate, motion, 'wall departure')

    async def _await_departure_pose(
        self, goal: Any, tx: RouteTransaction, previous: LocalizationState,
    ) -> Pose:
        """Consume a newer public pose before planning the first turn."""
        deadline = time.monotonic() + self._transport_timeout
        latest: Optional[LocalizationState] = None
        while time.monotonic() < deadline:
            self._tick(tx, goal)
            state = self._snapshot()
            if state is not None and self._seconds(state) > self._seconds(previous):
                latest = state
                pose = Pose(state.pose.x, state.pose.y, state.pose.theta)
                if is_pose_within_field(
                    pose, self._field_length, self._field_width,
                    self._footprint_radius + self._route_config.departure_clearance / 2.0,
                ):
                    return pose
            await self._wait(None, 0.02)
        if latest is None:
            raise RouteStopped(MotionOutcome.ODOM_STALE, 'no new pose after wall departure')
        raise RouteStopped(
            MotionOutcome.INTERNAL_ERROR,
            'HAL reported wall departure complete, but turning clearance was not observed',
        )

    async def _drive_waypoint(
        self, goal: Any, waypoint: Pose, tx: RouteTransaction,
    ) -> Tuple[int, str]:
        motion = GoToPose.Goal()
        motion.target.x, motion.target.y, motion.target.theta = (
            waypoint.x, waypoint.y, waypoint.theta,
        )
        motion.lease_id = tx.lease
        motion.pace = _pace(goal)
        return await self._drive_hal_motion(goal, tx, self._goto, motion, 'the waypoint')

    async def _drive_hal_motion(
        self, goal: Any, tx: RouteTransaction, client: Any, motion: Any, label: str,
    ) -> Tuple[int, str]:
        """Use one bounded, cancellable transaction path for every HAL action."""
        tx.handle, tx.result = None, None
        tx.unsettled = True
        tx.pending = client.send_goal_async(motion)
        tx.handle = await self._await(
            tx.pending, self._transport_timeout, lambda: self._tick(tx, goal),
        )
        if not tx.handle.accepted:
            tx.handle = None
            tx.unsettled = False
            return MotionOutcome.HAL_REJECTED, f'HAL rejected {label}'
        tx.result = tx.handle.get_result_async()
        outcome = await self._await(
            tx.result, self._waypoint_timeout, lambda: self._tick(tx, goal),
        )
        tx.unsettled = False
        return self._hal_verdict(outcome)

    @staticmethod
    def _hal_verdict(response: Any) -> Tuple[int, str]:
        """Read a HAL result without trusting a message the backend never filled."""
        status = int(response.status)
        code = int(response.result.outcome.code)
        detail = str(response.result.outcome.detail)
        if code == MotionOutcome.UNKNOWN:
            # Zero is what an unset message carries. The action layer
            # terminated the goal without the backend writing a verdict into
            # it, so what the motion did is genuinely unknown — and the one
            # reading that may never be produced is "succeeded" (ADR-023).
            return (
                MotionOutcome.INTERNAL_ERROR,
                'the HAL returned no verdict for the motion (ROS goal status '
                f'{status}); what the motion did is unknown',
            )
        if code == MotionOutcome.SUCCEEDED and status != GoalStatus.STATUS_SUCCEEDED:
            # Two authorities describing the same event disagree, so neither is
            # trustworthy. Reporting the optimistic one would drive on.
            return (
                MotionOutcome.INTERNAL_ERROR,
                'the HAL claimed motion succeeded on a goal the action '
                f'layer terminated with status {status}',
            )
        return code, detail

    async def _recover(self, _request: Any, response: Any) -> Any:
        with self._route_lock:
            if self._route_active:
                response.message = 'a route is still settling'
                return response
        state = self._snapshot()
        if state is None:
            response.message = 'fresh localization is required'
            return response
        try:
            tx = RouteTransaction(state.session_id, state.correction_revision, 0.0)
            reply = await self._await(
                self._lease_request(MotionLease.Request.QUERY, tx), self._transport_timeout,
            )
            response.success = bool(
                reply.accepted and reply.session_id == tx.session
                and not reply.lease_id and not reply.motion_active
            )
            response.message = 'reconciled and idle' if response.success else 'HAL is not idle'
            if response.success:
                with self._route_lock:
                    self._faulted = False
        except Exception as error:
            response.message = str(error)
        return response

    @staticmethod
    def _outcome(code: int, detail: str) -> MotionOutcome:
        outcome = MotionOutcome()
        outcome.code, outcome.detail = int(code), detail
        return outcome


def main() -> None:
    """Run navigation on one thread; route waits are coroutines, never blocking."""
    rclpy.init()
    node = Navigation()
    # A multi-threaded rclpy executor spent most of this node's CPU waking up
    # its thread pool. Here a route suspends at every wait, so state, lease
    # replies and cancellation keep flowing on the single executor thread.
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
