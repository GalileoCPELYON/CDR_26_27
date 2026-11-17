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

"""The public HAL contract, served once above whichever backend drives the robot."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, List, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from galileo_config.body import MotionLimits, Pace
from galileo_config.geometry import is_pose_within_field, normalize_angle, Pose
from galileo_config.landmarks import stack_face_ahead
from galileo_config.walls import Wall, wall_contact
from galileo_hal_core.admission import (
    declaration_error,
    goto_has_clearance,
    rotation_has_clearance,
    translation_target,
)
from galileo_hal_core.authority import MotionAuthority
from galileo_hal_core.backend import (
    Estimate,
    GoToMotion,
    Motion,
    MotionBackend,
    MotionRun,
    Outcome,
    Progress,
    RecalibrateMotion,
    RotateMotion,
    TranslateMotion,
)
from galileo_hal_core.configuration import declare_parameters, load_configuration
from galileo_hal_core.load import Body, LoadTracker
from galileo_hal_core.motion_state import MotionState
from galileo_hal_core.supervision import (
    evaluate_motion_safety,
    SafetyStop,
    Terminal,
    terminal_state,
)
from galileo_interfaces.action import GoToPose, Recalibrate, Rotate, Translate
from galileo_interfaces.msg import (
    ActuatorStates,
    HalStatus,
    LoadState,
    LocalizationState,
    MotionOutcome,
)
from galileo_interfaces.srv import (
    EmergencyStop,
    InitializePose,
    MotionLease,
    SetMotionPermit,
)
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


Feedback = Callable[[Progress], None]


# The sensors look along the plate's axis: the face must span it with this
# to spare either side to be read whole (ADR-066).
LANDMARK_MARGIN = 0.02


class HalNode(Node):
    """Expose the public HAL contract; the backend only stands for the motor board."""

    def __init__(self, node_name: str, backend: MotionBackend) -> None:
        super().__init__(node_name)
        declare_parameters(self)
        self._config = load_configuration(self._parameter)
        self._backend = backend
        self._authority = MotionAuthority(
            self._config.permit_sources, MotionLease.Request.MAX_DURATION,
        )
        self._motion = MotionState()
        # What the robot carries, from its pumps: the footprint every
        # admission checks and the caps every motion runs under (ADR-047).
        self._load = LoadTracker(
            self._config.vacuums, self._config.empty_footprint,
            self._config.loaded_footprint, self._config.carrying,
        )
        # The load an admitted motion was checked against, then the one it
        # started under: it must hold all along the motion.
        self._admitted_load = -1
        # Whether the gripper's drawer may be out, past the footprint: unknown
        # until reported, it refuses any motion meanwhile (ADR-075).
        self._drawer_out = bool(self._config.drawer)
        # Latched by a backend fault no acknowledgement may clear, such as a
        # measurement clock that went backwards: only a restart recovers.
        self._source_reset = False
        # Why the last right to drive would run out, when not merely for want
        # of renewal: the drive stops on its own at that instant (ADR-022).
        self._grant_bound: Optional[Outcome] = None
        self._state_lock = threading.Lock()
        self._publication_lock = threading.Lock()
        self._action_lock = threading.Lock()
        self._published_stamp: Optional[Tuple[int, int]] = None
        self._published_revision = -1
        self._servers: List[ActionServer] = []
        # Flipped only once all four servers exist. Reporting READY from the
        # first one would advertise a HAL whose remaining servers are still
        # being built (ADR-024).
        self._actions_ready = False

        odom_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._odom_pub = self.create_publisher(Odometry, 'odom', odom_qos)
        self._localization_pub = self.create_publisher(
            LocalizationState, 'localization/state', state_qos,
        )
        self._estop_pub = self.create_publisher(Bool, 'emergency_stop/active', state_qos)
        self._status_pub = self.create_publisher(HalStatus, 'hal/status', state_qos)
        self._load_pub = self.create_publisher(LoadState, 'robot/load', state_qos)
        # The same footprint for RViz and standard tools; no Galileo node reads it.
        self._footprint_pub = self.create_publisher(PolygonStamped, 'robot/footprint', state_qos)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray,
            'diagnostics',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._tf = TransformBroadcaster(self)
        self.create_service(EmergencyStop, 'emergency_stop', self._on_emergency_stop)
        self.create_service(MotionLease, 'motion/lease', self._on_lease)
        self.create_service(SetMotionPermit, 'motion/permit', self._on_permit)
        # A coroutine: the reply waits for the declared pose to be published,
        # and lease renewals keep being served meanwhile.
        self.create_service(
            InitializePose, 'localization/initialize', self._on_initialize_pose,
        )
        # Public timestamps and source-age checks use ROS time. Deadlines stay
        # on the steady clock so pausing /clock cannot preserve authority or a
        # live motor command indefinitely.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        backend.attach(self, self._config, self)
        self.create_subscription(
            ActuatorStates, 'actuators/state', self._on_actuators,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._publish_load()
        self._stop()
        self._publish_estop_state()
        self.create_timer(
            self._config.publication_period,
            self._publish_latest_public_pose,
            clock=self._steady_clock,
        )
        self.create_timer(0.1, self._publish_health, clock=self._steady_clock)
        # Cancelled once the servers exist: a 50 Hz tick that only returns
        # would cost the executor as much as the odometry path itself.
        self._readiness_timer = self.create_timer(
            self._config.control_period,
            self._advertise_when_ready,
            clock=self._steady_clock,
        )
        self._publish_health()
        self.get_logger().info(
            f'HAL initialized over the {backend.name} backend; '
            'actions wait for fresh odometry'
        )

    def _parameter(self, name: str) -> Any:
        # Lists that may be left out: no permits, or no paces (ADR-062).
        if name == 'safety.required_permits' or name.startswith('paces.'):
            return self.get_parameter_or(name).value or ()
        return self.get_parameter(name).value

    # Backend events -------------------------------------------------------

    def backend_fault(self, detail: str, restart_required: bool = False) -> None:
        """Latch a fault the backend detected on its own."""
        self._record_fault(detail, restart_required)

    def backend_health_changed(self) -> None:
        """Publish the status now rather than at the next health tick."""
        self._publish_health()

    # Public pose ------------------------------------------------------------

    def _publish_latest_public_pose(self) -> None:
        """Publish REP-105 state without blocking measurement ingestion."""
        estimate = self._backend.estimate()
        if estimate is None:
            return
        # This wall-clock timer is not phase locked to the measurement stream.
        # Re-sending a measurement already published would make tf2 drop it
        # as TF_REPEATED_DATA and would offer /odom subscribers a duplicate
        # sample that reads as a genuine zero-velocity measurement.
        published = (int(estimate.stamp.sec), int(estimate.stamp.nanosec))
        with self._publication_lock:
            if published == self._published_stamp:
                return
        state = self._localization_message(estimate)
        self._publish_public_pose(estimate)
        self._localization_pub.publish(state)
        # Completion is recorded only after /odom, TF and the state have
        # actually been sent.
        with self._publication_lock:
            self._published_stamp = published
            self._published_revision = max(self._published_revision, estimate.revision)

    def _localization_message(self, estimate: Estimate) -> LocalizationState:
        message = LocalizationState()
        message.stamp = estimate.stamp
        message.session_id = self._authority.session
        message.correction_revision = estimate.revision
        for output, pose in ((message.pose, estimate.pose),
                             (message.map_from_odom, estimate.map_from_odom)):
            output.x, output.y, output.theta = pose.x, pose.y, pose.theta
        (message.error_bound_x, message.error_bound_y,
         message.error_bound_theta) = estimate.bounds
        source_now = self.get_clock().now().nanoseconds * 1e-9
        source_age = source_now - estimate.seconds
        stale = self._config.odom_stale_timeout
        message.valid = (
            source_now > 0.0
            and -0.1 <= source_age <= stale
            and time.monotonic() - estimate.received <= stale
        )
        message.last_contact_wall = estimate.last_contact_wall
        message.contact_evidence = LocalizationState.CONTACT_NONE
        if estimate.last_contact_wall >= 0:
            message.contact_evidence = (
                LocalizationState.CONTACT_CONFIRMED if estimate.last_contact_confirmed
                else LocalizationState.CONTACT_INFERRED
            )
        if estimate.last_contact_stamp is not None:
            message.last_contact_stamp = estimate.last_contact_stamp
        return message

    def _publish_public_pose(self, estimate: Estimate) -> None:
        output = Odometry()
        output.header.stamp = estimate.stamp
        output.header.frame_id = self._config.odom_frame
        output.child_frame_id = self._config.base_frame
        output.pose.pose.position.x = estimate.odom_pose.x
        output.pose.pose.position.y = estimate.odom_pose.y
        output.pose.pose.orientation.z = math.sin(estimate.odom_pose.theta / 2.0)
        output.pose.pose.orientation.w = math.cos(estimate.odom_pose.theta / 2.0)
        output.twist.twist.linear.x = estimate.linear
        output.twist.twist.angular.z = estimate.angular
        output.pose.covariance = list(estimate.covariance)
        output.twist.covariance = [0.0] * 36
        for index, variance in ((0, 0.0009), (7, 0.0009), (35, 0.0001),
                                (14, 1e6), (21, 1e6), (28, 1e6)):
            output.twist.covariance[index] = variance
        self._odom_pub.publish(output)
        self._tf.sendTransform([
            self._transform_message(
                self._config.map_frame, self._config.odom_frame,
                estimate.map_from_odom, estimate.stamp,
            ),
            self._transform_message(
                self._config.odom_frame, self._config.base_frame,
                estimate.odom_pose, estimate.stamp,
            ),
        ])

    def _estimate_snapshot(self) -> Tuple[Optional[Estimate], float]:
        """Return the latest estimate and its age, infinite when unusable."""
        estimate = self._backend.estimate()
        if estimate is None:
            return None, math.inf
        reception_age = time.monotonic() - estimate.received
        source_now = self.get_clock().now().nanoseconds * 1e-9
        source_age = source_now - estimate.seconds
        if source_now <= 0.0 or source_age < -0.1:
            return estimate, math.inf
        return estimate, max(reception_age, source_age)

    async def _await_published_correction(self, revision: int) -> bool:
        """Return once the corrected transform has actually reached the wire."""
        # Succeeding before the jump is published would let a client read the
        # stale pose and believe the correction did nothing.
        deadline = time.monotonic() + self._config.odom_stale_timeout
        while time.monotonic() < deadline:
            with self._publication_lock:
                published = self._published_revision
            if published >= revision:
                return True
            await self._sleep(self._config.control_period)
        self.get_logger().warning(
            'corrected pose was not published within the odometry freshness budget'
        )
        return False

    # Readiness --------------------------------------------------------------

    def _advertise_when_ready(self) -> None:
        """Advertise motion actions off the measurement path, once it is fresh."""
        # Building four action servers creates a dozen RMW entities. Doing it
        # from inside the measurement callback once made the HAL announce
        # READY and then reject the very first goal for odometry older than its
        # own freshness budget. From a timer, the samples queued meanwhile are
        # ingested before any goal can be admitted (ADR-024).
        if self._actions_ready:
            return
        estimate, age = self._estimate_snapshot()
        if estimate is None or age > self._config.odom_stale_timeout:
            return
        # Nothing may be admitted before the HAL knows what the robot carries.
        with self._state_lock:
            if self._load.state == LoadState.UNKNOWN:
                return
        self._ensure_action_servers()
        if self._actions_ready:
            self._readiness_timer.cancel()

    def _ensure_action_servers(self) -> None:
        """Advertise motion actions exactly once, after odometry is available."""
        with self._action_lock:
            if self._servers:
                return
            for action_type, name, execute, admit in (
                (GoToPose, 'motion/go_to_pose', self._execute_goto, self._admit_goto),
                (Rotate, 'motion/rotate', self._execute_rotate, self._admit_rotate),
                (Translate, 'motion/translate', self._execute_translate,
                 self._admit_translate),
                (Recalibrate, 'motion/recalibrate', self._execute_recalibrate,
                 self._admit_recalibrate),
            ):
                self._servers.append(ActionServer(
                    self, action_type, name,
                    execute_callback=execute,
                    goal_callback=admit,
                    cancel_callback=self._accept_cancel,
                ))
            self._actions_ready = True
            self.get_logger().info('Motion action servers are READY')
        self._publish_health()

    # Admission --------------------------------------------------------------

    def _admit_goto(self, request: GoToPose.Goal) -> GoalResponse:
        motion = self._goto_motion(request)
        estimate, _ = self._estimate_snapshot()
        # What each phase really sweeps, not a whole turning circle: a robot
        # carrying a stack may finish a short turn near an edge (ADR-047).
        valid = is_pose_within_field(
            motion.target, self._config.field_length, self._config.field_width, 0.0,
        )
        if valid and estimate is not None:
            valid = goto_has_clearance(
                estimate.pose, motion.target,
                (self._backend.distance_tolerance, self._backend.angle_tolerance),
                (self._config.field_length, self._config.field_width),
                self._body().footprint,
            )
        return self._admit(
            motion if valid else None,
            'GoToPose target is invalid or outside field bounds',
            request.lease_id, request.pace,
        )

    def _admit_rotate(self, request: Rotate.Goal) -> GoalResponse:
        motion = self._rotate_motion(request)
        estimate, _ = self._estimate_snapshot()
        valid = (
            math.isfinite(motion.angle) and estimate is not None
            and self._rotation_has_clearance(estimate.pose, motion.angle)
        )
        return self._admit(
            motion if valid else None,
            'Rotate angle is invalid or the robot needs wall clearance',
            request.lease_id, request.pace,
        )

    def _admit_translate(self, request: Translate.Goal) -> GoalResponse:
        motion = self._translate_motion(request)
        estimate, _ = self._estimate_snapshot()
        if motion.sensed and not motion.distance > 0.0:
            # The sensors look ahead of the plate only.
            return self._admit(
                None, 'a sensed approach drives forward', request.lease_id, request.pace)
        # A straight drive turns nothing: the footprint need only fit where
        # it ends, as a GoToPose's drive (ADR-047); a stack by a border is
        # taken from closer than the turning circle, then backed off from.
        valid = (
            math.isfinite(motion.distance) and estimate is not None
            and self._body().footprint.turn_fits(
                translation_target(estimate.pose, motion.distance), 0.0,
                self._config.field_length, self._config.field_width,
            )
        )
        return self._admit(
            motion if valid else None,
            'Translate target is invalid or outside field bounds',
            request.lease_id, request.pace,
        )

    def _admit_recalibrate(self, request: Recalibrate.Goal) -> GoalResponse:
        try:
            motion = self._recalibrate_motion(request)
        except ValueError:
            return self._admit(None, 'Recalibrate wall constant is unknown', request.lease_id)
        # A held stack hangs in front: the rear face docks all the same
        # (ADR-065), and the turn to it sweeps the footprint carried.
        estimate, _ = self._estimate_snapshot()
        valid = False
        if estimate is not None:
            pose = estimate.pose
            valid = (
                motion.within_span(pose)
                and self._rotation_has_clearance(
                    pose, normalize_angle(motion.contact.heading - pose.theta),
                )
            )
        return self._admit(
            motion if valid else None,
            'Recalibrate pose is outside the docking zone; navigate closer to the edge first',
            request.lease_id,
        )

    def _rotation_has_clearance(self, pose: Pose, angle: float) -> bool:
        return rotation_has_clearance(
            pose, angle, self._backend.angle_tolerance,
            (self._config.field_length, self._config.field_width),
            self._body().footprint,
        )

    def _admit(
        self, motion: Optional[Motion], invalid_reason: str, lease_id: str = '',
        pace: str = '',
    ) -> GoalResponse:
        """Reserve the HAL for ``motion``, or reject it with its reason logged."""
        estimate, age = self._estimate_snapshot()
        reason = invalid_reason if motion is None else ''
        if motion is not None and estimate is not None:
            reason = self._backend.admission_error(motion, estimate) or ''
        if not reason and pace and pace not in self._config.paces:
            reason = f'Motion rejected: robot.yaml names no pace {pace!r}'
        if not reason and self._drawer_out:
            reason = (f'Motion rejected: {self._config.drawer} is not in, '
                      'past the footprint every route keeps clear')
        if reason:
            self.get_logger().warning(reason)
            return GoalResponse.REJECT
        if age > self._config.odom_stale_timeout:
            self.get_logger().warning(
                f'Motion rejected: odometry age {age:.3f}s exceeds '
                f'{self._config.odom_stale_timeout:.3f}s'
            )
            return GoalResponse.REJECT
        with self._state_lock:
            if not self._authority.permits_goal(lease_id, time.monotonic()):
                self.get_logger().warning('Motion rejected: ownership or safety permit missing')
                return GoalResponse.REJECT
            if self._motion.fault:
                self.get_logger().warning(
                    f'Motion rejected: HAL is faulted ({self._motion.fault}); '
                    'source resets require restart; other faults require e-stop acknowledgement'
                )
                return GoalResponse.REJECT
            if self._motion.estopped:
                self.get_logger().warning('Motion rejected: emergency stop is active')
                return GoalResponse.REJECT
            if self._motion.reserved:
                self.get_logger().warning('Motion rejected: another goal is active')
                return GoalResponse.REJECT
            self._motion.reserve(self._authority.generation)
            self._admitted_load = self._load.revision
        self._publish_health()
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

    # Goals to motions -------------------------------------------------------

    @staticmethod
    def _goto_motion(request: GoToPose.Goal) -> GoToMotion:
        return GoToMotion(Pose(
            float(request.target.x), float(request.target.y), float(request.target.theta),
        ))

    @staticmethod
    def _rotate_motion(request: Rotate.Goal) -> RotateMotion:
        return RotateMotion(float(request.angle))

    def _translate_motion(self, request: Translate.Goal) -> TranslateMotion:
        """Return the straight move, with the stack face it may correct on (ADR-066)."""
        distance = float(request.distance)
        if not request.sensed:
            return TranslateMotion(distance)
        estimate, _ = self._estimate_snapshot()
        face = None if estimate is None else stack_face_ahead(
            estimate.pose, self._config.landmarks, self._config.landmark_heading_window,
            distance + self._config.front_offset, LANDMARK_MARGIN,
        )
        return TranslateMotion(
            distance, True, face, self._config.front_offset, self._config.landmark_tolerance)

    def _recalibrate_motion(self, request: Recalibrate.Goal) -> RecalibrateMotion:
        """Return the docking against the requested edge; ValueError if unknown."""
        # The goal carries only the edge (ADR-018): what a contact pins down
        # and where docking is configured free both come from the table.
        wall = Wall(int(request.wall))
        return RecalibrateMotion(
            wall=wall,
            contact=wall_contact(
                self._config.field_length, self._config.field_width, wall,
                self._config.dock_offset,
            ),
            span=self._config.docking[int(wall)],
        )

    # Execution --------------------------------------------------------------

    async def _execute_goto(self, goal_handle: Any) -> GoToPose.Result:
        def feedback(progress: Progress) -> None:
            message = GoToPose.Feedback()
            message.phase = progress.phase
            message.distance_remaining = float(progress.distance_remaining)
            message.angle_remaining = float(progress.angle_remaining)
            goal_handle.publish_feedback(message)

        return await self._execute(
            goal_handle, 'GoToPose', GoToPose.Result(),
            self._goto_motion(goal_handle.request), self._config.goto_timeout, feedback,
            goal_handle.request.pace,
        )

    async def _execute_rotate(self, goal_handle: Any) -> Rotate.Result:
        def feedback(progress: Progress) -> None:
            message = Rotate.Feedback()
            message.angle_remaining = float(progress.angle_remaining)
            goal_handle.publish_feedback(message)

        return await self._execute(
            goal_handle, 'Rotate', Rotate.Result(),
            self._rotate_motion(goal_handle.request), self._config.rotate_timeout, feedback,
            goal_handle.request.pace,
        )

    async def _execute_translate(self, goal_handle: Any) -> Translate.Result:
        def feedback(progress: Progress) -> None:
            message = Translate.Feedback()
            message.distance_remaining = float(progress.distance_remaining)
            goal_handle.publish_feedback(message)

        return await self._execute(
            goal_handle, 'Translate', Translate.Result(),
            self._translate_motion(goal_handle.request), self._config.translate_timeout,
            feedback, goal_handle.request.pace,
        )

    async def _execute_recalibrate(self, goal_handle: Any) -> Recalibrate.Result:
        def feedback(progress: Progress) -> None:
            message = Recalibrate.Feedback()
            message.phase = progress.phase
            message.distance_remaining = float(progress.distance_remaining)
            message.angle_remaining = float(progress.angle_remaining)
            goal_handle.publish_feedback(message)

        return await self._execute(
            goal_handle, 'Recalibrate', Recalibrate.Result(),
            self._recalibrate_motion(goal_handle.request), self._config.recalibrate_timeout,
            feedback,
        )

    async def _execute(
        self,
        goal_handle: Any,
        label: str,
        result: Any,
        motion: Motion,
        timeout: float,
        feedback: Feedback,
        pace: str = '',
    ) -> Any:
        """Run one motion action with the shared safety and cleanup boundary."""
        # Every motion action shares this body so a change to the fault,
        # terminal-state or stop ordering can never land on some of them and be
        # forgotten on the others.
        try:
            with self._state_lock:
                self._motion.start(timeout, time.monotonic())
            outcome = await self._supervise(
                goal_handle, motion, feedback, self._config.paces.get(pace),
            )
            if outcome.revision is not None and not await self._await_published_correction(
                outcome.revision,
            ):
                outcome = Outcome(
                    MotionOutcome.ODOM_STALE,
                    f'{outcome.detail}; the correction was computed, but fresh '
                    'odometry did not arrive to publish it',
                )
            if isinstance(result, Recalibrate.Result):
                result.session_id = self._authority.session
                estimate = self._backend.estimate()
                if estimate is not None:
                    result.correction_revision = estimate.revision
                    result.stamp = estimate.stamp
            self._end_goal(goal_handle, outcome.code)
            result.outcome = self._make_outcome(outcome.code, outcome.detail)
            return result
        except Exception as error:  # defensive boundary around a robot command
            self.get_logger().error(f'{label} failed internally: {error}')
            self._record_fault(f'{label} internal error: {error}')
            goal_handle.abort()
            result.outcome = self._make_outcome(MotionOutcome.INTERNAL_ERROR, str(error))
            return result
        finally:
            self._finish_motion()

    async def _supervise(
        self, goal_handle: Any, motion: Motion, feedback: Feedback, pace: Optional[Pace],
    ) -> Outcome:
        """Begin the motion once the load is settled, then step it while the contract holds."""
        run: Optional[MotionRun] = None
        last_feedback = -math.inf
        while rclpy.ok():
            limits: Optional[MotionLimits] = None
            with self._state_lock:
                if run is None and not self._load.settling:
                    limits, load_changed = self._settle_admitted_load()
                else:
                    load_changed = (
                        run is not None and self._load.revision != self._admitted_load
                    )
                now = time.monotonic()
                self._authority.refresh(now)
                authority_lost = (
                    self._authority.generation != self._motion.authority_generation
                    or bool(self._authority.causes(now))
                )
                preempted = self._authority.preempted
                faulted = bool(self._motion.fault) or (
                    self._motion.fault_generation != self._motion.reserved_fault_generation
                )
                estop_active = self._motion.estopped
                estop_generation_changed = (
                    self._motion.estop_generation != self._motion.reserved_estop_generation
                )
            if load_changed:
                return self._load_changed()
            if authority_lost and preempted:
                return Outcome(
                    MotionOutcome.PREEMPTED, 'an obstacle ahead: perception withheld motion',
                )
            if authority_lost:
                return Outcome(
                    MotionOutcome.AUTHORITY_LOST, 'motion ownership or a safety permit expired',
                )
            if faulted:
                return Outcome(MotionOutcome.INTERNAL_ERROR, 'latched HAL fault')
            _, age = self._estimate_snapshot()
            safety = evaluate_motion_safety(
                bool(goal_handle.is_cancel_requested),
                estop_active,
                estop_generation_changed,
                age,
                self._config.odom_stale_timeout,
            )
            if safety == SafetyStop.CANCELED:
                return Outcome(MotionOutcome.CANCELED, 'goal canceled by client')
            if safety == SafetyStop.ESTOPPED:
                return Outcome(MotionOutcome.ESTOPPED, 'software emergency stop engaged')
            if safety == SafetyStop.ODOM_STALE:
                return Outcome(
                    MotionOutcome.ODOM_STALE,
                    f'odometry age {age:.3f}s exceeded '
                    f'{self._config.odom_stale_timeout:.3f}s',
                )
            now = time.monotonic()
            if now >= self._motion.deadline:
                return Outcome(MotionOutcome.TIMEOUT, 'total monotonic action deadline exceeded')
            if run is None:
                if limits is None:
                    # A pump still switching: the drive has not been told anything yet.
                    await self._sleep(self._config.control_period)
                    continue
                # The pace asked for and the load's caps: the stricter wins (ADR-062).
                run = self._backend.begin(motion, pace.limits(limits) if pace else limits)
            step = run.step()
            if isinstance(step, Outcome):
                self._stop()
                return self._expiry_cause(step)
            self._grant(moving=True)
            if now - last_feedback >= self._config.feedback_period:
                feedback(step)
                last_feedback = now
            await self._sleep(self._config.control_period)
        return Outcome(MotionOutcome.INTERNAL_ERROR, 'ROS context stopped')

    def _expiry_cause(self, outcome: Outcome) -> Outcome:
        """Name the bound that ended a right to drive the drive saw run out."""
        # The drive stops on its own once its right runs out, a little before
        # the HAL's deadline, and may say so before the HAL sees that deadline
        # pass. A right the HAL bounded by the lease, a permit or the action
        # deadline ran out for that reason, not for a silent link.
        with self._state_lock:
            bound = self._grant_bound
        if outcome.code == MotionOutcome.TRANSPORT_LOST and bound is not None:
            return bound
        return outcome

    def _settle_admitted_load(self) -> Tuple[MotionLimits, bool]:
        """Return the caps a motion starts under, and whether its admission no longer holds."""
        # A row venting when the motion was admitted, a stack let go as the
        # match ends, may finish while the motion waits to start: dropping a
        # load only shrinks the footprint the admission checked, so the
        # motion starts empty. Anything else changed what was checked.
        held = self._load.revision == self._admitted_load or self._load.state == LoadState.EMPTY
        self._admitted_load = self._load.revision
        return self._load.body(self._backend.nominal_limits).limits, not held

    @staticmethod
    def _load_changed() -> Outcome:
        # Caps and footprint hold for a whole motion; the actuators refuse to
        # switch the pumps while the base moves, so only a race lands here.
        return Outcome(
            MotionOutcome.INTERNAL_ERROR,
            'the load changed during the motion: its footprint and caps no longer hold',
        )

    async def _sleep(self, duration: float) -> None:
        """Yield to every other callback for ``duration`` of steady time."""
        wake: Future[None] = Future()

        def done() -> None:
            if not wake.done():
                wake.set_result(None)

        timer = self.create_timer(duration, done, clock=self._steady_clock)
        try:
            await wake
        finally:
            self.destroy_timer(timer)

    def _finish_motion(self) -> None:
        self._stop()
        with self._state_lock:
            self._motion.finish()
        self._publish_health()

    def _grant(self, moving: bool) -> None:
        """Let the drive carry on only while every authority still holds."""
        # The final inhibition and the grant are serialized with e-stop
        # engagement: a positive command can never overtake its acknowledgement.
        with self._state_lock:
            now = time.monotonic()
            self._authority.refresh(now)
            inhibited = (
                not moving or self._motion.estopped or bool(self._motion.fault)
                or bool(self._authority.causes(now))
                or (self._motion.reserved
                    and self._motion.interrupted(self._authority.generation))
            )
            valid_until, bound = min(
                (now + self._config.command_timeout, None),
                (self._authority.deadline(now), Outcome(
                    MotionOutcome.AUTHORITY_LOST,
                    'motion ownership or a safety permit expired',
                )),
                (self._motion.deadline, Outcome(
                    MotionOutcome.TIMEOUT, 'total monotonic action deadline exceeded',
                )),
                key=lambda candidate: candidate[0],
            )
            if not inhibited:
                self._grant_bound = bound
            self._backend.grant(self._authority.session, valid_until, not inhibited)

    def _stop(self) -> None:
        self._grant(moving=False)

    # Services ---------------------------------------------------------------

    def _on_lease(self, request: Any, response: Any) -> Any:
        with self._state_lock:
            response.accepted, response.detail = self._authority.lease_request(
                int(request.operation), request.session_id, request.lease_id,
                float(request.duration), self._motion.reserved, time.monotonic(),
            )
            response.session_id = self._authority.session
            response.lease_id = self._authority.lease
            response.remaining = max(0.0, self._authority.lease_deadline - time.monotonic())
            response.motion_active = self._motion.reserved
        if request.operation == MotionLease.Request.RELEASE and response.accepted:
            self._stop()
        return response

    def _on_permit(self, request: Any, response: Any) -> Any:
        duration = float(request.duration)
        if request.allowed:
            issued = float(request.issued_at.sec) + float(request.issued_at.nanosec) * 1e-9
            age = time.time() - issued
            if (
                not math.isfinite(duration)
                or not 0.0 <= age < duration <= SetMotionPermit.Request.MAX_DURATION
            ):
                response.accepted = False
                response.detail = 'permit grant is stale, future-dated or invalid'
                return response
            duration -= age
        with self._state_lock:
            now = time.monotonic()
            before = self._authority.causes(now)
            response.accepted, response.detail = self._authority.set_permit(
                request.session_id, request.source, int(request.sequence),
                bool(request.allowed), duration, now,
            )
            changed = self._authority.causes(now) != before
        if response.accepted and not request.allowed:
            self._stop()
        if changed:
            # The actuators and the match read the permission from this
            # status: a withdrawal or a grant must not wait for the next period.
            self._publish_health()
        return response

    async def _on_initialize_pose(self, request: Any, response: Any) -> Any:
        pose = Pose(float(request.pose.x), float(request.pose.y), float(request.pose.theta))
        bounds = (
            float(request.error_bound_x),
            float(request.error_bound_y),
            float(request.error_bound_theta),
        )
        response.accepted = False
        response.detail = declaration_error(
            pose, bounds, self._config.field_length, self._config.field_width,
        ) or ''
        revision: Optional[int] = None
        if not response.detail:
            # The state lock is held across the declaration so no goal can be
            # admitted between the ownership check and the new correction.
            with self._state_lock:
                if request.session_id != self._authority.session:
                    response.detail = 'backend session changed'
                elif self._source_reset:
                    response.detail = 'odometry source reset: restart the backend'
                elif self._motion.reserved:
                    response.detail = 'a motion is active'
                elif not self._authority.owns(request.lease_id, time.monotonic()):
                    response.detail = 'lease is absent, expired or owned by another client'
                else:
                    revision = self._backend.declare_pose(pose, bounds)
                    if revision is None:
                        response.detail = 'no odometry sample to anchor the declaration'
        if revision is not None:
            response.accepted = await self._await_published_correction(revision)
            response.detail = (
                'declared pose published' if response.accepted
                else 'declared pose was not published within the odometry freshness budget'
            )
            self.get_logger().info(
                f'Operator declared the table pose x={pose.x:.3f} y={pose.y:.3f} '
                f'theta={pose.theta:.3f}'
            )
        else:
            self.get_logger().warning(f'Pose declaration rejected: {response.detail}')
        response.session_id = self._authority.session
        estimate = self._backend.estimate()
        if estimate is not None:
            response.correction_revision = estimate.revision
            response.stamp = estimate.stamp
        return response

    def _on_emergency_stop(
        self,
        request: EmergencyStop.Request,
        response: EmergencyStop.Response,
    ) -> EmergencyStop.Response:
        with self._state_lock:
            # Ordinary faults can be acknowledged; a source reset needs a new
            # backend session and pose initialization.
            cleared_fault = self._motion.set_estop(
                bool(request.engage), clear_fault=not self._source_reset,
            )
            response.active = self._motion.estopped
        if request.engage:
            self._stop()
            self.get_logger().warning('Software emergency stop engaged')
        else:
            if cleared_fault:
                self.get_logger().warning(f'Cleared latched fault: {cleared_fault}')
            self.get_logger().info('Software emergency stop cleared; motion stays idle')
        self._publish_estop_state()
        self._publish_health()
        return response

    # Load -------------------------------------------------------------------

    def _body(self) -> Body:
        with self._state_lock:
            return self._load.body(self._backend.nominal_limits)

    def _on_actuators(self, message: ActuatorStates) -> None:
        reports = [(state.name, float(state.value), bool(state.moving))
                   for state in message.actuators]
        drawer = self._config.drawer
        if drawer:
            seen = [(value, moving) for name, value, moving in reports if name == drawer]
            self._drawer_out = not seen or seen[0][1] or (
                abs(seen[0][0]) > self._config.drawer_tolerance)
        with self._state_lock:
            changed = self._load.observe(reports)
            state = self._load.state
        if not changed:
            return
        self.get_logger().info(
            'Carrying: footprint and caps of a held load apply' if state == LoadState.CARRYING
            else 'Empty: the robot footprint and drive profile apply again'
        )
        self._publish_load()
        self._publish_health()

    def _publish_load(self) -> None:
        with self._state_lock:
            body = self._load.body(self._backend.nominal_limits)
            revision = self._load.revision
        stamp = self.get_clock().now().to_msg()
        points = []
        for x, y in body.footprint.vertices:
            point = Point32()
            point.x, point.y = float(x), float(y)
            points.append(point)
        message = LoadState()
        message.stamp = stamp
        message.revision = revision
        message.state = body.state
        message.measured = False
        message.footprint.points = points
        limits = message.limits
        (limits.linear_speed, limits.angular_speed, limits.linear_acceleration,
         limits.angular_acceleration) = body.limits.values
        self._load_pub.publish(message)
        footprint = PolygonStamped()
        footprint.header.stamp = stamp
        footprint.header.frame_id = self._config.base_frame
        footprint.polygon.points = points
        self._footprint_pub.publish(footprint)

    # Status -----------------------------------------------------------------

    def _publish_estop_state(self) -> None:
        message = Bool()
        with self._state_lock:
            message.data = self._motion.estopped
        self._estop_pub.publish(message)

    def _publish_health(self) -> None:
        status = self._status_message()
        if not status.motion_active:
            self._stop()
        self._status_pub.publish(status)

        diagnostic = DiagnosticStatus()
        diagnostic.name = 'galileo/hal'
        diagnostic.hardware_id = self._backend.hardware_id
        diagnostic.message = status.detail
        if status.state == HalStatus.FAULT:
            diagnostic.level = DiagnosticStatus.ERROR
        elif status.state in (
            HalStatus.INITIALIZING,
            HalStatus.DEGRADED,
            HalStatus.ESTOPPED,
        ):
            diagnostic.level = DiagnosticStatus.WARN
        else:
            diagnostic.level = DiagnosticStatus.OK
        diagnostic.values = [
            self._diagnostic_value('backend', status.backend),
            self._diagnostic_value('state', str(status.state)),
            self._diagnostic_value('odom_age_s', str(status.odom_age)),
            self._diagnostic_value('motion_active', str(status.motion_active).lower()),
            self._diagnostic_value(
                'software_estop', str(status.emergency_stop_active).lower(),
            ),
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [diagnostic]
        self._diagnostics_pub.publish(array)

    def _status_message(self) -> HalStatus:
        _, age = self._estimate_snapshot()
        rejected = self._backend.measurement_rejected
        with self._state_lock:
            estopped = self._motion.estopped
            motion_active = self._motion.reserved
            fault_detail = self._motion.fault
            session = self._authority.session
            causes = list(self._authority.causes(time.monotonic()))
            lease = self._authority.lease
            load = self._load.state
        actions_available = self._actions_ready

        message = HalStatus()
        message.backend = self._backend.name
        message.session_id = session
        message.inhibit_causes = causes
        message.load = load
        message.lease_id = lease
        message.motion_permitted = not (causes or estopped or fault_detail)
        message.motion_active = motion_active
        message.emergency_stop_active = estopped
        message.odom_age = -1.0 if math.isinf(age) else float(age)
        if fault_detail:
            message.state = HalStatus.FAULT
            message.detail = fault_detail
        elif causes:
            message.state = HalStatus.DEGRADED
            message.detail = 'missing safety permits: ' + ', '.join(causes)
        elif estopped:
            message.state = HalStatus.ESTOPPED
            message.detail = 'software emergency stop active'
        elif rejected or age > self._config.odom_stale_timeout:
            if math.isinf(age) and not actions_available:
                message.state = HalStatus.INITIALIZING
                message.detail = 'waiting for the first valid odometry'
            else:
                message.state = HalStatus.DEGRADED
                message.detail = 'odometry is stale or invalid'
        elif not actions_available:
            message.state = HalStatus.INITIALIZING
            message.detail = (
                'waiting for the actuators to tell what the robot carries'
                if load == LoadState.UNKNOWN else 'creating motion action servers'
            )
        elif motion_active:
            message.state = HalStatus.BUSY
            message.detail = 'motion active'
        else:
            message.state = HalStatus.READY
            message.detail = 'ready'
        return message

    def _record_fault(self, detail: str, restart_required: bool = False) -> None:
        with self._state_lock:
            if restart_required:
                self._source_reset = True
            self._motion.record_fault(detail)
        self._stop()
        self._publish_health()

    # Helpers ----------------------------------------------------------------

    @staticmethod
    def _diagnostic_value(key: str, value: str) -> KeyValue:
        item = KeyValue()
        item.key = key
        item.value = value
        return item

    @staticmethod
    def _end_goal(goal_handle: Any, code: int) -> None:
        terminal = terminal_state(code)
        if terminal is Terminal.SUCCEEDED:
            goal_handle.succeed()
        elif terminal is Terminal.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()

    @staticmethod
    def _make_outcome(code: int, detail: str) -> MotionOutcome:
        outcome = MotionOutcome()
        outcome.code = int(code)
        outcome.detail = detail
        return outcome

    @staticmethod
    def _transform_message(
        parent: str,
        child: str,
        pose: Pose,
        stamp: Any,
    ) -> TransformStamped:
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = pose.x
        transform.transform.translation.y = pose.y
        transform.transform.rotation.z = math.sin(pose.theta / 2.0)
        transform.transform.rotation.w = math.cos(pose.theta / 2.0)
        return transform

    def destroy_node(self) -> None:
        """Command a stop before releasing ROS entities."""
        if rclpy.ok(context=self.context):
            try:
                self._stop()
            except Exception:
                if rclpy.ok(context=self.context):
                    raise
        super().destroy_node()
