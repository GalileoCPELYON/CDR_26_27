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

"""ROS adapter for the simulation HAL motion controller."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from galileo_config.geometry import (
    compose_pose,
    is_finite_pose,
    is_pose_within_field,
    normalize_angle,
    Pose,
    yaw_from_quaternion,
)
from galileo_config.walls import Wall, wall_contact, WallContact
from galileo_hal_sim.authority import MotionAuthority
from galileo_hal_sim.configuration import declare_parameters, load_configuration
from galileo_hal_sim.controller import (
    ControlStep,
    evaluate_motion_safety,
    MotionController,
    SafetyStop,
    StepState,
)
from galileo_hal_sim.initialization import declaration_error, declared_map_from_odom
from galileo_hal_sim.motion_state import MotionState
from galileo_hal_sim.odometry import (
    DriftingOdometry,
    OdometrySample,
)
from galileo_hal_sim.recalibration import (
    approach_distance,
    classify_approach,
    ContactVerdict,
    corrected_map_from_odom,
    is_within_reach,
    plausible_contact,
)
from galileo_hal_sim.uncertainty import ErrorBounds
from galileo_interfaces.action import GoToPose, Recalibrate, Rotate, Translate
from galileo_interfaces.msg import DriveCommand, HalStatus, LocalizationState, MotionOutcome
from galileo_interfaces.srv import (
    EmergencyStop,
    InitializePose,
    MotionLease,
    SetMotionPermit,
)
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


def _stamp_seconds(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class HalSim(Node):
    """Expose the public HAL contract while hiding Gazebo-specific topics."""

    def __init__(self) -> None:
        super().__init__('hal_sim')
        self._declare_parameters()
        self._load_parameters()

        self._authority = MotionAuthority(
            self._permit_sources, MotionLease.Request.MAX_DURATION,
        )
        self._motion = MotionState()
        self._command_sequence = 0
        self._source_reset = False
        self._error_profile = {
            'distance_fraction': abs(1.0 - 1.0 / self._error_model.distance_scale) + 0.01,
            'heading_rate': abs(self._error_model.heading_drift_rate) + 0.001,
        }
        self._local_bounds = ErrorBounds(**self._error_profile)
        self._map_bounds = ErrorBounds(**self._error_profile)
        self._last_contact_wall = -1
        self._last_contact_stamp: Any = None
        self._pose_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._action_lock = threading.Lock()
        self._pose: Optional[Pose] = None
        self._pose_monotonic = 0.0
        # The whole table correction lives here. It starts as the configured
        # starting pose and only ever moves through a wall recalibration or an
        # operator declaration, so odom -> base_footprint stays continuous
        # (ADR-012, ADR-020).
        self._map_from_odom = self._start_pose
        self._odometry = DriftingOdometry(self._error_model)
        self._latest_sample: Optional[OdometrySample] = None
        self._latest_stamp: Any = None
        self._truth_seconds: Optional[float] = None
        self._published_stamp: Optional[Tuple[int, int]] = None
        self._correction_revision = 0
        self._published_correction_revision = -1
        self._invalid_odom_received = False
        self._goto_server: Optional[ActionServer] = None
        self._rotate_server: Optional[ActionServer] = None
        self._translate_server: Optional[ActionServer] = None
        self._recalibrate_server: Optional[ActionServer] = None
        # Flipped only once all four servers exist. Reporting READY from the
        # first one would advertise a HAL whose remaining servers are still
        # being built.
        self._actions_ready = False

        # Every periodic or streaming callback owns a mutually exclusive group:
        # they must run concurrently with each other, but never concurrently
        # with themselves. A shared reentrant group lets the executor apply two
        # odometry samples out of order and publish a stale pose.
        odom_callbacks = MutuallyExclusiveCallbackGroup()
        pose_callbacks = MutuallyExclusiveCallbackGroup()
        health_callbacks = MutuallyExclusiveCallbackGroup()
        estop_callbacks = MutuallyExclusiveCallbackGroup()
        readiness_callbacks = MutuallyExclusiveCallbackGroup()
        command_qos = QoSProfile(
            depth=1,
            # A velocity heartbeat must never back-pressure odometry or e-stop
            # callbacks. The independent watchdog turns any dropped stream into
            # a stop, so KEEP_LAST(1) + best effort is the safe semantic.
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        odom_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        raw_odom_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._cmd_pub = self.create_publisher(
            DriveCommand,
            'sim/cmd_vel_raw',
            command_qos,
        )
        self._odom_pub = self.create_publisher(Odometry, 'odom', odom_qos)
        self._localization_pub = self.create_publisher(
            LocalizationState, 'localization/state', state_qos,
        )
        self._estop_pub = self.create_publisher(
            Bool,
            'emergency_stop/active',
            state_qos,
        )
        self._status_pub = self.create_publisher(
            HalStatus,
            'hal/status',
            state_qos,
        )
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray,
            'diagnostics',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._tf = TransformBroadcaster(self)
        self.create_subscription(
            Odometry,
            'sim/odom_raw',
            self._on_raw_odom,
            raw_odom_qos,
            callback_group=odom_callbacks,
        )
        self.create_service(
            EmergencyStop,
            'emergency_stop',
            self._on_emergency_stop,
            callback_group=estop_callbacks,
        )

        authority_callbacks = MutuallyExclusiveCallbackGroup()
        self.create_service(
            MotionLease, 'motion/lease', self._on_lease,
            callback_group=authority_callbacks,
        )
        self.create_service(
            SetMotionPermit, 'motion/permit', self._on_permit,
            callback_group=authority_callbacks,
        )
        # Its own group: the reply waits for the declared pose to be published,
        # and lease renewals must not queue behind that wait.
        self.create_service(
            InitializePose, 'localization/initialize', self._on_initialize_pose,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self._stop()
        self._publish_estop_state()
        # Public timestamps and source-age checks use ROS time. Deadlines stay
        # on the steady clock so pausing /clock cannot preserve authority or a
        # live motor command indefinitely.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(
            self._control_period,
            self._publish_latest_public_pose,
            callback_group=pose_callbacks,
            clock=self._steady_clock,
        )
        self.create_timer(
            0.1,
            self._publish_health,
            callback_group=health_callbacks,
            clock=self._steady_clock,
        )
        self.create_timer(
            self._control_period,
            self._advertise_when_ready,
            callback_group=readiness_callbacks,
            clock=self._steady_clock,
        )
        self._publish_health()
        self.get_logger().info(
            'Simulation HAL initialized; actions wait for fresh odometry'
        )

    def _declare_parameters(self) -> None:
        declare_parameters(self)

    def _load_parameters(self) -> None:
        def value(name: str) -> Any:
            if name == 'safety.required_permits':
                return self.get_parameter_or(name).value or ()
            return self.get_parameter(name).value

        config = load_configuration(value)
        self._docking = config.docking
        self._permit_sources = config.permit_sources
        self._map_frame = config.map_frame
        self._odom_frame = config.odom_frame
        self._base_frame = config.base_frame
        self._field_length = config.field_length
        self._field_width = config.field_width
        self._footprint_radius = config.footprint_radius
        self._bumper_offset = config.bumper_offset
        self._start_pose = config.start_pose
        self._control_period = config.control_period
        self._feedback_period = config.feedback_period
        self._odom_stale_timeout = config.odom_stale_timeout
        self._command_timeout = config.command_timeout
        self._rotate_timeout = config.rotate_timeout
        self._translate_timeout = config.translate_timeout
        self._goto_timeout = config.goto_timeout
        self._recalibrate_timeout = config.recalibrate_timeout
        self._error_model = config.error_model
        self._controller_config = config.controller
        self._recalibration_config = config.recalibration
        self._approach_config = config.approach_controller

    def _on_raw_odom(self, message: Odometry) -> None:
        if self._source_reset:
            return
        seconds = _stamp_seconds(message.header.stamp)
        with self._pose_lock:
            previous = self._truth_seconds
        if previous is not None and seconds < previous - 0.5:
            self._source_reset = True
            self._record_fault('odometry clock reset: restart from a known pose')
            return
        quaternion = message.pose.pose.orientation
        components = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
        if not all(math.isfinite(item) for item in components) or not math.isclose(
            sum(item * item for item in components), 1.0, abs_tol=1e-3,
        ):
            self._record_fault('invalid source odometry quaternion; restart with a known pose')
            return
        truth = Pose(
            x=float(message.pose.pose.position.x),
            y=float(message.pose.pose.position.y),
            theta=yaw_from_quaternion(message.pose.pose.orientation),
        )
        if not is_finite_pose(truth):
            with self._pose_lock:
                self._invalid_odom_received = True
            self.get_logger().error('Discarded non-finite simulator odometry')
            self._publish_health()
            return
        # Sensor error is a process of the simulated world, so it advances with
        # simulated time, unlike the safety deadlines which stay on wall time.
        seconds = _stamp_seconds(message.header.stamp)
        with self._pose_lock:
            previous = self._truth_seconds
            # Duplicates and reordering never renew measurement freshness or
            # move the integration baseline. Clock reset requires a new launch
            # from a known starting pose, not an invented continuation.
            if previous is not None and seconds <= previous:
                return
            elapsed = seconds - previous if previous is not None else 0.0
            sample = self._odometry.update(truth, elapsed)
            self._truth_seconds = seconds
            self._pose = compose_pose(self._map_from_odom, sample.pose)
            self._pose_monotonic = time.monotonic()
            self._latest_sample = sample
            self._latest_stamp = message.header.stamp
            self._local_bounds.advance(sample.planar_distance, elapsed)
            self._map_bounds.advance(sample.planar_distance, elapsed)
            self._invalid_odom_received = False

    def _publish_latest_public_pose(self) -> None:
        """Publish REP-105 state without blocking raw odometry ingestion."""
        # The sample and correction revision are claimed together. Completion
        # is recorded only after both /odom and TF have actually been sent.
        with self._pose_lock:
            sample = self._latest_sample
            stamp = self._latest_stamp
            correction = self._map_from_odom
            correction_revision = self._correction_revision
            if sample is None or stamp is None:
                return
            # This wall-clock timer is not phase locked to the simulated
            # odometry stream. Re-sending a measurement already published would
            # make tf2 drop it as TF_REPEATED_DATA and would offer /odom
            # subscribers a duplicate sample that reads as a genuine
            # zero-velocity measurement.
            published = (int(stamp.sec), int(stamp.nanosec))
            if published == self._published_stamp:
                return
            state = self._localization_message()
            covariance = self._local_bounds.covariance()
        self._publish_public_pose(sample, stamp, correction, covariance)
        self._localization_pub.publish(state)
        with self._pose_lock:
            self._published_stamp = published
            self._published_correction_revision = max(
                self._published_correction_revision,
                correction_revision,
            )

    def _localization_message(self) -> LocalizationState:
        """Snapshot pose and its revision together while holding _pose_lock."""
        message = LocalizationState()
        message.stamp = self._latest_stamp
        message.session_id = self._authority.session
        message.correction_revision = self._correction_revision
        assert self._pose is not None
        for output, pose in ((message.pose, self._pose),
                             (message.map_from_odom, self._map_from_odom)):
            output.x, output.y, output.theta = pose.x, pose.y, pose.theta
        message.error_bound_x = self._map_bounds.x
        message.error_bound_y = self._map_bounds.y
        message.error_bound_theta = self._map_bounds.theta
        source_now = self.get_clock().now().nanoseconds * 1e-9
        source_age = source_now - _stamp_seconds(self._latest_stamp)
        message.valid = (
            source_now > 0.0
            and -0.1 <= source_age <= self._odom_stale_timeout
            and time.monotonic() - self._pose_monotonic <= self._odom_stale_timeout
        )
        message.last_contact_wall = self._last_contact_wall
        message.contact_evidence = (
            LocalizationState.CONTACT_INFERRED if self._last_contact_wall >= 0
            else LocalizationState.CONTACT_NONE
        )
        if self._last_contact_stamp is not None:
            message.last_contact_stamp = self._last_contact_stamp
        return message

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
            response.accepted, response.detail = self._authority.set_permit(
                request.session_id, request.source, int(request.sequence),
                bool(request.allowed), duration, time.monotonic(),
            )
        if response.accepted and not request.allowed:
            self._stop()
        return response

    def _on_initialize_pose(self, request: Any, response: Any) -> Any:
        pose = Pose(float(request.pose.x), float(request.pose.y), float(request.pose.theta))
        bounds = (
            float(request.error_bound_x),
            float(request.error_bound_y),
            float(request.error_bound_theta),
        )
        response.accepted = False
        response.detail = declaration_error(
            pose, bounds, self._field_length, self._field_width,
        ) or ''
        revision = -1
        if not response.detail:
            # The state lock is held across the pose update so no goal can be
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
                    revision = self._declare_pose(pose, bounds)
                    if revision < 0:
                        response.detail = 'no odometry sample to anchor the declaration'
        if revision >= 0:
            response.accepted = self._await_published_correction(revision)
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
        with self._pose_lock:
            response.session_id = self._authority.session
            response.correction_revision = self._correction_revision
            if self._latest_stamp is not None:
                response.stamp = self._latest_stamp
        return response

    def _declare_pose(self, pose: Pose, bounds: Tuple[float, float, float]) -> int:
        """Replace the table correction; return the new revision, or -1."""
        with self._pose_lock:
            sample = self._latest_sample
            if sample is None:
                return -1
            self._map_from_odom = declared_map_from_odom(pose, sample.pose)
            self._pose = compose_pose(self._map_from_odom, sample.pose)
            # A declaration is not a measurement: the envelope is exactly what
            # the operator vouches for, and no wall contact is remembered.
            self._map_bounds = ErrorBounds(
                x=bounds[0], y=bounds[1], theta=bounds[2], **self._error_profile,
            )
            self._last_contact_wall = -1
            self._last_contact_stamp = None
            self._correction_revision += 1
            return self._correction_revision

    def _publish_public_pose(
        self,
        sample: OdometrySample,
        stamp: Any,
        correction: Pose,
        covariance: list[float],
    ) -> None:
        output = Odometry()
        output.header.stamp = stamp
        output.header.frame_id = self._odom_frame
        output.child_frame_id = self._base_frame
        output.pose.pose.position.x = sample.pose.x
        output.pose.pose.position.y = sample.pose.y
        output.pose.pose.orientation.z = math.sin(sample.pose.theta / 2.0)
        output.pose.pose.orientation.w = math.cos(sample.pose.theta / 2.0)
        output.twist.twist.linear.x = sample.linear
        output.twist.twist.angular.z = sample.angular
        output.pose.covariance = covariance
        output.twist.covariance = [0.0] * 36
        for index, variance in ((0, 0.0009), (7, 0.0009), (35, 0.0001),
                                (14, 1e6), (21, 1e6), (28, 1e6)):
            output.twist.covariance[index] = variance
        self._odom_pub.publish(output)

        self._tf.sendTransform(
            [
                self._transform_message(self._map_frame, self._odom_frame, correction, stamp),
                self._transform_message(
                    self._odom_frame,
                    self._base_frame,
                    sample.pose,
                    stamp,
                ),
            ]
        )

    def _advertise_when_ready(self) -> None:
        """Advertise motion actions off the odometry path, once it is fresh."""
        # Building four action servers creates a dozen RMW entities and takes
        # hundreds of milliseconds. Doing it from inside the odometry callback
        # froze ingestion for that whole time, because odometry runs on a
        # mutually exclusive group: the HAL announced READY and then rejected
        # the very first goal for odometry older than its own freshness budget.
        # On its own group the construction can no longer starve the very
        # measurement it is waiting for.
        if self._actions_ready:
            return
        pose, age = self._pose_snapshot()
        if pose is None or age > self._odom_stale_timeout:
            return
        self._ensure_action_servers()

    def _ensure_action_servers(self) -> None:
        """Advertise motion actions exactly once, after odometry is available."""
        with self._action_lock:
            if self._goto_server is not None:
                return
            callbacks = ReentrantCallbackGroup()
            self._goto_server = ActionServer(
                self,
                GoToPose,
                'motion/go_to_pose',
                execute_callback=self._execute_goto,
                goal_callback=self._admit_goto,
                cancel_callback=self._accept_cancel,
                callback_group=callbacks,
            )
            self._rotate_server = ActionServer(
                self,
                Rotate,
                'motion/rotate',
                execute_callback=self._execute_rotate,
                goal_callback=self._admit_rotate,
                cancel_callback=self._accept_cancel,
                callback_group=callbacks,
            )
            self._translate_server = ActionServer(
                self,
                Translate,
                'motion/translate',
                execute_callback=self._execute_translate,
                goal_callback=self._admit_translate,
                cancel_callback=self._accept_cancel,
                callback_group=callbacks,
            )
            self._recalibrate_server = ActionServer(
                self,
                Recalibrate,
                'motion/recalibrate',
                execute_callback=self._execute_recalibrate,
                goal_callback=self._admit_recalibrate,
                cancel_callback=self._accept_cancel,
                callback_group=callbacks,
            )
            self._actions_ready = True
            self.get_logger().info('Motion action servers are READY')
        self._publish_health()

    def _admit_goto(self, request: GoToPose.Goal) -> GoalResponse:
        target = Pose(
            float(request.target.x),
            float(request.target.y),
            float(request.target.theta),
        )
        pose, _ = self._pose_snapshot()
        valid = is_pose_within_field(
            target,
            self._field_length,
            self._field_width,
            self._footprint_radius,
        )
        if valid and pose is not None:
            distance = math.hypot(target.x - pose.x, target.y - pose.y)
            first_heading = (
                target.theta
                if distance <= self._controller_config.dist_tolerance
                else math.atan2(target.y - pose.y, target.x - pose.x)
            )
            valid = self._rotation_has_clearance(
                pose, normalize_angle(first_heading - pose.theta),
            )
        return self._reserve_if(
            valid,
            'GoToPose target is invalid or outside field bounds',
            request.lease_id,
        )

    def _admit_rotate(self, request: Rotate.Goal) -> GoalResponse:
        pose, _ = self._pose_snapshot()
        angle = float(request.angle)
        return self._reserve_if(
            math.isfinite(angle) and pose is not None
            and self._rotation_has_clearance(pose, angle),
            'Rotate angle is invalid or the robot needs wall clearance',
            request.lease_id,
        )

    def _admit_translate(self, request: Translate.Goal) -> GoalResponse:
        distance = float(request.distance)
        pose, _ = self._pose_snapshot()
        valid = math.isfinite(distance) and pose is not None
        if valid and pose is not None:
            target = Pose(
                pose.x + distance * math.cos(pose.theta),
                pose.y + distance * math.sin(pose.theta),
                pose.theta,
            )
            valid = is_pose_within_field(
                target,
                self._field_length,
                self._field_width,
                self._footprint_radius,
            )
        return self._reserve_if(
            valid,
            'Translate target is invalid or outside field bounds',
            request.lease_id,
        )

    def _admit_recalibrate(self, request: Recalibrate.Goal) -> GoalResponse:
        try:
            contact = self._wall_contact(int(request.wall))
        except ValueError:
            return self._reserve_if(
                False, 'Recalibrate wall constant is unknown', request.lease_id,
            )
        pose, _ = self._pose_snapshot()
        lower, upper = self._docking[int(request.wall)]
        tangent = (pose.x if int(request.wall) < 2 else pose.y) if pose else math.inf
        return self._reserve_if(
            pose is not None and lower <= tangent <= upper
            and is_within_reach(pose, contact, self._recalibration_config)
            and self._rotation_has_clearance(
                pose, normalize_angle(contact.heading - pose.theta),
            ),
            'Recalibrate pose is outside the docking zone or approach budget; '
            'navigate closer to the edge first',
            request.lease_id,
        )

    def _wall_contact(self, wall: int) -> WallContact:
        return wall_contact(
            self._field_length,
            self._field_width,
            Wall(wall),
            self._bumper_offset,
        )

    def _rotation_has_clearance(self, pose: Pose, angle: float) -> bool:
        """Require the conservative turning circle for a meaningful rotation."""
        if abs(normalize_angle(angle)) <= self._controller_config.angle_tolerance:
            return True
        return is_pose_within_field(
            pose,
            self._field_length,
            self._field_width,
            self._footprint_radius,
        )

    def _reserve_if(
        self, valid: bool, invalid_reason: str, lease_id: str = '',
    ) -> GoalResponse:
        if not valid:
            self.get_logger().warning(invalid_reason)
            return GoalResponse.REJECT
        _, age = self._pose_snapshot()
        if age > self._odom_stale_timeout:
            self.get_logger().warning(
                f'Motion rejected: odometry age {age:.3f}s exceeds '
                f'{self._odom_stale_timeout:.3f}s'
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
        self._publish_health()
        return GoalResponse.ACCEPT

    @staticmethod
    def _accept_cancel(_goal: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_action(
        self,
        goal_handle: Any,
        label: str,
        result: Any,
        run: Callable[[], Tuple[int, str]],
    ) -> Any:
        """Run one motion action with the shared safety and cleanup boundary."""
        # Every motion action shares this body so a change to the fault,
        # terminal-state or stop ordering can never land on some of them and be
        # forgotten on the others.
        try:
            with self._state_lock:
                timeout = {
                    'GoToPose': self._goto_timeout, 'Rotate': self._rotate_timeout,
                    'Translate': self._translate_timeout, 'Recalibrate': self._recalibrate_timeout,
                }[label]
                self._motion.start(timeout, time.monotonic())
            code, detail = run()
            if isinstance(result, Recalibrate.Result):
                with self._pose_lock:
                    result.session_id = self._authority.session
                    result.correction_revision = self._correction_revision
                    if self._latest_stamp is not None:
                        result.stamp = self._latest_stamp
            self._set_goal_terminal_state(goal_handle, code)
            result.outcome = self._make_outcome(code, detail)
            return result
        except Exception as error:  # defensive boundary around a robot command
            self.get_logger().error(f'{label} failed internally: {error}')
            self._record_fault(f'{label} internal error: {error}')
            goal_handle.abort()
            result.outcome = self._make_outcome(
                MotionOutcome.INTERNAL_ERROR,
                str(error),
            )
            return result
        finally:
            self._finish_motion()

    def _execute_motion(
        self,
        goal_handle: Any,
        label: str,
        result: Any,
        start_motion: Callable[[MotionController, Pose, float], None],
        feedback: Callable[[ControlStep], None],
    ) -> Any:
        """Run a single-controller motion action."""
        def run() -> Tuple[int, str]:
            controller = MotionController(self._controller_config)
            start_motion(
                controller, self._require_pose(), self._latest_measurement_seconds(),
            )
            return self._run_controller(goal_handle, controller, feedback)

        return self._execute_action(goal_handle, label, result, run)

    def _execute_goto(self, goal_handle: Any) -> GoToPose.Result:
        def start_motion(
            controller: MotionController,
            pose: Pose,
            now: float,
        ) -> None:
            target = Pose(
                float(goal_handle.request.target.x),
                float(goal_handle.request.target.y),
                float(goal_handle.request.target.theta),
            )
            controller.start_goto(pose, target, now)

        def feedback(step: ControlStep) -> None:
            message = GoToPose.Feedback()
            message.phase = int(step.phase)
            message.distance_remaining = float(step.distance_remaining)
            message.angle_remaining = float(step.angle_remaining)
            goal_handle.publish_feedback(message)

        return self._execute_motion(
            goal_handle,
            'GoToPose',
            GoToPose.Result(),
            start_motion,
            feedback,
        )

    def _execute_rotate(self, goal_handle: Any) -> Rotate.Result:
        def start_motion(
            controller: MotionController,
            pose: Pose,
            now: float,
        ) -> None:
            controller.start_rotate(
                pose,
                float(goal_handle.request.angle),
                now,
            )

        def feedback(step: ControlStep) -> None:
            message = Rotate.Feedback()
            message.angle_remaining = float(step.angle_remaining)
            goal_handle.publish_feedback(message)

        return self._execute_motion(
            goal_handle,
            'Rotate',
            Rotate.Result(),
            start_motion,
            feedback,
        )

    def _execute_translate(self, goal_handle: Any) -> Translate.Result:
        def start_motion(
            controller: MotionController,
            pose: Pose,
            now: float,
        ) -> None:
            controller.start_translate(
                pose,
                float(goal_handle.request.distance),
                now,
            )

        def feedback(step: ControlStep) -> None:
            message = Translate.Feedback()
            message.distance_remaining = float(step.distance_remaining)
            goal_handle.publish_feedback(message)

        return self._execute_motion(
            goal_handle,
            'Translate',
            Translate.Result(),
            start_motion,
            feedback,
        )

    def _execute_recalibrate(self, goal_handle: Any) -> Recalibrate.Result:
        return self._execute_action(
            goal_handle,
            'Recalibrate',
            Recalibrate.Result(),
            lambda: self._run_recalibration(goal_handle),
        )

    def _run_recalibration(self, goal_handle: Any) -> Tuple[int, str]:
        """Face the wall, dock against it, then correct the table pose."""
        # The goal carries only the edge (ADR-018), so the heading to hold and
        # the travel budget are both derived here from the table geometry and
        # the current estimate.
        contact = self._wall_contact(int(goal_handle.request.wall))

        def feedback(phase: int) -> Callable[[ControlStep], None]:
            def publish(step: ControlStep) -> None:
                message = Recalibrate.Feedback()
                message.phase = phase
                message.distance_remaining = float(step.distance_remaining)
                message.angle_remaining = float(step.angle_remaining)
                goal_handle.publish_feedback(message)

            return publish

        pose = self._require_pose()
        facing = MotionController(self._controller_config)
        facing.start_rotate(
            pose,
            normalize_angle(contact.heading - pose.theta),
            self._latest_measurement_seconds(),
        )
        code, detail = self._run_controller(
            goal_handle,
            facing,
            feedback(Recalibrate.Feedback.PHASE_FACE_WALL),
        )
        if code != MotionOutcome.SUCCEEDED:
            return code, f'could not square up to the wall: {detail}'

        pose = self._require_pose()
        budget = approach_distance(pose, contact, self._recalibration_config)
        approach = MotionController(self._approach_config)
        approach.start_translate(
            pose,
            budget,
            self._latest_measurement_seconds(),
        )
        code, detail = self._run_controller(
            goal_handle,
            approach,
            feedback(Recalibrate.Feedback.PHASE_APPROACH),
        )
        contact_pose = self._require_pose()
        wall = int(goal_handle.request.wall)
        lower, upper = self._docking[wall]
        tangent = contact_pose.x if wall < 2 else contact_pose.y
        verdict = classify_approach(
            blocked=code == MotionOutcome.BLOCKED,
            succeeded=code == MotionOutcome.SUCCEEDED,
            plausible=(
                lower <= tangent <= upper
                and plausible_contact(contact_pose, contact, self._recalibration_config)
            ),
        )
        if verdict is ContactVerdict.UNCONFIRMED:
            return (
                MotionOutcome.CONTACT_UNCONFIRMED,
                f'unconfirmed stall: normal residual '
                f'{abs(contact.measured(contact_pose) - contact.coordinate):.3f} m, '
                f'heading residual '
                f'{abs(normalize_angle(contact_pose.theta - contact.heading)):.3f} rad; '
                f'docking span [{lower:.3f}, {upper:.3f}], tangent {tangent:.3f}; '
                'pose not corrected',
            )
        if verdict is ContactVerdict.PROPAGATE:
            return code, detail
        if verdict is ContactVerdict.NO_CONTACT:
            return (
                MotionOutcome.NO_CONTACT,
                f'travelled the whole {budget:.3f} m approach budget without '
                'touching the wall; the table pose was left uncorrected',
            )
        if not self._apply_wall_contact(contact, int(goal_handle.request.wall)):
            return (
                MotionOutcome.ODOM_STALE,
                'wall contact reached and the correction was computed, but '
                'fresh odometry did not arrive to publish it',
            )
        return (
            MotionOutcome.CONTACT_INFERRED,
            'sensorless wall contact inferred; uncertainty retained',
        )

    def _apply_wall_contact(self, contact: WallContact, wall: int = -1) -> bool:
        """Move the whole correction into map -> odom and publish it."""
        with self._pose_lock:
            sample = self._latest_sample
            if sample is None:
                raise RuntimeError('odometry is required to correct the pose')
            correction = corrected_map_from_odom(
                self._map_from_odom,
                sample.pose,
                contact,
            )
            before = self._pose
            corrected = compose_pose(correction, sample.pose)
            # A stall is not an independent observation. Recentring the pose
            # must retain every location admitted before the inference.
            assert before is not None
            self._map_bounds.recenter(before, corrected)
            self._map_from_odom = correction
            self._last_contact_wall = wall
            self._last_contact_stamp = self._latest_stamp
            self._correction_revision += 1
            correction_revision = self._correction_revision
            corrected = compose_pose(correction, sample.pose)
            self._pose = corrected
        self.get_logger().info(
            f'Wall contact corrected the table pose to x={corrected.x:.3f} '
            f'y={corrected.y:.3f} theta={corrected.theta:.3f}'
        )
        return self._await_published_correction(correction_revision)

    def _await_published_correction(
        self,
        correction_revision: int,
    ) -> bool:
        """Return once the corrected transform has actually reached the wire."""
        # Succeeding before the jump is published would let a client read the
        # stale pose and believe the recalibration did nothing.
        deadline = time.monotonic() + self._odom_stale_timeout
        while time.monotonic() < deadline:
            with self._pose_lock:
                published = self._published_correction_revision
            if published >= correction_revision:
                return True
            time.sleep(self._control_period)
        self.get_logger().warning(
            'corrected pose was not published within the odometry freshness '
            'budget'
        )
        return False

    def _run_controller(
        self,
        goal_handle: Any,
        controller: MotionController,
        feedback: Callable[[ControlStep], None],
    ) -> Tuple[int, str]:
        last_feedback = -math.inf
        while rclpy.ok():
            with self._state_lock:
                self._authority.refresh(time.monotonic())
                authority_lost = (
                    self._authority.generation != self._motion.authority_generation
                    or bool(self._authority.causes(time.monotonic()))
                )
                faulted = bool(self._motion.fault)
                fault_generation_changed = (
                    self._motion.fault_generation
                    != self._motion.reserved_fault_generation
                )
                estop_active = self._motion.estopped
                estop_generation_changed = (
                    self._motion.estop_generation
                    != self._motion.reserved_estop_generation
                )
            if authority_lost:
                return MotionOutcome.AUTHORITY_LOST, 'motion ownership or a safety permit expired'
            if faulted or fault_generation_changed:
                return MotionOutcome.INTERNAL_ERROR, 'latched HAL fault'
            pose, age = self._pose_snapshot()
            safety = evaluate_motion_safety(
                bool(goal_handle.is_cancel_requested),
                estop_active,
                estop_generation_changed,
                age,
                self._odom_stale_timeout,
            )
            if safety == SafetyStop.CANCELED:
                return MotionOutcome.CANCELED, 'goal canceled by client'
            if safety == SafetyStop.ESTOPPED:
                return MotionOutcome.ESTOPPED, 'software emergency stop engaged'
            if safety == SafetyStop.ODOM_STALE or pose is None:
                return (
                    MotionOutcome.ODOM_STALE,
                    f'simulator odometry age {age:.3f}s exceeded '
                    f'{self._odom_stale_timeout:.3f}s',
                )
            now = time.monotonic()
            if now >= self._motion.deadline:
                return MotionOutcome.TIMEOUT, 'total monotonic action deadline exceeded'
            step = controller.step(pose, self._latest_measurement_seconds())
            self._publish_command(step.command.linear, step.command.angular)
            if step.state == StepState.RUNNING:
                if now - last_feedback >= self._feedback_period:
                    feedback(step)
                    last_feedback = now
                time.sleep(self._control_period)
                continue
            if step.state == StepState.SUCCEEDED:
                return MotionOutcome.SUCCEEDED, 'motion completed'
            if step.state == StepState.BLOCKED:
                # The phase and residuals tell an obstacle mid-translation
                # from a rotation that never settles inside its tolerance.
                return (
                    MotionOutcome.BLOCKED,
                    f'insufficient motion progress during {step.phase.name.lower()} '
                    f'(distance remaining {step.distance_remaining:.3f} m, '
                    f'angle remaining {step.angle_remaining:.3f} rad)',
                )
            return MotionOutcome.TIMEOUT, 'total action timeout exceeded'
        return MotionOutcome.INTERNAL_ERROR, 'ROS context stopped'

    def _on_emergency_stop(
        self,
        request: EmergencyStop.Request,
        response: EmergencyStop.Response,
    ) -> EmergencyStop.Response:
        with self._state_lock:
            # Ordinary faults can be acknowledged; a source-clock reset needs
            # a new backend session and pose initialization.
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
        diagnostic.hardware_id = 'gazebo'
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
            self._diagnostic_value(
                'motion_active',
                str(status.motion_active).lower(),
            ),
            self._diagnostic_value(
                'software_estop',
                str(status.emergency_stop_active).lower(),
            ),
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [diagnostic]
        self._diagnostics_pub.publish(array)

    def _status_message(self) -> HalStatus:
        _, age = self._pose_snapshot()
        with self._pose_lock:
            invalid_odom = self._invalid_odom_received
        with self._state_lock:
            estopped = self._motion.estopped
            motion_active = self._motion.reserved
            fault_detail = self._motion.fault
        actions_available = self._actions_ready

        message = HalStatus()
        message.backend = 'sim'
        with self._state_lock:
            message.session_id = self._authority.session
            message.inhibit_causes = list(self._authority.causes(time.monotonic()))
            message.lease_id = self._authority.lease
        message.motion_permitted = not (message.inhibit_causes or estopped or fault_detail)
        message.motion_active = motion_active
        message.emergency_stop_active = estopped
        message.odom_age = -1.0 if math.isinf(age) else float(age)
        if fault_detail:
            message.state = HalStatus.FAULT
            message.detail = fault_detail
        elif message.inhibit_causes:
            message.state = HalStatus.DEGRADED
            message.detail = 'missing safety permits: ' + ', '.join(message.inhibit_causes)
        elif estopped:
            message.state = HalStatus.ESTOPPED
            message.detail = 'software emergency stop active'
        elif invalid_odom or age > self._odom_stale_timeout:
            if math.isinf(age) and not actions_available:
                message.state = HalStatus.INITIALIZING
                message.detail = 'waiting for first valid simulator odometry'
            else:
                message.state = HalStatus.DEGRADED
                message.detail = 'simulator odometry is stale or invalid'
        elif not actions_available:
            message.state = HalStatus.INITIALIZING
            message.detail = 'creating motion action servers'
        elif motion_active:
            message.state = HalStatus.BUSY
            message.detail = 'motion active'
        else:
            message.state = HalStatus.READY
            message.detail = 'ready'
        return message

    def _record_fault(self, detail: str) -> None:
        with self._state_lock:
            self._motion.record_fault(detail)
        self._stop()
        self._publish_health()

    @staticmethod
    def _diagnostic_value(key: str, value: str) -> KeyValue:
        item = KeyValue()
        item.key = key
        item.value = value
        return item

    def _pose_snapshot(self) -> Tuple[Optional[Pose], float]:
        with self._pose_lock:
            pose = self._pose
            stamp = self._pose_monotonic
            source_stamp = self._latest_stamp
        if pose is None:
            return None, math.inf
        reception_age = time.monotonic() - stamp
        if source_stamp is None:
            return pose, math.inf
        source_now = self.get_clock().now().nanoseconds * 1e-9
        source_age = source_now - _stamp_seconds(source_stamp)
        if source_now <= 0.0 or source_age < -0.1:
            return pose, math.inf
        return pose, max(reception_age, source_age)

    def _latest_measurement_seconds(self) -> float:
        with self._pose_lock:
            if self._latest_stamp is None:
                raise RuntimeError('odometry measurement time is unavailable')
            return _stamp_seconds(self._latest_stamp)

    def _require_pose(self) -> Pose:
        pose, _ = self._pose_snapshot()
        if pose is None:
            raise RuntimeError('odometry is required to initialize motion')
        return pose

    def _finish_motion(self) -> None:
        self._stop()
        with self._state_lock:
            self._motion.finish()
        self._publish_health()

    def _publish_command(self, linear: float = 0.0, angular: float = 0.0) -> None:
        # Final inhibition and publish are serialized with e-stop engagement.
        # BEST_EFFORT / depth 1 keeps this critical section off reliable flows.
        with self._state_lock:
            now = time.monotonic()
            self._authority.refresh(now)
            inhibited = self._motion.estopped or bool(self._motion.fault) or bool(
                self._authority.causes(now)
            ) or (
                self._motion.reserved
                and self._motion.interrupted(self._authority.generation)
            )
            message = DriveCommand()
            message.session_id = self._authority.session
            self._command_sequence += 1
            message.sequence = self._command_sequence
            message.valid_until = min(
                now + self._command_timeout,
                self._authority.deadline(now),
                self._motion.deadline,
            )
            message.linear = 0.0 if inhibited else float(linear)
            message.angular = 0.0 if inhibited else float(angular)
            self._cmd_pub.publish(message)

    def _stop(self) -> None:
        self._publish_command()

    @staticmethod
    def _set_goal_terminal_state(goal_handle: Any, code: int) -> None:
        if code in (MotionOutcome.SUCCEEDED, MotionOutcome.CONTACT_INFERRED):
            goal_handle.succeed()
        elif code == MotionOutcome.CANCELED:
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


def main() -> None:
    """Run the simulation HAL with concurrent safety callbacks."""
    rclpy.init()
    node = HalSim()
    # One long-lived action callback must coexist with raw odometry, public
    # pose, health, e-stop, cancellation, and action protocol callbacks.
    executor = MultiThreadedExecutor(num_threads=8)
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
