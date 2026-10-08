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

"""The motor board emulated over Gazebo, below the one HAL contract."""

from __future__ import annotations

import math
import time
from typing import Optional, Tuple, Union

from galileo_config.body import MotionLimits
from galileo_config.geometry import is_finite_pose, normalize_angle, Pose, yaw_from_quaternion
from galileo_hal_core.backend import (
    BackendEvents,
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
from galileo_hal_core.configuration import HalConfiguration
from galileo_hal_sim.configuration import declare_parameters, load_configuration, SimConfiguration
from galileo_hal_sim.controller import (
    capped,
    ControlStep,
    MotionController,
    nominal_limits,
    StepState,
    Velocity,
)
from galileo_hal_sim.estimator import SimEstimator, stamp_seconds
from galileo_hal_sim.recalibration import (
    approach_distance,
    classify_approach,
    ContactVerdict,
    is_within_reach,
    plausible_contact,
)
from galileo_interfaces.action import Recalibrate
from galileo_interfaces.msg import DriveCommand, MotionOutcome
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


# A measurement clock going back by more than this is a new simulation, not
# network reordering: continuing would invent a pose.
SOURCE_RESET_JUMP = 0.5


class SimBackend(MotionBackend):
    """
    Stand in for the G473: drifting odometry, three-phase motion and docking.

    Ground truth arrives on the private ``sim/odom_raw`` and is never
    republished (ADR-019); velocities leave on the private ``sim/cmd_vel_raw``
    through an independent watchdog, which plays the firmware's motor watchdog.
    """

    name = 'sim'
    hardware_id = 'gazebo'

    _node: Node
    _events: BackendEvents
    _config: SimConfiguration
    _estimator: SimEstimator

    def __init__(self) -> None:
        # Velocity the current motion asks for; zero whenever it may not drive.
        self._command = Velocity()
        self._sequence = 0
        self._source_reset = False
        self._rejected = False

    def attach(self, node: Node, config: HalConfiguration, events: BackendEvents) -> None:
        """Declare the emulated board's parameters and its private topics."""
        declare_parameters(node)
        self._config = load_configuration(lambda name: node.get_parameter(name).value)
        self._node = node
        self._events = events
        self._estimator = SimEstimator(
            self._config.error_model,
            config.start_pose,
            (config.start_position_bound, config.start_heading_bound),
        )
        self._command_pub = node.create_publisher(
            DriveCommand,
            'sim/cmd_vel_raw',
            # A velocity heartbeat must never back-pressure odometry or e-stop
            # callbacks. The independent watchdog turns any dropped stream into
            # a stop, so KEEP_LAST(1) + best effort is the safe semantic.
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        node.create_subscription(
            Odometry,
            'sim/odom_raw',
            self._on_raw_odom,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    @property
    def distance_tolerance(self) -> float:
        """Return the emulated controller's arrival tolerance on distance."""
        return self._config.controller.dist_tolerance

    @property
    def angle_tolerance(self) -> float:
        """Return the emulated controller's arrival tolerance on heading."""
        return self._config.controller.angle_tolerance

    @property
    def nominal_limits(self) -> MotionLimits:
        """Return the emulated controller's own profile."""
        return nominal_limits(self._config.controller)

    def estimate(self) -> Optional[Estimate]:
        """Return the emulated board's latest coherent estimate."""
        return self._estimator.snapshot()

    @property
    def measurement_rejected(self) -> bool:
        """Return whether the latest simulator sample was unusable."""
        return self._rejected

    def admission_error(self, motion: Motion, estimate: Estimate) -> Optional[str]:
        """Refuse a docking beyond the approach budget this board owns (ADR-018)."""
        # A long blind push at contact speed crosses ground the robot cannot
        # see and costs match time: navigate near the edge first.
        if isinstance(motion, RecalibrateMotion) and not is_within_reach(
            estimate.pose, motion.contact, self._config.recalibration,
        ):
            return (
                'Recalibrate pose is beyond the docking approach budget; '
                'navigate closer to the edge first'
            )
        return None

    def begin(self, motion: Motion, limits: MotionLimits) -> MotionRun:
        """Start the emulated motion machine from the latest estimate, under ``limits``."""
        if isinstance(motion, RecalibrateMotion):
            return _DockingRun(self, motion, limits)
        controller = MotionController(capped(self._config.controller, limits))
        pose, now = self._latest()
        if isinstance(motion, GoToMotion):
            controller.start_goto(pose, motion.target, now)
        elif isinstance(motion, RotateMotion):
            controller.start_rotate(pose, motion.angle, now)
        else:
            assert isinstance(motion, TranslateMotion)
            controller.start_translate(pose, motion.distance, now)
        return _ControllerRun(self, controller)

    def grant(self, session: str, valid_until: float, allowed: bool) -> None:
        """Send the private drive command the watchdog forwards until it expires."""
        if not allowed:
            self._command = Velocity()
        message = DriveCommand()
        message.session_id = session
        self._sequence += 1
        message.sequence = self._sequence
        message.valid_until = valid_until
        message.linear = float(self._command.linear)
        message.angular = float(self._command.angular)
        self._command_pub.publish(message)

    def declare_pose(self, pose: Pose, bounds: Tuple[float, float, float]) -> Optional[int]:
        """Rewrite the emulated correction to the declared pose."""
        return self._estimator.declare(pose, bounds)

    def _on_raw_odom(self, message: Odometry) -> None:
        if self._source_reset:
            return
        seconds = stamp_seconds(message.header.stamp)
        previous = self._estimator.last_seconds
        if previous is not None and seconds < previous - SOURCE_RESET_JUMP:
            # Clock reset requires a new launch from a known starting pose,
            # not an invented continuation.
            self._source_reset = True
            self._events.backend_fault(
                'odometry clock reset: restart from a known pose', restart_required=True,
            )
            return
        quaternion = message.pose.pose.orientation
        components = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
        if not all(math.isfinite(item) for item in components) or not math.isclose(
            sum(item * item for item in components), 1.0, abs_tol=1e-3,
        ):
            self._events.backend_fault(
                'invalid source odometry quaternion; restart with a known pose',
            )
            return
        truth = Pose(
            x=float(message.pose.pose.position.x),
            y=float(message.pose.pose.position.y),
            theta=yaw_from_quaternion(quaternion),
        )
        if not is_finite_pose(truth):
            self._rejected = True
            self._node.get_logger().error('Discarded non-finite simulator odometry')
            self._events.backend_health_changed()
            return
        # Sensor error is a process of the simulated world, so it advances with
        # simulated time, unlike the safety deadlines which stay on wall time.
        if self._estimator.ingest(truth, message.header.stamp, time.monotonic()):
            self._rejected = False

    def _latest(self) -> Tuple[Pose, float]:
        """Return the latest table pose and its measurement time."""
        estimate = self._estimator.snapshot()
        if estimate is None:
            raise RuntimeError('odometry is required to drive')
        return estimate.pose, estimate.seconds

    def _drive(self, controller: MotionController) -> Tuple[ControlStep, Pose, float]:
        """Advance ``controller`` from the latest estimate and hold its command."""
        pose, now = self._latest()
        step = controller.step(pose, now)
        self._command = step.command
        return step, pose, now

    def _apply_contact(self, motion: RecalibrateMotion) -> int:
        revision, corrected = self._estimator.apply_contact(motion.contact, int(motion.wall))
        self._node.get_logger().info(
            f'Wall contact corrected the table pose to x={corrected.x:.3f} '
            f'y={corrected.y:.3f} theta={corrected.theta:.3f}'
        )
        return revision


def _blocked(step: ControlStep) -> Outcome:
    # The phase and residuals tell an obstacle mid-translation from a
    # rotation that never settles inside its tolerance.
    return Outcome(
        MotionOutcome.BLOCKED,
        f'insufficient motion progress during {step.phase.name.lower()} '
        f'(distance remaining {step.distance_remaining:.3f} m, '
        f'angle remaining {step.angle_remaining:.3f} rad)',
    )


class _ControllerRun(MotionRun):
    """GoToPose, Rotate or Translate: one controller from start to end."""

    def __init__(self, backend: SimBackend, controller: MotionController) -> None:
        self._backend = backend
        self._controller = controller

    def step(self) -> Union[Progress, Outcome]:
        step, _, _ = self._backend._drive(self._controller)
        if step.state is StepState.RUNNING:
            return Progress(int(step.phase), step.distance_remaining, step.angle_remaining)
        if step.state is StepState.SUCCEEDED:
            return Outcome(MotionOutcome.SUCCEEDED, 'motion completed')
        return _blocked(step)


class _DockingRun(MotionRun):
    """Recalibrate: face the wall, dock against it, then correct the table pose."""

    def __init__(
        self, backend: SimBackend, motion: RecalibrateMotion, limits: MotionLimits,
    ) -> None:
        self._backend = backend
        self._motion = motion
        self._limits = limits
        self._phase: int = Recalibrate.Feedback.PHASE_FACE_WALL
        # The goal carries only the edge (ADR-018), so the heading to hold and
        # the travel budget are both derived here from the table geometry and
        # the current estimate.
        pose, now = backend._latest()
        self._controller = MotionController(capped(backend._config.controller, limits))
        self._controller.start_rotate(
            pose, normalize_angle(motion.contact.heading - pose.theta), now,
        )
        self._budget = 0.0

    def step(self) -> Union[Progress, Outcome]:
        step, pose, now = self._backend._drive(self._controller)
        if step.state is StepState.RUNNING:
            return Progress(self._phase, step.distance_remaining, step.angle_remaining)
        if self._phase == Recalibrate.Feedback.PHASE_FACE_WALL:
            if step.state is not StepState.SUCCEEDED:
                blocked = _blocked(step)
                return Outcome(blocked.code, f'could not square up to the wall: {blocked.detail}')
            self._approach(pose, now)
            return Progress(self._phase, self._budget, 0.0)
        return self._conclude(step, pose)

    def _approach(self, pose: Pose, now: float) -> None:
        config = self._backend._config
        self._phase = Recalibrate.Feedback.PHASE_APPROACH
        self._budget = approach_distance(pose, self._motion.contact, config.recalibration)
        self._controller = MotionController(capped(config.approach_controller, self._limits))
        self._controller.start_translate(pose, self._budget, now)

    def _conclude(self, step: ControlStep, pose: Pose) -> Outcome:
        contact, span = self._motion.contact, self._motion.span
        verdict = classify_approach(
            blocked=step.state is StepState.BLOCKED,
            plausible=(
                self._motion.within_span(pose)
                and plausible_contact(pose, contact, self._backend._config.recalibration)
            ),
        )
        if verdict is ContactVerdict.UNCONFIRMED:
            return Outcome(
                MotionOutcome.CONTACT_UNCONFIRMED,
                f'unconfirmed stall: normal residual '
                f'{abs(contact.measured(pose) - contact.coordinate):.3f} m, '
                f'heading residual '
                f'{abs(normalize_angle(pose.theta - contact.heading)):.3f} rad; '
                f'docking span [{span[0]:.3f}, {span[1]:.3f}], '
                f'tangent {self._motion.along(pose):.3f}; pose not corrected',
            )
        if verdict is ContactVerdict.NO_CONTACT:
            return Outcome(
                MotionOutcome.NO_CONTACT,
                f'travelled the whole {self._budget:.3f} m approach budget without '
                'touching the wall; the table pose was left uncorrected',
            )
        return Outcome(
            MotionOutcome.CONTACT_INFERRED,
            'sensorless wall contact inferred; uncertainty retained',
            revision=self._backend._apply_contact(self._motion),
        )
