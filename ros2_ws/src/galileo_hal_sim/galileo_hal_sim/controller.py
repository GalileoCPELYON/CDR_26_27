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

"""Pure planar motion and frame-transform logic for the simulation HAL."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, IntEnum
import math
from typing import Optional


@dataclass(frozen=True)
class Pose:
    """Planar pose expressed in metres and radians."""

    x: float
    y: float
    theta: float


@dataclass(frozen=True)
class Velocity:
    """Body-frame velocity command."""

    linear: float = 0.0
    angular: float = 0.0


class Phase(IntEnum):
    """Motion phases; values match ``GoToPose.Feedback`` constants."""

    ROTATE_INIT = 0
    TRANSLATE = 1
    ROTATE_FINAL = 2


class StepState(Enum):
    """State returned by one pure controller iteration."""

    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    BLOCKED = 'blocked'
    TIMEOUT = 'timeout'


class SafetyStop(Enum):
    """Safety condition which must terminate an active motion."""

    NONE = 'none'
    CANCELED = 'canceled'
    ESTOPPED = 'estopped'
    ODOM_STALE = 'odom_stale'


@dataclass(frozen=True)
class ControlStep:
    """Output of a controller iteration."""

    state: StepState
    command: Velocity
    phase: Phase
    distance_remaining: float = 0.0
    angle_remaining: float = 0.0


@dataclass(frozen=True)
class ControllerConfig:
    """Tunable motion controller and progress-monitoring values."""

    v_max: float
    w_max: float
    v_min: float
    w_min: float
    k_lin: float
    k_ang: float
    translation_heading_w_max: float
    dist_tolerance: float
    angle_tolerance: float
    stall_window: float
    min_linear_progress: float
    min_angular_progress: float


def normalize_angle(angle: float) -> float:
    """Return ``angle`` normalized to ``[-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, lower: float, upper: float) -> float:
    """Clamp a numeric value to an inclusive range."""
    return max(lower, min(upper, value))


def compose_pose(parent_from_child: Pose, child_from_object: Pose) -> Pose:
    """Compose two planar transforms."""
    cosine = math.cos(parent_from_child.theta)
    sine = math.sin(parent_from_child.theta)
    return Pose(
        x=parent_from_child.x
        + cosine * child_from_object.x
        - sine * child_from_object.y,
        y=parent_from_child.y
        + sine * child_from_object.x
        + cosine * child_from_object.y,
        theta=normalize_angle(parent_from_child.theta + child_from_object.theta),
    )


def inverse_pose(transform: Pose) -> Pose:
    """Invert a planar transform."""
    cosine = math.cos(transform.theta)
    sine = math.sin(transform.theta)
    return Pose(
        x=-cosine * transform.x - sine * transform.y,
        y=sine * transform.x - cosine * transform.y,
        theta=normalize_angle(-transform.theta),
    )


def map_from_raw_transform(start_pose: Pose, first_raw_pose: Pose) -> Pose:
    """Build the offset which maps raw simulator odometry into ``map``."""
    return compose_pose(start_pose, inverse_pose(first_raw_pose))


def is_finite_pose(pose: Pose) -> bool:
    """Return whether every pose component is finite."""
    return all(math.isfinite(value) for value in (pose.x, pose.y, pose.theta))


def is_pose_within_field(
    pose: Pose,
    field_length: float,
    field_width: float,
    footprint_radius: float,
) -> bool:
    """Check conservative robot-centre bounds against the rectangular field."""
    if not is_finite_pose(pose):
        return False
    return (
        footprint_radius <= pose.x <= field_length - footprint_radius
        and footprint_radius <= pose.y <= field_width - footprint_radius
    )


def evaluate_motion_safety(
    cancel_requested: bool,
    estop_active: bool,
    estop_generation_changed: bool,
    odom_age: float,
    odom_stale_timeout: float,
) -> SafetyStop:
    """Apply safety termination precedence without any ROS dependencies."""
    if cancel_requested:
        return SafetyStop.CANCELED
    if estop_active or estop_generation_changed:
        return SafetyStop.ESTOPPED
    if odom_age > odom_stale_timeout:
        return SafetyStop.ODOM_STALE
    return SafetyStop.NONE


class _ProgressMonitor:
    """Detect lack of meaningful progress over a monotonic time window."""

    def __init__(self, now: float, remaining: float) -> None:
        self._anchor_time = now
        self._anchor_remaining = remaining

    def stalled(
        self,
        now: float,
        remaining: float,
        required_progress: float,
        window: float,
    ) -> bool:
        """Return true once progress remains below the configured threshold."""
        if self._anchor_remaining - remaining >= required_progress:
            self._anchor_time = now
            self._anchor_remaining = remaining
            return False
        return now - self._anchor_time >= window


class MotionController:
    """Pure state machine implementing rotate, translate, and three-phase goto."""

    def __init__(self, config: ControllerConfig) -> None:
        self._config = config
        self._kind = ''
        self._phase = Phase.ROTATE_INIT
        self._deadline = 0.0
        self._target_pose: Optional[Pose] = None
        self._rotation_target = 0.0
        self._translation_start: Optional[Pose] = None
        self._translation_heading = 0.0
        self._translation_distance = 0.0
        self._progress: Optional[_ProgressMonitor] = None

    @property
    def phase(self) -> Phase:
        """Return the current phase."""
        return self._phase

    def start_rotate(self, pose: Pose, relative_angle: float, now: float, timeout: float) -> None:
        """Start a relative shortest-path rotation."""
        self._kind = 'rotate'
        self._phase = Phase.ROTATE_FINAL
        self._deadline = now + timeout
        self._rotation_target = normalize_angle(pose.theta + relative_angle)
        self._reset_progress(now, abs(normalize_angle(self._rotation_target - pose.theta)))

    def start_translate(self, pose: Pose, distance: float, now: float, timeout: float) -> None:
        """Start a signed translation while retaining the initial heading."""
        self._kind = 'translate'
        self._phase = Phase.TRANSLATE
        self._deadline = now + timeout
        self._translation_start = pose
        self._translation_heading = pose.theta
        self._translation_distance = distance
        self._reset_progress(now, abs(distance))

    def start_goto(self, pose: Pose, target: Pose, now: float, timeout: float) -> None:
        """Start a three-phase point-to-point move."""
        self._kind = 'goto'
        self._deadline = now + timeout
        self._target_pose = target
        distance = math.hypot(target.x - pose.x, target.y - pose.y)
        if distance <= self._config.dist_tolerance:
            self._begin_final_rotation(pose, now)
            return
        self._phase = Phase.ROTATE_INIT
        self._rotation_target = math.atan2(target.y - pose.y, target.x - pose.x)
        self._reset_progress(now, abs(normalize_angle(self._rotation_target - pose.theta)))

    def step(self, pose: Pose, now: float) -> ControlStep:
        """Advance the active motion by one controller iteration."""
        if now >= self._deadline:
            return self._terminal(StepState.TIMEOUT)
        if self._phase in (Phase.ROTATE_INIT, Phase.ROTATE_FINAL):
            return self._step_rotation(pose, now)
        return self._step_translation(pose, now)

    def _step_rotation(self, pose: Pose, now: float) -> ControlStep:
        error = normalize_angle(self._rotation_target - pose.theta)
        remaining = abs(error)
        if remaining <= self._config.angle_tolerance:
            if self._kind == 'goto' and self._phase == Phase.ROTATE_INIT:
                self._begin_goto_translation(pose, now)
                return self.step(pose, now)
            return self._terminal(StepState.SUCCEEDED)
        if self._is_stalled(now, remaining, self._config.min_angular_progress):
            return self._terminal(StepState.BLOCKED)
        angular = clamp(
            self._config.k_ang * error,
            -self._config.w_max,
            self._config.w_max,
        )
        if abs(angular) < self._config.w_min:
            angular = math.copysign(self._config.w_min, error)
        return ControlStep(
            state=StepState.RUNNING,
            command=Velocity(angular=angular),
            phase=self._phase,
            angle_remaining=error,
        )

    def _step_translation(self, pose: Pose, now: float) -> ControlStep:
        if self._kind == 'goto':
            assert self._target_pose is not None
            dx = self._target_pose.x - pose.x
            dy = self._target_pose.y - pose.y
            remaining = math.hypot(dx, dy)
            desired_heading = math.atan2(dy, dx)
            direction = 1.0
        else:
            assert self._translation_start is not None
            dx = pose.x - self._translation_start.x
            dy = pose.y - self._translation_start.y
            projected = (
                dx * math.cos(self._translation_heading)
                + dy * math.sin(self._translation_heading)
            )
            direction = 1.0 if self._translation_distance >= 0.0 else -1.0
            remaining = max(
                0.0,
                abs(self._translation_distance) - direction * projected,
            )
            desired_heading = self._translation_heading

        if remaining <= self._config.dist_tolerance:
            if self._kind == 'goto':
                self._begin_final_rotation(pose, now)
                return self.step(pose, now)
            return self._terminal(StepState.SUCCEEDED)
        if self._is_stalled(now, remaining, self._config.min_linear_progress):
            return self._terminal(StepState.BLOCKED)

        linear_magnitude = clamp(
            self._config.k_lin * remaining,
            self._config.v_min,
            self._config.v_max,
        )
        heading_error = normalize_angle(desired_heading - pose.theta)
        angular = clamp(
            self._config.k_ang * heading_error,
            -self._config.translation_heading_w_max,
            self._config.translation_heading_w_max,
        )
        return ControlStep(
            state=StepState.RUNNING,
            command=Velocity(linear=direction * linear_magnitude, angular=angular),
            phase=self._phase,
            distance_remaining=direction * remaining,
            angle_remaining=heading_error,
        )

    def _begin_goto_translation(self, pose: Pose, now: float) -> None:
        assert self._target_pose is not None
        self._phase = Phase.TRANSLATE
        self._translation_start = pose
        self._translation_heading = math.atan2(
            self._target_pose.y - pose.y,
            self._target_pose.x - pose.x,
        )
        remaining = math.hypot(
            self._target_pose.x - pose.x,
            self._target_pose.y - pose.y,
        )
        self._reset_progress(now, remaining)

    def _begin_final_rotation(self, pose: Pose, now: float) -> None:
        assert self._target_pose is not None
        self._phase = Phase.ROTATE_FINAL
        self._rotation_target = normalize_angle(self._target_pose.theta)
        remaining = abs(normalize_angle(self._rotation_target - pose.theta))
        self._reset_progress(now, remaining)

    def _reset_progress(self, now: float, remaining: float) -> None:
        self._progress = _ProgressMonitor(now, remaining)

    def _is_stalled(self, now: float, remaining: float, required: float) -> bool:
        assert self._progress is not None
        return self._progress.stalled(
            now,
            remaining,
            required,
            self._config.stall_window,
        )

    def _terminal(self, state: StepState) -> ControlStep:
        return ControlStep(state=state, command=Velocity(), phase=self._phase)
