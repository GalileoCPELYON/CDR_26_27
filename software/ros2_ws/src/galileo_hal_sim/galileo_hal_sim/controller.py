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

"""Pure motion machine the simulation backend runs in place of the G473 firmware."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum, IntEnum
import math
from typing import Optional

from galileo_config.body import MotionLimits
from galileo_config.geometry import normalize_angle, Pose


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
    linear_accel_max: float
    angular_accel_max: float
    translation_heading_w_max: float
    dist_tolerance: float
    angle_tolerance: float
    stall_window: float
    min_linear_progress: float
    min_angular_progress: float


def nominal_limits(config: ControllerConfig) -> MotionLimits:
    """Return the profile the controller runs when nothing caps it."""
    return MotionLimits(config.v_max, config.w_max, config.linear_accel_max,
                        config.angular_accel_max)


def capped(config: ControllerConfig, limits: MotionLimits) -> ControllerConfig:
    """Return ``config`` lowered to ``limits``, as the G473 caps its profile (ADR-047)."""
    w_max = min(config.w_max, limits.angular_speed)
    return replace(
        config,
        v_max=min(config.v_max, limits.linear_speed),
        w_max=w_max,
        v_min=min(config.v_min, limits.linear_speed),
        w_min=min(config.w_min, w_max),
        linear_accel_max=min(config.linear_accel_max, limits.linear_acceleration),
        angular_accel_max=min(config.angular_accel_max, limits.angular_acceleration),
        translation_heading_w_max=min(config.translation_heading_w_max, w_max),
    )


def clamp(value: float, lower: float, upper: float) -> float:
    """Clamp a numeric value to an inclusive range."""
    return max(lower, min(upper, value))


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
    """
    Pure state machine implementing rotate, translate, and three-phase goto.

    Every phase brakes towards its target itself; the tolerances only judge
    the arrival (ADR-052). A phase that starts within its tolerance does
    nothing; one that moves stops when one more period would leave more error
    than stopping now, or once past the target. Stopped by the stall window
    within its tolerance, it has arrived too. The last stretch of a goto,
    within the distance tolerance, runs straight along the heading.
    """

    def __init__(self, config: ControllerConfig) -> None:
        self._config = config
        self._kind = ''
        self._phase = Phase.ROTATE_INIT
        self._target_pose: Optional[Pose] = None
        self._rotation_target = 0.0
        self._rotation_sign = 0.0
        self._engaged = False
        self._locked = False
        self._translation_start: Optional[Pose] = None
        self._translation_heading = 0.0
        self._translation_distance = 0.0
        self._progress: Optional[_ProgressMonitor] = None
        self._last_command = Velocity()
        self._last_command_time = 0.0

    def start_rotate(self, pose: Pose, relative_angle: float, now: float) -> None:
        """Start a relative shortest-path rotation."""
        self._reset_command(now)
        self._kind = 'rotate'
        self._begin_rotation(
            Phase.ROTATE_FINAL, pose, normalize_angle(pose.theta + relative_angle), now,
        )

    def start_translate(self, pose: Pose, distance: float, now: float) -> None:
        """Start a signed translation while retaining the initial heading."""
        self._reset_command(now)
        self._kind = 'translate'
        self._translation_start = pose
        self._translation_heading = pose.theta
        self._translation_distance = distance
        self._begin_phase(Phase.TRANSLATE, now, abs(distance))

    def start_goto(self, pose: Pose, target: Pose, now: float) -> None:
        """Start a three-phase point-to-point move."""
        self._reset_command(now)
        self._kind = 'goto'
        self._target_pose = target
        distance = math.hypot(target.x - pose.x, target.y - pose.y)
        if distance <= self._config.dist_tolerance:
            self._begin_final_rotation(pose, now)
            return
        self._begin_rotation(
            Phase.ROTATE_INIT, pose, math.atan2(target.y - pose.y, target.x - pose.x), now,
        )

    def step(self, pose: Pose, now: float) -> ControlStep:
        """Advance the active motion by one controller iteration."""
        if self._phase in (Phase.ROTATE_INIT, Phase.ROTATE_FINAL):
            desired = self._step_rotation(pose, now)
        else:
            desired = self._step_translation(pose, now)
        if desired.state != StepState.RUNNING:
            self._reset_command(now)
            return desired
        elapsed = max(0.0, now - self._last_command_time)
        linear_delta = self._config.linear_accel_max * elapsed
        angular_delta = self._config.angular_accel_max * elapsed
        command = Velocity(
            linear=clamp(
                desired.command.linear,
                self._last_command.linear - linear_delta,
                self._last_command.linear + linear_delta,
            ),
            angular=clamp(
                desired.command.angular,
                self._last_command.angular - angular_delta,
                self._last_command.angular + angular_delta,
            ),
        )
        self._last_command = command
        self._last_command_time = now
        return replace(desired, command=command)

    def _arrived(
        self, judged: float, remaining: float, tolerance: float, speed: float, now: float,
        passed: bool = False,
    ) -> bool:
        """Return whether the phase is over; ``judged`` is what the tolerance judges."""
        if judged > tolerance:
            self._engaged = True
            return False
        # Stopping now leaves less than one more period would: half of what
        # the last speed covers in one.
        half_step = 0.5 * abs(speed) * max(0.0, now - self._last_command_time)
        return not self._engaged or passed or remaining <= half_step

    def _step_rotation(self, pose: Pose, now: float) -> ControlStep:
        error = normalize_angle(self._rotation_target - pose.theta)
        remaining = abs(error)
        tolerance = self._config.angle_tolerance
        stalled = self._is_stalled(now, remaining, self._config.min_angular_progress)
        # A rotation that can no longer refine within its tolerance has arrived.
        if self._arrived(
            remaining, remaining, tolerance, self._last_command.angular, now,
            passed=error * self._rotation_sign < 0.0,
        ) or (stalled and remaining <= tolerance):
            if self._kind == 'goto' and self._phase == Phase.ROTATE_INIT:
                self._begin_goto_translation(pose, now)
                return self._step_translation(pose, now)
            return self._terminal(StepState.SUCCEEDED)
        if stalled:
            return self._terminal(StepState.BLOCKED, angle_remaining=error)
        braking_speed = math.sqrt(2.0 * self._config.angular_accel_max * remaining)
        angular = math.copysign(min(
            clamp(self._config.k_ang * remaining, self._config.w_min,
                  self._config.w_max),
            braking_speed,
        ), error)
        return ControlStep(
            state=StepState.RUNNING,
            command=Velocity(angular=angular),
            phase=self._phase,
            angle_remaining=error,
        )

    def _step_translation(self, pose: Pose, now: float) -> ControlStep:
        tolerance = self._config.dist_tolerance
        # What the tolerance judges: the distance to a goto's target.
        judged = 0.0
        if self._kind == 'goto':
            assert self._target_pose is not None
            judged = math.hypot(self._target_pose.x - pose.x, self._target_pose.y - pose.y)
            if judged > tolerance:
                self._locked = False  # pushed off the line: aim again
            elif self._engaged and not self._locked:
                self._lock_on_target(pose)
        direction = 1.0
        if self._kind == 'goto' and not self._locked:
            assert self._target_pose is not None
            remaining = judged
            desired_heading = math.atan2(
                self._target_pose.y - pose.y, self._target_pose.x - pose.x,
            )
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
            if self._kind != 'goto':
                judged = remaining
        # A goto reports the distance to its target, a translation what is left.
        reported = judged if self._kind == 'goto' else direction * remaining

        stalled = self._is_stalled(now, remaining, self._config.min_linear_progress)
        if self._arrived(
            judged, remaining, tolerance, self._last_command.linear, now,
        ) or (stalled and judged <= tolerance):
            if self._kind == 'goto':
                self._begin_final_rotation(pose, now)
                return self._step_rotation(pose, now)
            return self._terminal(StepState.SUCCEEDED)
        heading_error = normalize_angle(desired_heading - pose.theta)
        if stalled:
            return self._terminal(
                StepState.BLOCKED,
                distance_remaining=reported,
                angle_remaining=heading_error,
            )

        braking_speed = math.sqrt(2.0 * self._config.linear_accel_max * remaining)
        linear_magnitude = min(
            clamp(self._config.k_lin * remaining, self._config.v_min,
                  self._config.v_max),
            braking_speed,
        )
        angular = clamp(
            self._config.k_ang * heading_error,
            -self._config.translation_heading_w_max,
            self._config.translation_heading_w_max,
        )
        return ControlStep(
            state=StepState.RUNNING,
            command=Velocity(linear=direction * linear_magnitude, angular=angular),
            phase=self._phase,
            distance_remaining=reported,
            angle_remaining=heading_error,
        )

    def _lock_on_target(self, pose: Pose) -> None:
        """Run the last stretch straight: aiming at a point mm away would swing the heading."""
        assert self._target_pose is not None
        self._locked = True
        self._translation_start = pose
        self._translation_heading = pose.theta
        # Already past the target's foot on that line: nothing left to drive.
        self._translation_distance = max(0.0, (
            (self._target_pose.x - pose.x) * math.cos(pose.theta)
            + (self._target_pose.y - pose.y) * math.sin(pose.theta)
        ))

    def _begin_phase(self, phase: Phase, now: float, remaining: float) -> None:
        """Every phase starts idle: within its tolerance it has nothing to do."""
        self._phase = phase
        self._engaged = False
        self._locked = False
        self._reset_progress(now, remaining)

    def _begin_rotation(self, phase: Phase, pose: Pose, target: float, now: float) -> None:
        self._rotation_target = target
        error = normalize_angle(target - pose.theta)
        self._rotation_sign = math.copysign(1.0, error) if error != 0.0 else 0.0
        self._begin_phase(phase, now, abs(error))

    def _begin_goto_translation(self, pose: Pose, now: float) -> None:
        assert self._target_pose is not None
        remaining = math.hypot(
            self._target_pose.x - pose.x,
            self._target_pose.y - pose.y,
        )
        self._begin_phase(Phase.TRANSLATE, now, remaining)

    def _begin_final_rotation(self, pose: Pose, now: float) -> None:
        assert self._target_pose is not None
        self._begin_rotation(
            Phase.ROTATE_FINAL, pose, normalize_angle(self._target_pose.theta), now,
        )

    def _reset_progress(self, now: float, remaining: float) -> None:
        self._progress = _ProgressMonitor(now, remaining)

    def _reset_command(self, now: float) -> None:
        self._last_command = Velocity()
        self._last_command_time = now

    def _is_stalled(self, now: float, remaining: float, required: float) -> bool:
        assert self._progress is not None
        return self._progress.stalled(
            now,
            remaining,
            required,
            self._config.stall_window,
        )

    def _terminal(
        self, state: StepState, distance_remaining: float = 0.0, angle_remaining: float = 0.0,
    ) -> ControlStep:
        # A stop always commands zero; the residuals only say where it happened.
        return ControlStep(
            state=state,
            command=Velocity(),
            phase=self._phase,
            distance_remaining=distance_remaining,
            angle_remaining=angle_remaining,
        )
