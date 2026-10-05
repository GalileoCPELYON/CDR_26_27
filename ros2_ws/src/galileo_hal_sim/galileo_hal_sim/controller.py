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

"""Pure motion machine the simulation backend runs in place of the G474 firmware."""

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
    """Return ``config`` lowered to ``limits``, as the G474 caps its profile (ADR-045)."""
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
    """Pure state machine implementing rotate, translate, and three-phase goto."""

    def __init__(self, config: ControllerConfig) -> None:
        self._config = config
        self._kind = ''
        self._phase = Phase.ROTATE_INIT
        self._target_pose: Optional[Pose] = None
        self._rotation_target = 0.0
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
        self._phase = Phase.ROTATE_FINAL
        self._rotation_target = normalize_angle(pose.theta + relative_angle)
        self._reset_progress(now, abs(normalize_angle(self._rotation_target - pose.theta)))

    def start_translate(self, pose: Pose, distance: float, now: float) -> None:
        """Start a signed translation while retaining the initial heading."""
        self._reset_command(now)
        self._kind = 'translate'
        self._phase = Phase.TRANSLATE
        self._translation_start = pose
        self._translation_heading = pose.theta
        self._translation_distance = distance
        self._reset_progress(now, abs(distance))

    def start_goto(self, pose: Pose, target: Pose, now: float) -> None:
        """Start a three-phase point-to-point move."""
        self._reset_command(now)
        self._kind = 'goto'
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

    def _step_rotation(self, pose: Pose, now: float) -> ControlStep:
        error = normalize_angle(self._rotation_target - pose.theta)
        remaining = abs(error)
        if remaining <= self._config.angle_tolerance:
            if self._kind == 'goto' and self._phase == Phase.ROTATE_INIT:
                self._begin_goto_translation(pose, now)
                return self._step_translation(pose, now)
            return self._terminal(StepState.SUCCEEDED)
        if self._is_stalled(now, remaining, self._config.min_angular_progress):
            return self._terminal(StepState.BLOCKED, angle_remaining=error)
        braking_speed = math.sqrt(
            2.0 * self._config.angular_accel_max
            * max(0.0, remaining - self._config.angle_tolerance)
        )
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
                return self._step_rotation(pose, now)
            return self._terminal(StepState.SUCCEEDED)
        if self._is_stalled(now, remaining, self._config.min_linear_progress):
            return self._terminal(
                StepState.BLOCKED,
                distance_remaining=direction * remaining,
                angle_remaining=normalize_angle(desired_heading - pose.theta),
            )

        braking_speed = math.sqrt(
            2.0 * self._config.linear_accel_max
            * max(0.0, remaining - self._config.dist_tolerance)
        )
        linear_magnitude = min(
            clamp(self._config.k_lin * remaining, self._config.v_min,
                  self._config.v_max),
            braking_speed,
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
