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

"""Behavioral tests for the pure simulation motion controller."""

import math

from galileo_hal_sim.controller import (
    compose_pose,
    ControllerConfig,
    evaluate_motion_safety,
    is_pose_within_field,
    map_from_raw_transform,
    MotionController,
    normalize_angle,
    Phase,
    Pose,
    SafetyStop,
    StepState,
)
from galileo_interfaces.action import GoToPose
import pytest


def controller_config(**overrides: float) -> ControllerConfig:
    """Create an explicit test fixture independent from production YAML."""
    values = {
        'v_max': 0.4,
        'w_max': 2.0,
        'v_min': 0.03,
        'w_min': 0.06,
        'k_lin': 1.5,
        'k_ang': 3.0,
        'translation_heading_w_max': 0.5,
        'dist_tolerance': 0.015,
        'angle_tolerance': 0.02,
        'stall_window': 0.6,
        'min_linear_progress': 0.005,
        'min_angular_progress': 0.02,
    }
    values.update(overrides)
    return ControllerConfig(**values)


def test_normalize_angle_wraps_to_shortest_path() -> None:
    assert normalize_angle(3.0 * math.pi) == pytest.approx(math.pi)
    assert normalize_angle(-3.0 * math.pi) == pytest.approx(-math.pi)


def test_controller_phases_match_the_public_action_contract() -> None:
    assert int(Phase.ROTATE_INIT) == GoToPose.Feedback.PHASE_ROTATE_INIT
    assert int(Phase.TRANSLATE) == GoToPose.Feedback.PHASE_TRANSLATE
    assert int(Phase.ROTATE_FINAL) == GoToPose.Feedback.PHASE_ROTATE_FINAL


def test_raw_odometry_is_anchored_at_configured_start_pose() -> None:
    raw_initial = Pose(4.0, -2.0, 0.4)
    configured_start = Pose(0.25, 0.25, 0.0)
    offset = map_from_raw_transform(configured_start, raw_initial)
    mapped = compose_pose(offset, raw_initial)
    assert mapped.x == pytest.approx(configured_start.x)
    assert mapped.y == pytest.approx(configured_start.y)
    assert mapped.theta == pytest.approx(configured_start.theta)


def test_negative_translation_commands_reverse_without_turning() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, 0.2)
    controller.start_translate(start, -0.5, now=0.0, timeout=10.0)
    step = controller.step(start, now=0.01)
    assert step.state == StepState.RUNNING
    assert step.phase == Phase.TRANSLATE
    assert step.command.linear < 0.0
    assert step.command.angular == pytest.approx(0.0)
    assert step.distance_remaining < 0.0


def test_translation_progress_is_projected_on_initial_heading() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, math.pi / 2.0)
    controller.start_translate(start, 0.5, now=0.0, timeout=10.0)
    step = controller.step(Pose(1.0, 1.25, math.pi / 2.0), now=0.2)
    assert step.distance_remaining == pytest.approx(0.25)


def test_translation_heading_correction_has_its_own_safe_limit() -> None:
    controller = MotionController(
        controller_config(translation_heading_w_max=0.25)
    )
    start = Pose(1.0, 1.0, 0.0)
    controller.start_translate(start, 0.5, now=0.0, timeout=10.0)

    step = controller.step(Pose(1.0, 1.0, 0.5), now=0.01)

    assert step.command.linear > 0.0
    assert step.command.angular == pytest.approx(-0.25)


def test_stall_is_reported_within_configured_window() -> None:
    config = controller_config(stall_window=0.6, min_linear_progress=0.005)
    controller = MotionController(config)
    start = Pose(1.0, 1.0, 0.0)
    controller.start_translate(start, 0.5, now=10.0, timeout=10.0)
    assert controller.step(start, now=10.59).state == StepState.RUNNING
    assert controller.step(start, now=10.61).state == StepState.BLOCKED


def test_total_timeout_does_not_restart_per_phase() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, math.pi)
    target = Pose(2.0, 1.0, 0.0)
    controller.start_goto(start, target, now=20.0, timeout=1.0)
    assert controller.step(start, now=21.01).state == StepState.TIMEOUT


def test_goto_transitions_from_initial_rotation_to_translation() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, 0.0)
    target = Pose(2.0, 1.0, math.pi / 2.0)
    controller.start_goto(start, target, now=0.0, timeout=15.0)
    step = controller.step(start, now=0.01)
    assert step.phase == Phase.TRANSLATE
    assert step.command.linear > 0.0


def test_conservative_field_bounds_account_for_footprint() -> None:
    assert is_pose_within_field(Pose(0.2, 0.2, 0.0), 3.0, 2.0, 0.15)
    assert not is_pose_within_field(Pose(0.1, 0.2, 0.0), 3.0, 2.0, 0.15)
    assert not is_pose_within_field(
        Pose(math.nan, 0.2, 0.0),
        3.0,
        2.0,
        0.15,
    )


def test_cancel_estop_and_stale_odometry_terminate_motion() -> None:
    assert evaluate_motion_safety(False, False, False, 0.1, 0.25) == SafetyStop.NONE
    assert (
        evaluate_motion_safety(True, False, False, 0.1, 0.25)
        == SafetyStop.CANCELED
    )
    assert (
        evaluate_motion_safety(False, True, False, 0.1, 0.25)
        == SafetyStop.ESTOPPED
    )
    assert (
        evaluate_motion_safety(False, False, True, 0.1, 0.25)
        == SafetyStop.ESTOPPED
    )
    assert (
        evaluate_motion_safety(False, False, False, 0.251, 0.25)
        == SafetyStop.ODOM_STALE
    )
