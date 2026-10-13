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

from galileo_config.geometry import is_pose_within_field, normalize_angle, Pose
from galileo_hal_sim.controller import (
    ControllerConfig,
    MotionController,
    Phase,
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
        'linear_accel_max': 0.8,
        'angular_accel_max': 4.0,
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


def test_negative_translation_commands_reverse_without_turning() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, 0.2)
    controller.start_translate(start, -0.5, now=0.0)
    step = controller.step(start, now=0.01)
    assert step.state == StepState.RUNNING
    assert step.phase == Phase.TRANSLATE
    assert step.command.linear < 0.0
    assert step.command.angular == pytest.approx(0.0)
    assert step.distance_remaining < 0.0


def test_translation_progress_is_projected_on_initial_heading() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, math.pi / 2.0)
    controller.start_translate(start, 0.5, now=0.0)
    step = controller.step(Pose(1.0, 1.25, math.pi / 2.0), now=0.2)
    assert step.distance_remaining == pytest.approx(0.25)


def test_translation_heading_correction_has_its_own_safe_limit() -> None:
    controller = MotionController(
        controller_config(translation_heading_w_max=0.25)
    )
    start = Pose(1.0, 1.0, 0.0)
    controller.start_translate(start, 0.5, now=0.0)

    step = controller.step(Pose(1.0, 1.0, 0.5), now=0.1)

    assert step.command.linear > 0.0
    assert step.command.angular == pytest.approx(-0.25)


def test_stall_is_reported_within_configured_window() -> None:
    config = controller_config(stall_window=0.6, min_linear_progress=0.005)
    controller = MotionController(config)
    start = Pose(1.0, 1.0, 0.0)
    controller.start_translate(start, 0.5, now=10.0)
    assert controller.step(start, now=10.59).state == StepState.RUNNING
    blocked = controller.step(start, now=10.61)
    assert blocked.state == StepState.BLOCKED
    assert blocked.command.linear == blocked.command.angular == 0.0


def test_goto_transitions_from_initial_rotation_to_translation() -> None:
    controller = MotionController(controller_config())
    start = Pose(1.0, 1.0, 0.0)
    target = Pose(2.0, 1.0, math.pi / 2.0)
    controller.start_goto(start, target, now=0.0)
    step = controller.step(start, now=0.01)
    assert step.phase == Phase.TRANSLATE
    assert step.command.linear > 0.0


def test_direct_leg_reaches_goal_with_a_continuous_bounded_command() -> None:
    """The reported route travels through its old midpoint without braking."""
    config = controller_config()
    controller = MotionController(config)
    pose = Pose(0.25, 1.0, 0.0)
    target = Pose(1.2, 0.6, 0.0)
    controller.start_goto(pose, target, now=0.0)
    previous = (0.0, 0.0)
    translating = []
    passed_midpoint = False

    for tick in range(1, 1001):
        now = tick * 0.02
        step = controller.step(pose, now)
        if step.state == StepState.SUCCEEDED:
            break
        assert step.state == StepState.RUNNING
        assert abs(step.command.linear - previous[0]) <= (
            config.linear_accel_max * 0.02 + 1e-9
        )
        assert abs(step.command.angular - previous[1]) <= (
            config.angular_accel_max * 0.02 + 1e-9
        )
        previous = (step.command.linear, step.command.angular)
        if step.phase == Phase.TRANSLATE:
            translating.append(step.command.linear)
            if pose.x >= 0.725:
                passed_midpoint = True
                assert step.command.linear > 0.0
        pose = Pose(
            pose.x + step.command.linear * math.cos(pose.theta) * 0.02,
            pose.y + step.command.linear * math.sin(pose.theta) * 0.02,
            normalize_angle(pose.theta + step.command.angular * 0.02),
        )
    else:
        pytest.fail('direct goal did not converge within 20 seconds')

    assert passed_midpoint and translating
    assert all(speed > 0.0 for speed in translating)
    assert math.hypot(target.x - pose.x, target.y - pose.y) <= config.dist_tolerance
    assert abs(normalize_angle(target.theta - pose.theta)) <= config.angle_tolerance


def _run(controller: MotionController, pose: Pose, ticks: int) -> tuple:
    """Integrate a unicycle with the commands at 50 Hz until the motion ends."""
    for tick in range(1, ticks + 1):
        step = controller.step(pose, tick * 0.02)
        if step.state != StepState.RUNNING:
            return step, pose
        pose = Pose(
            pose.x + step.command.linear * math.cos(pose.theta) * 0.02,
            pose.y + step.command.linear * math.sin(pose.theta) * 0.02,
            normalize_angle(pose.theta + step.command.angular * 0.02),
        )
    pytest.fail('the motion did not end')


def test_a_motion_within_its_tolerance_does_not_move() -> None:
    config = controller_config()
    controller = MotionController(config)
    start = Pose(1.0, 1.0, 0.0)
    controller.start_rotate(start, config.angle_tolerance / 2.0, now=0.0)
    assert controller.step(start, now=0.02).state == StepState.SUCCEEDED
    controller.start_translate(start, config.dist_tolerance / 2.0, now=0.0)
    assert controller.step(start, now=0.02).state == StepState.SUCCEEDED


def test_motions_stop_on_their_target_not_at_the_tolerance() -> None:
    """Braking towards the edge of the tolerance left every motion 15 mm short (ADR-052)."""
    controller = MotionController(controller_config())
    controller.start_translate(Pose(0.5, 1.0, 0.0), 0.5, now=0.0)
    step, pose = _run(controller, Pose(0.5, 1.0, 0.0), 500)
    assert step.state == StepState.SUCCEEDED
    assert pose.x == pytest.approx(1.0, abs=0.001)

    controller.start_rotate(Pose(0.5, 1.0, 0.0), 1.0, now=0.0)
    step, pose = _run(controller, Pose(0.5, 1.0, 0.0), 500)
    assert step.state == StepState.SUCCEEDED
    assert pose.theta == pytest.approx(1.0, abs=0.002)

    target = Pose(0.8, 1.3, -1.0)
    controller.start_goto(Pose(0.25, 1.0, 0.0), target, now=0.0)
    step, pose = _run(controller, Pose(0.25, 1.0, 0.0), 1000)
    assert step.state == StepState.SUCCEEDED
    assert math.hypot(target.x - pose.x, target.y - pose.y) <= 0.002
    assert normalize_angle(pose.theta - target.theta) == pytest.approx(0.0, abs=0.002)


def test_passing_the_target_within_the_tolerance_is_an_arrival() -> None:
    config = controller_config()
    controller = MotionController(config)
    controller.start_rotate(Pose(1.0, 1.0, 0.0), 0.5, now=0.0)
    assert controller.step(Pose(1.0, 1.0, 0.0), now=0.02).state == StepState.RUNNING
    passed = Pose(1.0, 1.0, 0.5 + config.angle_tolerance / 2.0)
    assert controller.step(passed, now=0.04).state == StepState.SUCCEEDED


def test_a_stall_within_the_tolerance_is_an_arrival() -> None:
    config = controller_config()
    controller = MotionController(config)
    controller.start_translate(Pose(0.0, 1.0, 0.0), 0.5, now=0.0)
    assert controller.step(Pose(0.0, 1.0, 0.0), now=0.02).state == StepState.RUNNING
    near = Pose(0.5 - config.dist_tolerance / 2.0, 1.0, 0.0)
    for tick in range(2, 50):
        step = controller.step(near, now=tick * 0.02)
        if step.state != StepState.RUNNING:
            break
    assert step.state == StepState.SUCCEEDED


def test_conservative_field_bounds_account_for_footprint() -> None:
    assert is_pose_within_field(Pose(0.2, 0.2, 0.0), 3.0, 2.0, 0.15)
    assert not is_pose_within_field(Pose(0.1, 0.2, 0.0), 3.0, 2.0, 0.15)
    assert not is_pose_within_field(
        Pose(math.nan, 0.2, 0.0),
        3.0,
        2.0,
        0.15,
    )
