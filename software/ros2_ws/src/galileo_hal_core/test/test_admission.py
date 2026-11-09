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

"""Pure admission rules: declarations, turning clearance and motion targets."""

import math

from galileo_config.body import convex_hull, Footprint, rectangle
from galileo_config.geometry import Pose
from galileo_hal_core.admission import (
    declaration_error,
    first_rotation,
    goto_has_clearance,
    rotation_has_clearance,
    translation_target,
)
from galileo_hal_core.supervision import (
    evaluate_motion_safety,
    SafetyStop,
    Terminal,
    terminal_state,
)
from galileo_interfaces.msg import MotionOutcome
import pytest

LENGTH = 3.0
WIDTH = 2.0


def test_a_hand_placed_robot_against_the_edge_is_accepted() -> None:
    """The reference point, not the turning circle, must be on the table."""
    assert declaration_error(Pose(0.125, 0.86, 0.0), (0.02, 0.02, 0.05), LENGTH, WIDTH) is None


@pytest.mark.parametrize('pose', [
    Pose(-0.01, 1.0, 0.0),
    Pose(1.0, 2.5, 0.0),
    Pose(math.nan, 1.0, 0.0),
    Pose(1.0, 1.0, math.inf),
])
def test_a_pose_off_the_table_is_rejected(pose: Pose) -> None:
    assert declaration_error(pose, (0.0, 0.0, 0.0), LENGTH, WIDTH) is not None


@pytest.mark.parametrize('bounds', [(-0.01, 0.0, 0.0), (0.0, math.nan, 0.0), (0.0, 0.0, math.inf)])
def test_unusable_error_bounds_are_rejected(bounds: tuple) -> None:
    assert declaration_error(Pose(1.0, 1.0, 0.0), bounds, LENGTH, WIDTH) is not None


CHASSIS = Footprint(rectangle(0.12, 0.12, 0.15))
LOADED = Footprint(convex_hull(CHASSIS.vertices + rectangle(0.245, -0.135, 0.16)))


def test_a_meaningful_rotation_must_keep_what_it_sweeps_on_the_table() -> None:
    field = (LENGTH, WIDTH)
    assert not rotation_has_clearance(Pose(0.1, 1.0, 0.0), 0.5, 0.02, field, CHASSIS)
    assert rotation_has_clearance(Pose(0.1, 1.0, 0.0), 0.01, 0.02, field, CHASSIS)
    assert rotation_has_clearance(Pose(1.0, 1.0, 0.0), 0.5, 0.02, field, CHASSIS)


def test_a_loaded_goto_may_end_near_an_edge_through_a_short_final_turn() -> None:
    """ADR-047: from the north, nearly facing south, the stack never meets the west edge."""
    field, tolerances = (LENGTH, WIDTH), (0.015, 0.02)
    wall = Pose(0.24, 0.63, -math.pi / 2.0)
    assert goto_has_clearance(Pose(0.32, 1.08, -1.75), wall, tolerances, field, LOADED)
    # From the east, the last turn swings the stack through due west.
    assert not goto_has_clearance(Pose(0.75, 0.36, 2.6), wall, tolerances, field, LOADED)
    # The robot alone turns there from anywhere.
    assert goto_has_clearance(Pose(0.75, 0.36, 2.6), wall, tolerances, field, CHASSIS)


def test_goto_turns_toward_the_target_then_only_to_its_heading() -> None:
    pose = Pose(1.0, 1.0, 0.0)
    assert first_rotation(pose, Pose(1.0, 2.0, 0.3), 0.015) == pytest.approx(math.pi / 2.0)
    # Already there: the only rotation left is the final one.
    assert first_rotation(pose, Pose(1.01, 1.0, 0.3), 0.015) == pytest.approx(0.3)


def test_a_translation_ends_along_the_current_heading() -> None:
    end = translation_target(Pose(1.0, 1.0, math.pi / 2.0), -0.2)
    assert (end.x, end.y, end.theta) == pytest.approx((1.0, 0.8, math.pi / 2.0))


def test_cancel_estop_and_stale_odometry_terminate_motion_in_that_order() -> None:
    assert evaluate_motion_safety(False, False, False, 0.1, 0.25) is SafetyStop.NONE
    assert evaluate_motion_safety(True, True, False, 0.3, 0.25) is SafetyStop.CANCELED
    assert evaluate_motion_safety(False, True, False, 0.3, 0.25) is SafetyStop.ESTOPPED
    assert evaluate_motion_safety(False, False, True, 0.1, 0.25) is SafetyStop.ESTOPPED
    assert evaluate_motion_safety(False, False, False, 0.251, 0.25) is SafetyStop.ODOM_STALE


def test_the_ros_status_never_contradicts_the_outcome() -> None:
    """ADR-023: only a success code may end a goal succeeded."""
    assert terminal_state(MotionOutcome.SUCCEEDED) is Terminal.SUCCEEDED
    assert terminal_state(MotionOutcome.CONTACT_INFERRED) is Terminal.SUCCEEDED
    assert terminal_state(MotionOutcome.CONTACT_CONFIRMED) is Terminal.SUCCEEDED
    assert terminal_state(MotionOutcome.CANCELED) is Terminal.CANCELED
    for code in (MotionOutcome.UNKNOWN, MotionOutcome.BLOCKED, MotionOutcome.ESTOPPED,
                 MotionOutcome.CONTACT_UNCONFIRMED, MotionOutcome.NO_CONTACT):
        assert terminal_state(code) is Terminal.ABORTED, code
