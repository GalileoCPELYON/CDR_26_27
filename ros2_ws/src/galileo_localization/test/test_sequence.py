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

"""Tests for the pure start-sequence logic."""

from dataclasses import replace
import math
from typing import Optional

from galileo_config.geometry import compose_pose, inverse_pose, Pose
from galileo_config.walls import Wall
from galileo_localization.sequence import (
    ConsistencyConfig,
    contact_inconsistency,
    Envelope,
    restored_estimate,
    validate_consistency_config,
)
import pytest

CONFIG = ConsistencyConfig(
    placement_position_bound=0.03,
    placement_heading_bound=0.05,
    position_margin=0.02,
    heading_margin=0.02,
    heading_agreement=0.05,
)


def _contact(
    wall: Wall, believed: Pose, corrected: Pose, envelope: float, heading: float,
    heading_fixed: bool,
) -> Optional[str]:
    """Judge a correction from ``believed`` to ``corrected`` at one odometry pose."""
    local = Pose(0.3, -0.1, 0.4)
    return contact_inconsistency(
        wall,
        Envelope(compose_pose(believed, inverse_pose(local)), envelope, envelope, heading),
        compose_pose(corrected, inverse_pose(local)),
        local,
        heading_fixed,
        CONFIG,
    )


def test_a_correction_inside_the_published_envelope_is_believed() -> None:
    assert _contact(
        Wall.SOUTH, Pose(0.38, 0.16, -1.53), Pose(0.38, 0.125, -math.pi / 2.0),
        envelope=0.05, heading=0.06, heading_fixed=False,
    ) is None


def test_an_early_stall_beyond_the_envelope_is_rejected() -> None:
    # A PAMI 12 cm before the wall: the HAL window accepts it, the sequence
    # knows the robot could not have been that far off.
    problem = _contact(
        Wall.SOUTH, Pose(0.38, 0.245, -math.pi / 2.0), Pose(0.38, 0.125, -math.pi / 2.0),
        envelope=0.05, heading=0.06, heading_fixed=False,
    )
    assert problem is not None and 'SOUTH' in problem


def test_the_second_edge_may_only_correct_drift_in_heading() -> None:
    believed = Pose(0.20, 1.0, math.pi + 0.08)
    corrected = Pose(0.125, 1.0, math.pi)
    assert _contact(
        Wall.WEST, believed, corrected, envelope=0.1, heading=0.2, heading_fixed=False,
    ) is None
    problem = _contact(
        Wall.WEST, believed, corrected, envelope=0.1, heading=0.2, heading_fixed=True,
    )
    assert problem is not None and 'rad' in problem


def test_the_normal_axis_follows_the_contacted_edge() -> None:
    # A west contact judges x only: a large y difference is not its business.
    assert _contact(
        Wall.WEST, Pose(0.14, 1.0, math.pi), Pose(0.125, 1.0, math.pi),
        envelope=0.01, heading=0.05, heading_fixed=True,
    ) is None


def test_tolerances_must_be_positive() -> None:
    validate_consistency_config(CONFIG)
    with pytest.raises(ValueError, match='heading_agreement'):
        validate_consistency_config(replace(CONFIG, heading_agreement=0.0))
    with pytest.raises(ValueError, match='position_margin'):
        validate_consistency_config(replace(CONFIG, position_margin=math.nan))


def test_a_rejected_contact_is_undone_without_gaining_confidence() -> None:
    before = Envelope(Pose(0.02, -0.01, 0.01), 0.03, 0.04, 0.05)
    odom = Pose(1.2, 0.3, 1.5)
    # The HAL shifted the table estimate by 0.12 m in y on a false contact.
    after_map_from_odom = Pose(0.02, 0.11, 0.01)
    after_pose = compose_pose(after_map_from_odom, odom)
    pose, bounds = restored_estimate(before, after_map_from_odom, after_pose, (0.05, 0.02, 0.05))
    expected = compose_pose(before.map_from_odom, odom)
    assert (pose.x, pose.y, pose.theta) == pytest.approx((expected.x, expected.y, expected.theta))
    assert bounds == (0.05, 0.04, 0.05)
