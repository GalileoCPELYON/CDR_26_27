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

"""Pure admission rules of the contract: which requests the HAL may accept."""

from __future__ import annotations

import math
from typing import Optional, Tuple

from galileo_config.body import Footprint
from galileo_config.geometry import is_pose_within_field, normalize_angle, Pose


def rotation_has_clearance(
    pose: Pose,
    angle: float,
    angle_tolerance: float,
    field: Tuple[float, float],
    footprint: Footprint,
) -> bool:
    """Require what a meaningful rotation really sweeps to stay on the table (ADR-047)."""
    if abs(normalize_angle(angle)) <= angle_tolerance:
        return True
    return footprint.turn_fits(pose, normalize_angle(angle), field[0], field[1])


def goto_has_clearance(
    pose: Pose,
    target: Pose,
    tolerances: Tuple[float, float],
    field: Tuple[float, float],
    footprint: Footprint,
) -> bool:
    """
    Require the three phases of a GoToPose to stay on the table.

    The turn toward the target, the drive (a convex footprint moved straight
    across a convex table: both ends suffice), and the final turn at the
    target from the heading it arrives with.
    """
    distance_tolerance, angle_tolerance = tolerances
    first = first_rotation(pose, target, distance_tolerance)
    if not rotation_has_clearance(pose, first, angle_tolerance, field, footprint):
        return False
    arrival = Pose(target.x, target.y, normalize_angle(pose.theta + first))
    return footprint.turn_fits(arrival, 0.0, field[0], field[1]) and rotation_has_clearance(
        arrival, normalize_angle(target.theta - arrival.theta), angle_tolerance, field,
        footprint)


def first_rotation(pose: Pose, target: Pose, distance_tolerance: float) -> float:
    """Return the rotation a GoToPose starts with from ``pose``."""
    distance = math.hypot(target.x - pose.x, target.y - pose.y)
    heading = (
        target.theta if distance <= distance_tolerance
        else math.atan2(target.y - pose.y, target.x - pose.x)
    )
    return normalize_angle(heading - pose.theta)


def translation_target(pose: Pose, distance: float) -> Pose:
    """Return where a Translate of ``distance`` ends, heading unchanged."""
    return Pose(
        pose.x + distance * math.cos(pose.theta),
        pose.y + distance * math.sin(pose.theta),
        pose.theta,
    )


def declaration_error(
    pose: Pose,
    bounds: Tuple[float, float, float],
    field_length: float,
    field_width: float,
) -> Optional[str]:
    """Return why a declared pose is unusable, or None when it is acceptable."""
    # A hand-placed robot legitimately stands closer to an edge than its
    # turning radius, so only the reference point must be on the table. Motion
    # admission keeps enforcing clearance before the first rotation.
    if not is_pose_within_field(pose, field_length, field_width, 0.0):
        return 'declared pose must be finite and on the table'
    if not all(math.isfinite(bound) and bound >= 0.0 for bound in bounds):
        return 'declared error bounds must be finite and non-negative'
    return None
