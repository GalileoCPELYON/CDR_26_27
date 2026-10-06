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

"""Pure start-sequence logic: what to do, and whether a contact is believable."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from galileo_config.geometry import compose_pose, inverse_pose, normalize_angle, Pose
from galileo_config.walls import Wall


@dataclass(frozen=True)
class StartPlan:
    """One colour's start sequence, already mirrored by galileo_config."""

    placement: Pose
    stages: Tuple[Tuple[Wall, Pose], ...]
    start: Pose


@dataclass(frozen=True)
class ConsistencyConfig:
    """Tolerances deciding whether a HAL-accepted contact is believable."""

    # Envelope the operator vouches for when placing the robot by hand.
    placement_position_bound: float
    placement_heading_bound: float
    # Settling of the chassis against the edge, on top of the published envelope.
    position_margin: float
    heading_margin: float
    # Heading correction still allowed once a previous contact fixed the heading.
    heading_agreement: float


@dataclass(frozen=True)
class Envelope:
    """Published table estimate just before a contact correction."""

    map_from_odom: Pose
    bound_x: float
    bound_y: float
    bound_theta: float


def validate_consistency_config(config: ConsistencyConfig) -> None:
    """Reject tolerances that could not tell a wall from anything else."""
    invalid = [
        name for name, value in vars(config).items()
        if not math.isfinite(value) or value <= 0.0
    ]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(sorted(invalid))}")


def contact_inconsistency(
    wall: Wall,
    before: Envelope,
    after_map_from_odom: Pose,
    odom_from_base: Pose,
    heading_already_fixed: bool,
    config: ConsistencyConfig,
) -> Optional[str]:
    """Return why a HAL-accepted contact contradicts the sequence, or None."""
    # The HAL accepts any plausible stall inside its own window. The sequence
    # knows more: it declared the placement envelope and watched it grow, and
    # once a first edge fixed the heading only drift may remain. A correction
    # larger than that is a stall on something else, such as a PAMI or a
    # stone, and trusting it would move the robot off the table in its head.
    believed = compose_pose(before.map_from_odom, odom_from_base)
    corrected = compose_pose(after_map_from_odom, odom_from_base)
    if wall in (Wall.WEST, Wall.EAST):
        shift, bound = abs(corrected.x - believed.x), before.bound_x
    else:
        shift, bound = abs(corrected.y - believed.y), before.bound_y
    turn = abs(normalize_angle(corrected.theta - believed.theta))
    if shift > bound + config.position_margin:
        return (
            f'{wall.name} contact moved the estimate by {shift:.3f} m, beyond '
            f'its {bound:.3f} m envelope'
        )
    heading_limit = (
        config.heading_agreement if heading_already_fixed
        else before.bound_theta + config.heading_margin
    )
    if turn > heading_limit:
        return (
            f'{wall.name} contact turned the estimate by {turn:.3f} rad, beyond '
            f'{heading_limit:.3f} rad'
        )
    return None


def restored_estimate(
    before: Envelope, after_map_from_odom: Pose, after_pose: Pose,
    after_bounds: Tuple[float, float, float],
) -> Tuple[Pose, Tuple[float, float, float]]:
    """
    Return the estimate to declare again once a contact was judged wrong.

    The robot kept moving on its continuous odometry since the correction:
    it is placed where the correction it replaced would put it now. The
    envelope is never narrower than either side of the rejected contact, so
    undoing it can only lose confidence, never gain some (ADR-032).
    """
    believed = compose_pose(
        before.map_from_odom, odom_from_base(after_map_from_odom, after_pose),
    )
    bounds = (
        max(before.bound_x, after_bounds[0]),
        max(before.bound_y, after_bounds[1]),
        max(before.bound_theta, after_bounds[2]),
    )
    return believed, bounds


def odom_from_base(map_from_odom: Pose, pose: Pose) -> Pose:
    """Recover the continuous local estimate from one coherent table snapshot."""
    return compose_pose(inverse_pose(map_from_odom), pose)
