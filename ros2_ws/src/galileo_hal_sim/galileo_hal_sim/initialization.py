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

"""Pure pose-declaration logic: an operator states where the robot stands."""

from __future__ import annotations

import math
from typing import Optional, Tuple

from galileo_config.geometry import compose_pose, inverse_pose, is_pose_within_field, Pose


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


def declared_map_from_odom(pose: Pose, odom_from_base: Pose) -> Pose:
    """Return the table correction that makes the current estimate ``pose``."""
    # Like a wall contact, a declaration lands entirely in map -> odom, so the
    # continuous odom -> base_footprint estimate is never rewritten (ADR-012).
    return compose_pose(pose, inverse_pose(odom_from_base))
