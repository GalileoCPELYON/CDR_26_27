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

"""Pure hand-placement logic: where an operator's hand puts the robot."""

from __future__ import annotations

from dataclasses import replace
import math
import random

from galileo_config.geometry import normalize_angle, Pose


def hand_placement(
    nominal: Pose, position_bound: float, heading_bound: float, draw: random.Random,
) -> Pose:
    """Draw a placement uniformly inside the envelope the sequence declares."""
    # The very envelope the start sequence vouches for: the simulation never
    # exercises a placement the sequence does not claim to handle.
    return replace(
        nominal,
        x=nominal.x + draw.uniform(-position_bound, position_bound),
        y=nominal.y + draw.uniform(-position_bound, position_bound),
        theta=normalize_angle(nominal.theta + draw.uniform(-heading_bound, heading_bound)),
    )


def set_pose_request(model: str, pose: Pose) -> str:
    """Return the gz.msgs.Pose text request that teleports ``model`` to ``pose``."""
    # Every quaternion component is written out: an omitted one defaults to
    # zero in protobuf, and an all-zero quaternion is not a rotation.
    return (
        f'name: "{model}" '
        f'position: {{x: {pose.x:.6f} y: {pose.y:.6f} z: 0.0}} '
        f'orientation: {{x: 0.0 y: 0.0 z: {math.sin(pose.theta / 2.0):.9f} '
        f'w: {math.cos(pose.theta / 2.0):.9f}}}'
    )
