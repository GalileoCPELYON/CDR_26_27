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

from dataclasses import dataclass, replace
import math
import random
from typing import Sequence, Tuple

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


@dataclass(frozen=True)
class StonePlacement:
    """Where the world document first stood one stone: its SDF ``<pose>``."""

    name: str
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


def parse_stones(text: str) -> Tuple[StonePlacement, ...]:
    """Read one ``name x y z roll pitch yaw`` placement per line: stones, or the Graal's."""
    stones = []
    for line in text.splitlines():
        if not line.strip():
            continue
        name, *values = line.split()
        if len(values) != 6:
            raise ValueError(f'stone placement needs a name and six numbers: {line!r}')
        numbers = [float(value) for value in values]
        if not all(math.isfinite(number) for number in numbers):
            raise ValueError(f'stone placement must be finite: {line!r}')
        stones.append(StonePlacement(name, *numbers))
    if len({stone.name for stone in stones}) != len(stones):
        raise ValueError('stone names must be unique')
    return tuple(stones)


def _pose_fields(
    name: str, position: Tuple[float, float, float], rpy: Tuple[float, float, float],
) -> str:
    # Every quaternion component is written out: an omitted one defaults to
    # zero in protobuf, and an all-zero quaternion is not a rotation.
    cr, sr = math.cos(rpy[0] / 2.0), math.sin(rpy[0] / 2.0)
    cp, sp = math.cos(rpy[1] / 2.0), math.sin(rpy[1] / 2.0)
    cy, sy = math.cos(rpy[2] / 2.0), math.sin(rpy[2] / 2.0)
    return (
        f'name: "{name}" '
        f'position: {{x: {position[0]:.6f} y: {position[1]:.6f} z: {position[2]:.6f}}} '
        f'orientation: {{x: {sr * cp * cy - cr * sp * sy:.9f} '
        f'y: {cr * sp * cy + sr * cp * sy:.9f} '
        f'z: {cr * cp * sy - sr * sp * cy:.9f} '
        f'w: {cr * cp * cy + sr * sp * sy:.9f}}}'
    )


def set_pose_request(model: str, pose: Pose) -> str:
    """Return the gz.msgs.Pose text request that teleports ``model`` to ``pose``."""
    return _pose_fields(model, (pose.x, pose.y, 0.0), (0.0, 0.0, pose.theta))


def placement_request(placement: StonePlacement) -> str:
    """Return the gz.msgs.Pose text request that stands a model back at ``placement``."""
    return _pose_fields(placement.name, (placement.x, placement.y, placement.z),
                        (placement.roll, placement.pitch, placement.yaw))


def set_pose_vector_request(
    model: str, pose: Pose, stones: Sequence[StonePlacement],
) -> str:
    """Return the gz.msgs.Pose_V text request that resets the table in one step."""
    # One request, so one simulation step: the stones stand back at their
    # initial places in the very step the robot lands in its corner.
    entries = [set_pose_request(model, pose)] + [placement_request(stone) for stone in stones]
    return ' '.join(f'pose: {{{entry}}}' for entry in entries)


def create_request(sdf: str) -> str:
    """Return the gz.msgs.EntityFactory text request that adds ``sdf`` to the world."""
    escaped = sdf.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n')
    return f'sdf: "{escaped}" allow_renaming: false'
