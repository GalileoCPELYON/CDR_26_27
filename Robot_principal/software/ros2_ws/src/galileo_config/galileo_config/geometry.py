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

"""Planar primitives shared by every layer; one definition, no ROS dependency."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any


@dataclass(frozen=True)
class Pose:
    """Planar pose expressed in metres and radians."""

    x: float
    y: float
    theta: float


def normalize_angle(angle: float) -> float:
    """Return ``angle`` normalized to ``[-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def reflect_pose(pose: Pose, length: float) -> Pose:
    """Reflect a pose about the middle of the table's x axis."""
    return Pose(length - pose.x, pose.y, normalize_angle(math.pi - pose.theta))


def yaw_from_quaternion(quaternion: Any) -> float:
    """Return the planar heading carried by any ROS quaternion message."""
    sine = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cosine = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(sine, cosine)


def compose_pose(parent_from_child: Pose, child_from_object: Pose) -> Pose:
    """Compose two planar transforms."""
    cosine = math.cos(parent_from_child.theta)
    sine = math.sin(parent_from_child.theta)
    return Pose(
        x=parent_from_child.x
        + cosine * child_from_object.x
        - sine * child_from_object.y,
        y=parent_from_child.y
        + sine * child_from_object.x
        + cosine * child_from_object.y,
        theta=normalize_angle(parent_from_child.theta + child_from_object.theta),
    )


def inverse_pose(transform: Pose) -> Pose:
    """Invert a planar transform."""
    cosine = math.cos(transform.theta)
    sine = math.sin(transform.theta)
    return Pose(
        x=-cosine * transform.x - sine * transform.y,
        y=sine * transform.x - cosine * transform.y,
        theta=normalize_angle(-transform.theta),
    )


def is_finite_pose(pose: Pose) -> bool:
    """Return whether every pose component is finite."""
    return all(math.isfinite(value) for value in (pose.x, pose.y, pose.theta))


def is_pose_within_field(
    pose: Pose,
    field_length: float,
    field_width: float,
    footprint_radius: float,
) -> bool:
    """Check conservative robot-centre bounds against the rectangular field."""
    if not is_finite_pose(pose):
        return False
    return (
        footprint_radius <= pose.x <= field_length - footprint_radius
        and footprint_radius <= pose.y <= field_width - footprint_radius
    )
