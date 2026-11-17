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

"""Domain geometry of a flush wall contact, shared by every HAL backend."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math

from galileo_config.geometry import Pose


class Wall(IntEnum):
    """Table edge a recalibration may square against."""

    # The values are the wire constants of Recalibrate.action; test_walls.py
    # pins them so the two definitions cannot drift apart.
    NORTH = 0
    SOUTH = 1
    EAST = 2
    WEST = 3

    def mirrored(self) -> 'Wall':
        """Return the same edge seen from the mirrored starting colour."""
        return _MIRRORED_WALLS[self]


_MIRRORED_WALLS = {
    Wall.NORTH: Wall.NORTH,
    Wall.SOUTH: Wall.SOUTH,
    Wall.EAST: Wall.WEST,
    Wall.WEST: Wall.EAST,
}


class ContactAxis(IntEnum):
    """Table axis a wall contact constrains."""

    X = 0
    Y = 1


@dataclass(frozen=True)
class WallContact:
    """The two degrees of freedom a flush rear-face contact pins down."""

    # A wall tells the robot where it is *across* the wall and which way it
    # faces. It says nothing about where it stands *along* the wall, so no
    # consumer may treat this as a full pose fix. The robot docks with its
    # rear face (ADR-065): ``heading`` is its heading in contact, its back to
    # the wall, and it backs towards the wall along ``push``.
    axis: ContactAxis
    coordinate: float
    heading: float

    @property
    def push(self) -> float:
        """Return the direction the robot travels towards the wall, rear first."""
        return math.atan2(-math.sin(self.heading), -math.cos(self.heading))

    def measured(self, pose: Pose) -> float:
        """Return the component of ``pose`` the contact constrains."""
        return pose.x if self.axis is ContactAxis.X else pose.y

    def corrected(self, pose: Pose) -> Pose:
        """Apply the contact to ``pose``, keeping the tangential estimate."""
        if self.axis is ContactAxis.X:
            return Pose(self.coordinate, pose.y, self.heading)
        return Pose(pose.x, self.coordinate, self.heading)

    def remaining_approach(self, pose: Pose) -> float:
        """Return the travel, backwards, ``pose`` still owes before touching."""
        # Zero once the estimate already sits at or beyond the contact: a robot
        # that believes it has arrived must push, not move away.
        direction = (
            math.cos(self.push)
            if self.axis is ContactAxis.X
            else math.sin(self.push)
        )
        return max(0.0, (self.coordinate - self.measured(pose)) * direction)


def wall_contact(
    length_x: float,
    width_y: float,
    wall: Wall,
    dock_offset: float,
) -> WallContact:
    """Return the pose constraint a flush rear-face contact on ``wall`` produces."""
    # dock_offset is the distance from the robot reference point to its rear
    # face (ADR-065), so the returned coordinate is where the robot *centre*
    # ends up, not where the wall is. The table interior is exactly
    # [0, length_x] x [0, width_y]; the Gazebo borders sit outside it so this
    # single definition holds in simulation as it will on the real table.
    if not math.isfinite(dock_offset) or dock_offset <= 0.0:
        raise ValueError('dock_offset must be finite and positive')
    if wall is Wall.WEST:
        return WallContact(ContactAxis.X, dock_offset, 0.0)
    if wall is Wall.EAST:
        return WallContact(ContactAxis.X, length_x - dock_offset, math.pi)
    if wall is Wall.SOUTH:
        return WallContact(ContactAxis.Y, dock_offset, math.pi / 2.0)
    if wall is Wall.NORTH:
        return WallContact(ContactAxis.Y, width_y - dock_offset, -math.pi / 2.0)
    raise ValueError(f'unknown wall: {wall!r}')
