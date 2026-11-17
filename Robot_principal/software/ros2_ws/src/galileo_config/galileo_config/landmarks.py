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

"""
Quarry stacks as landmarks for the gripper's ToF sensors (ADR-066).

The referees lay the stacks precisely: the face of one the robot drives
straight at tells where the robot stands across that face, one table axis,
never along it nor its heading. A face counts only square to a table axis,
square to the robot's heading within a window, and wide enough around the
robot's axis, where the sensors look.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from galileo_config.field_map import Rectangle
from galileo_config.geometry import Pose
from galileo_config.walls import ContactAxis

# A stack's yaw within this of a quarter turn is square to the table.
SQUARE = 1e-6


@dataclass(frozen=True)
class StackFace:
    """The face of a stack straight ahead of the robot."""

    axis: ContactAxis
    # Of the face, across it.
    coordinate: float
    # +1 when the robot drives towards +axis to meet it, -1 otherwise.
    direction: float
    # From the robot's reference point to the face, along the axis.
    distance: float


def stack_face_ahead(
    pose: Pose, stacks: Sequence[Rectangle], heading_window: float, reach: float,
    margin: float,
) -> Optional[StackFace]:
    """
    Return the nearest stack face the robot drives straight at, or None.

    The robot heads along a table axis within ``heading_window``; the face is
    square to it, ahead within ``reach``, and spans the robot's axis with
    ``margin`` to spare either side.
    """
    quarter = round(pose.theta / (math.pi / 2.0))
    if abs(pose.theta - quarter * math.pi / 2.0) > heading_window:
        return None
    axis = ContactAxis.X if quarter % 2 == 0 else ContactAxis.Y
    direction = 1.0 if quarter % 4 in (0, 1) else -1.0
    across = pose.x if axis is ContactAxis.X else pose.y
    along = pose.y if axis is ContactAxis.X else pose.x
    found: Optional[StackFace] = None
    for stack in stacks:
        turns = stack.yaw / (math.pi / 2.0)
        if abs(turns - round(turns)) > SQUARE:
            continue
        # Extent along the table axes, whichever way the stack lies.
        size_x, size_y = (stack.size if round(turns) % 2 == 0
                          else (stack.size[1], stack.size[0]))
        half_across, half_along = ((size_x / 2.0, size_y / 2.0) if axis is ContactAxis.X
                                   else (size_y / 2.0, size_x / 2.0))
        centre_across, centre_along = ((stack.center[0], stack.center[1])
                                       if axis is ContactAxis.X
                                       else (stack.center[1], stack.center[0]))
        if abs(along - centre_along) > half_along - margin:
            continue
        face = centre_across - direction * half_across
        distance = (face - across) * direction
        if 0.0 < distance <= reach and (found is None or distance < found.distance):
            found = StackFace(axis, face, direction, distance)
    return found
