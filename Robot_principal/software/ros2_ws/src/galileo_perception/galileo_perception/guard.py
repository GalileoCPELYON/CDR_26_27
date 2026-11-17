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

"""Whether the way the robot is going is clear (ADR-038)."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from typing import Sequence

from galileo_config.body import Footprint, MotionLimits
from galileo_perception.scene import Point


@dataclass(frozen=True)
class Body:
    """The chassis, from the robot reference point on the wheel axis."""

    # Distance to the front face, and to the rear face.
    front: float
    rear: float
    half_width: float
    # Radius of the circle the chassis sweeps when it turns in place.
    radius: float


def body_of(footprint: Footprint) -> Body:
    """Return the body a footprint gives the guard: a held stack is its front (ADR-047)."""
    return Body(footprint.front, footprint.rear, footprint.half_width, footprint.radius)


@dataclass(frozen=True)
class Guard:
    """How much room the robot keeps in front of what it drives toward."""

    # Kept clear ahead even at the slowest speed.
    base_distance: float
    # From a return hitting the obstacle to the drive being told to stop:
    # the age of the scan, the permit's journey and one HAL period.
    reaction_time: float
    # Braking the drive is assumed to achieve, below what it really does.
    deceleration: float
    # Added on each side of the chassis to the corridor it drives through.
    lateral_margin: float
    # Below these speeds the base is not driving, or not turning.
    moving_speed: float
    turning_speed: float
    # Added to the swept circle while turning in place.
    turning_margin: float
    # How far an opponent's body may reach beyond what the scan sees of it:
    # at mast height, only the mast, while the body spreads around it below.
    opponent_reach: float = 0.0

    def braking_within(self, limits: MotionLimits) -> 'Guard':
        """Return this guard for a drive that brakes no harder than ``limits`` (ADR-047)."""
        # Carrying, the drive brakes gently not to shed its stones: it takes
        # longer to stop, so the robot must stop further from an opponent.
        return replace(self, deceleration=min(self.deceleration, limits.linear_acceleration))

    def stopping_distance(self, speed: float) -> float:
        """Return the room needed ahead of the face moving at ``speed``."""
        return (
            self.base_distance + speed * self.reaction_time
            + speed * speed / (2.0 * self.deceleration)
        )


def at_rest(linear: float, angular: float, guard: Guard) -> bool:
    """Return whether the base is neither driving nor turning."""
    return abs(linear) < guard.moving_speed and abs(angular) < guard.turning_speed


def hazard(
    points: Sequence[Point], linear: float, angular: float, body: Body, guard: Guard,
) -> str:
    """
    Return why the current motion must stop, or an empty string.

    ``points`` are in the robot frame at the current instant. A robot at
    rest is never stopped: it is only when it drives toward something that
    the permission is withheld, so it may always move away.
    """
    speed = abs(linear)
    if speed >= guard.moving_speed:
        forward = linear > 0.0
        face = body.front if forward else body.rear
        reach = face + guard.stopping_distance(speed) + guard.opponent_reach
        corridor = body.half_width + guard.lateral_margin + guard.opponent_reach
        nearest = min(
            (x if forward else -x for x, y in points
             if 0.0 < (x if forward else -x) <= reach and abs(y) <= corridor),
            default=None,
        )
        if nearest is not None:
            where = 'ahead' if forward else 'behind'
            gap = max(0.0, nearest - face - guard.opponent_reach)
            return f'obstacle {gap:.2f} m {where} at {speed:.2f} m/s'
        return ''
    if abs(angular) >= guard.turning_speed:
        swept = body.radius + guard.turning_margin + guard.opponent_reach
        nearest_turn = min((math.hypot(x, y) for x, y in points), default=math.inf)
        if nearest_turn <= swept:
            return f'obstacle {nearest_turn:.2f} m away, within the turning circle'
    return ''
