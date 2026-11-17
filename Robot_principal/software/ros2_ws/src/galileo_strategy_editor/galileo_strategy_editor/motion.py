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

"""Time the robot needs to move: the optimistic model the timeline uses."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import lru_cache
import math
from pathlib import Path
from typing import List, Mapping, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
from galileo_config.body import MotionLimits, Pace
from galileo_config.configuration import ProjectConfig
from galileo_config.docking import choose_wall, DockingTable
from galileo_config.field_map import Rectangle
from galileo_config.geometry import normalize_angle, Pose
from galileo_config.routes import NoRoute, plan_route
import yaml  # type: ignore[import-untyped]


def passing_margin() -> float:
    """Read the margin navigation adds to the robot's half-width along a leg."""
    path = Path(get_package_share_directory('galileo_navigation'), 'config', 'navigation.yaml')
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    return float(document['/**/navigation']['ros__parameters']['route']['passing_margin'])


@dataclass(frozen=True)
class Roads:
    """The stones navigation drives around, as they stand before play (ADR-041)."""

    obstacles: Tuple[Rectangle, ...]
    turning: float
    passing: float
    length: float
    width: float
    # The edges a recalibration may dock, and the band it sweeps (ADR-055).
    docking: Optional[DockingTable] = field(default=None, compare=False)
    half_width: float = 0.0

    @classmethod
    def of(cls, config: ProjectConfig, carrying: bool = False) -> 'Roads':
        """Take the stones, clearances and table navigation starts a match with."""
        # Turning sweeps the footprint's circle, driving its band, a held
        # stack included (ADR-047): what navigation reads on robot/load.
        footprint = config.loaded_footprint if carrying else config.robot.empty_footprint
        return cls(config.field.game_map.stone_groups, footprint.radius,
                   min(footprint.half_width + passing_margin(), footprint.radius),
                   config.field.length_x, config.field.width_y,
                   config.field.docking_table(config.robot.dock_offset),
                   footprint.half_width)

    def waypoints(self, start: Pose, target: Pose) -> List[Pose]:
        """Return the waypoints navigation would drive from ``start`` to ``target``."""
        return list(_waypoints(self, start, target))

    def nearest_dock(self, start: Pose) -> Optional[Pose]:
        """
        Return where navigation would dock the nearest edge from, among these stones.

        None when no edge can be docked, or when nothing is known of the
        edges. The envelope is taken as nil: an optimistic estimate.
        """
        if self.docking is None:
            return None
        try:
            return choose_wall(self.docking, start, self.obstacles, self.turning,
                               self.passing, self.half_width, (0.0, 0.0)).approach
        except NoRoute:
            return None


# Every repaint and every timeline estimate asks again for the same legs.
@lru_cache(maxsize=1024)
def _waypoints(roads: Roads, start: Pose, target: Pose) -> Tuple[Pose, ...]:
    try:
        return tuple(plan_route(
            start, target, roads.obstacles, roads.turning, roads.passing, roads.length,
            roads.width))
    except NoRoute:
        # Navigation would refuse the leg; the editor already reports the
        # place, so the straight line stands in for it.
        return (target,)


@dataclass(frozen=True)
class Motion:
    """Speed limits the timing estimate assumes, and the stones routes go around."""

    v_max: float
    w_max: float
    linear_accel: float
    angular_accel: float
    roads: Optional[Roads] = None
    # How the robot drives while a pump may hold a stone, and those pumps
    # (ADR-047); none without a gripper.
    carrying: Optional['Motion'] = None
    pumps: Tuple[str, ...] = ()
    # The paces of robot.yaml a motion may ask for (ADR-062).
    paces: Mapping[str, Pace] = field(default_factory=dict)

    def on(self, config: ProjectConfig) -> 'Motion':
        """Return this drive among the stones of ``config``, slower and wider carrying."""
        paces = dict(config.robot.paces)
        empty = replace(self, roads=Roads.of(config), paces=paces)
        gripper = config.robot.gripper
        if gripper is None:
            return empty
        caps = self.limits.capped(gripper.carrying)
        carrying = Motion(*caps.values, roads=Roads.of(config, carrying=True), paces=paces)
        # A row's group stands for its circuits (ADR-068).
        return replace(empty, carrying=carrying, pumps=(*gripper.vacuums, *gripper.groups))

    @property
    def limits(self) -> MotionLimits:
        """Return the four caps this drive assumes."""
        return MotionLimits(self.v_max, self.w_max, self.linear_accel, self.angular_accel)

    def paced(self, pace: str) -> 'Motion':
        """Return this drive at ``pace``, unchanged without one or for an unknown one."""
        if pace not in self.paces:
            return self
        caps = self.paces[pace].limits(self.limits)
        return replace(self, v_max=caps.linear_speed, w_max=caps.angular_speed,
                       linear_accel=caps.linear_acceleration,
                       angular_accel=caps.angular_acceleration)

    def under(self, actuators: Mapping[str, float]) -> 'Motion':
        """Return how the robot drives with its actuators where they are."""
        if self.carrying is not None and any(
                actuators.get(name, 0.0) > 0.0 for name in self.pumps):
            return self.carrying
        return self


def ramp(distance: float, speed: float, accel: float) -> float:
    """Seconds to cover ``distance`` from rest to rest, trapezoidal profile."""
    distance = abs(distance)
    ramp_length = speed * speed / accel
    if distance >= ramp_length:
        return distance / speed + speed / accel
    return 2.0 * math.sqrt(distance / accel)


def leg_duration(start: Pose, target: Pose, motion: Motion) -> float:
    """Drive the route navigation plans: each waypoint is one GoToPose."""
    if motion.roads is None:
        return _go_to_pose(start, target, motion)
    total, here = 0.0, start
    for waypoint in motion.roads.waypoints(start, target):
        total, here = total + _go_to_pose(here, waypoint, motion), waypoint
    return total


def _go_to_pose(start: Pose, target: Pose, motion: Motion) -> float:
    """Turn to face, drive straight, turn to the final heading (ADR-004)."""
    distance = math.hypot(target.x - start.x, target.y - start.y)
    if distance < 1e-6:
        return ramp(normalize_angle(target.theta - start.theta),
                    motion.w_max, motion.angular_accel)
    heading = math.atan2(target.y - start.y, target.x - start.x)
    return (
        ramp(normalize_angle(heading - start.theta), motion.w_max, motion.angular_accel)
        + ramp(distance, motion.v_max, motion.linear_accel)
        + ramp(normalize_angle(target.theta - heading), motion.w_max, motion.angular_accel)
    )
