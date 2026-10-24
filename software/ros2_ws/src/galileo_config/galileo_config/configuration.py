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

"""Load and validate the authoritative field and mechanical configuration."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import json
import math
import os
from types import MappingProxyType
from typing import Any, Callable, Dict, Iterator, List, Mapping, Tuple

from galileo_config.body import convex_hull, Footprint, MotionLimits, rectangle
from galileo_config.docking import DockingTable
from galileo_config.field_map import (
    Circle,
    FieldMap,
    load_field_map,
    point_distance,
    Rectangle,
    STONE_HOLDERS,
)
from galileo_config.geometry import is_pose_within_field, Pose, reflect_pose
from galileo_config.walls import (
    ContactAxis,
    Wall,
    wall_contact as _wall_contact,
    WallContact,
)
from jsonschema import Draft7Validator
import yaml  # type: ignore[import-untyped]


# In points.<side>.wall, a place that names no edge to recalibrate against;
# galileo_strategy reads the same value (ADR-032).
NO_WALL = -1
# Roles stones are put on: a place serving one is reached carrying (ADR-047).
PUT_ROLES = ('tower', 'wall')


def _shape_value(shape: Any, key: str) -> float:
    """Flatten a zone shape into the columns of game_parameters, 0 where unused."""
    if isinstance(shape, Circle):
        return {'x': shape.center[0], 'y': shape.center[1], 'radius': shape.radius}.get(key, 0.0)
    return {'x': shape.center[0], 'y': shape.center[1], 'yaw': shape.yaw,
            'length': shape.size[0], 'width': shape.size[1]}.get(key, 0.0)


@dataclass(frozen=True)
class Zone:
    """Axis-aligned table rectangle whose bounds belong to it."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def contains(self, x: float, y: float) -> bool:
        """Return whether a table point lies inside the zone."""
        return self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max


@dataclass(frozen=True)
class FieldConfig:
    """Table geometry and canonical yellow starting data."""

    length_x: float
    width_y: float
    border_height_z: float
    yellow_start: Pose
    yellow_start_zone: Zone
    # Nominal hand placement near the table corner, then the ordered
    # (edge, staging pose) contacts of the start sequence, for yellow.
    yellow_placement: Pose
    yellow_calibration: Tuple[Tuple[Wall, Pose], ...]
    docking: Mapping[str, Tuple[float, float]]
    # Seconds the robot plays after the start cord is pulled.
    match_duration: float
    game_map: FieldMap

    @property
    def symmetry_axis_x(self) -> float:
        """Return the centre line implied by the rectangular table length."""
        return self.length_x / 2.0

    def start_pose(self, side: str) -> Pose:
        """Return the configured pose or its generated table-symmetry mirror."""
        if _is_yellow(side):
            return self.yellow_start
        return self.mirror(self.yellow_start)

    def start_zone(self, side: str) -> Zone:
        """Return the configured start zone or its generated mirror."""
        zone = self.yellow_start_zone
        if _is_yellow(side):
            return zone
        return Zone(
            2.0 * self.symmetry_axis_x - zone.x_max,
            2.0 * self.symmetry_axis_x - zone.x_min,
            zone.y_min,
            zone.y_max,
        )

    def corner_placement(self, side: str) -> Pose:
        """Return where the operator places the robot before the start sequence."""
        if _is_yellow(side):
            return self.yellow_placement
        return self.mirror(self.yellow_placement)

    def calibration_stages(self, side: str) -> Tuple[Tuple[Wall, Pose], ...]:
        """Return the start-sequence contacts, mirrored for blue."""
        if _is_yellow(side):
            return self.yellow_calibration
        return tuple(
            (wall.mirrored(), self.mirror(staging))
            for wall, staging in self.yellow_calibration
        )

    def mirror(self, pose: Pose) -> Pose:
        """Reflect a table pose about the field symmetry axis."""
        return reflect_pose(pose, 2.0 * self.symmetry_axis_x)

    def wall_contact(self, wall: Wall, bumper_offset: float) -> WallContact:
        """Return the pose constraint a flush contact on ``wall`` produces."""
        return _wall_contact(self.length_x, self.width_y, wall, bumper_offset)

    def docking_table(self, bumper_offset: float) -> DockingTable:
        """Return the edges and their docking spans, for a robot of ``bumper_offset``."""
        return DockingTable(self.length_x, self.width_y, bumper_offset, MappingProxyType({
            Wall[name.upper()]: span for name, span in self.docking.items()}))


@dataclass(frozen=True)
class ActuatorConfig:
    """One actuator: its range, its named positions and how it reports (ADR-033)."""

    # True when the board measures the position (closed loop); false when only
    # the command is known (open loop).
    feedback: bool
    minimum: float
    maximum: float
    # Travel speed in the actuator's unit per second: the time a move takes.
    speed: float
    # Closed loop only: how close the measure must come to count as reached.
    tolerance: float
    initial: str
    positions: Mapping[str, float]

    def travel_time(self, start: float, end: float) -> float:
        """Return how long a move from ``start`` to ``end`` takes."""
        return abs(end - start) / self.speed


@dataclass(frozen=True)
class GripperRow:
    """Two suction cups side by side on one vacuum circuit."""

    # Cup centres above the table with the lift down.
    z: float
    # The actuator running its pump and vent valve.
    vacuum: str


@dataclass(frozen=True)
class GripperConfig:
    """
    The front plate on its lift, with rows of suction cups (theme E.1).

    The plate is the front slab of the footprint: its face is the contact
    face, with the cup lips flush on it. Its width is the footprint's.
    """

    depth_x: float
    # Plate bottom above the table with the lift down, and plate height.
    bottom_z: float
    height_z: float
    cup_spacing: float
    cup_diameter: float
    # How far ahead of the face a cup still seals.
    cup_reach: float
    # The actuator raising the plate, in metres above its lowest position.
    lift: str
    rows: Tuple[GripperRow, ...]
    # Caps on the base while a row holds, or may hold, a stone (ADR-047).
    carrying: MotionLimits

    @property
    def vacuums(self) -> Tuple[str, ...]:
        """Return the pump actuators: one of them on means a stone may be held."""
        return tuple(row.vacuum for row in self.rows)


@dataclass(frozen=True)
class GrailArmConfig:
    """
    The rear arm that sets the Graal on the roof (ADR-060).

    A parallelogram keeps its fork level: the fork turns about ``pivot`` the
    short way from ``take``, under the Graal's collar behind the robot, to
    ``roof``. Points are (x from base_link, z above the table).
    """

    pivot: Tuple[float, float]
    take: Tuple[float, float]
    roof: Tuple[float, float]
    # What the arm sweeps across, |y| <= half_width, and either side of its path.
    half_width: float
    half_thickness: float

    @property
    def length(self) -> float:
        """Return the distance from the pivot to the fork."""
        return math.dist(self.pivot, self.take)

    @property
    def angles(self) -> Tuple[float, float]:
        """Return the fork's angle about the pivot at take, then at roof the short way."""
        start = math.atan2(self.take[1] - self.pivot[1], self.take[0] - self.pivot[0])
        end = math.atan2(self.roof[1] - self.pivot[1], self.roof[0] - self.pivot[0])
        return start, start + (end - start + math.pi) % (2.0 * math.pi) - math.pi

    def reaches(self, angle: float) -> bool:
        """Return whether the arm passes through ``angle`` on its way."""
        start, end = self.angles
        low, high = min(start, end), max(start, end)
        turns = math.ceil((low - angle) / (2.0 * math.pi))
        return angle + 2.0 * math.pi * turns <= high

    def height_range(self) -> Tuple[float, float]:
        """Return the lowest and highest the fork goes, its section included."""
        sines = [math.sin(angle) for angle in self.angles]
        sines += [s for angle, s in ((math.pi / 2.0, 1.0), (-math.pi / 2.0, -1.0))
                  if self.reaches(angle)]
        return (self.pivot[1] + self.length * min(sines) - self.half_thickness,
                self.pivot[1] + self.length * max(sines) + self.half_thickness)

    def distance(self, x: float, z: float) -> float:
        """Return how far a point of the x-z plane lies from the path of the arm."""
        dx, dz = x - self.pivot[0], z - self.pivot[1]
        if self.reaches(math.atan2(dz, dx)):
            return max(0.0, math.hypot(dx, dz) - self.length)
        nearest = math.inf
        for angle in self.angles:
            along = min(max(dx * math.cos(angle) + dz * math.sin(angle), 0.0), self.length)
            nearest = min(nearest, math.hypot(dx - along * math.cos(angle),
                                              dz - along * math.sin(angle)))
        return nearest


@dataclass(frozen=True)
class RobotConfig:
    """Mechanically meaningful robot geometry used by model and backends."""

    footprint: Mapping[str, float]
    drive: Mapping[str, float]
    odometry: Mapping[str, float]
    mass: Mapping[str, float]
    caster: Mapping[str, float]
    lidar: Mapping[str, float]
    # The motor board's motion and docking profiles, compiled into its
    # firmware (ADR-057).
    motion: Mapping[str, float] = MappingProxyType({})
    docking: Mapping[str, float] = MappingProxyType({})
    # Beacon support mast holding the LiDAR, and the emergency stop button.
    mast: Mapping[str, float] = MappingProxyType({})
    emergency_stop: Mapping[str, float] = MappingProxyType({})
    # Construction limits of the general rules, checked on load.
    rules: Mapping[str, float] = MappingProxyType({})
    actuators: Mapping[str, ActuatorConfig] = MappingProxyType({})
    gripper: GripperConfig | None = None
    grail_arm: GrailArmConfig | None = None

    @property
    def chassis_top(self) -> float:
        """Return the height of the chassis top above the table."""
        return self.footprint['ground_clearance'] + self.footprint['height_z']

    @property
    def scan_height(self) -> float:
        """Return the height of the LiDAR scan plane above the table."""
        return self.drive['wheel_radius'] + self.lidar['z']

    @property
    def centre_x(self) -> float:
        """Return where the footprint centre lies ahead of base_link."""
        return (self.bumper_offset - self.rear_reach) / 2.0

    @property
    def empty_footprint(self) -> Footprint:
        """Return the chassis alone, the gripper plate included; it holds the wheels."""
        return Footprint(rectangle(
            self.bumper_offset, self.rear_reach, 0.5 * self.footprint['width_y']))

    @property
    def footprint_radius(self) -> float:
        """Return the robot-centre clearance that holds for any heading, empty."""
        return self.empty_footprint.radius

    @property
    def bumper_offset(self) -> float:
        """Return the reference-point to front-face distance used on contact."""
        return self.footprint['front_contact_offset']

    @property
    def rear_reach(self) -> float:
        """Return the reference-point to rear-face distance."""
        return self.footprint['length_x'] - self.bumper_offset

    def footprint_corners(self, pose: Pose) -> List[Tuple[float, float]]:
        """Return the table coordinates of the rectangular chassis corners."""
        cosine = math.cos(pose.theta)
        sine = math.sin(pose.theta)
        half_width = self.footprint['width_y'] / 2.0
        return [
            (pose.x + cosine * along - sine * across,
             pose.y + sine * along + cosine * across)
            for along in (self.bumper_offset, -self.rear_reach)
            for across in (half_width, -half_width)
        ]


def _docking_problem(field: FieldConfig, robot: RobotConfig, pose: Pose, wall: Wall) -> str:
    """Return why ``wall`` cannot be docked from ``pose`` before the match, or nothing."""
    table = field.docking_table(robot.bumper_offset)
    if not table.within_span(wall, pose):
        return f'faces {wall.name} outside its docking span'
    if not table.corridor_clear(
            wall, pose, field.game_map.stone_groups, robot.empty_footprint.half_width):
        return f'docks {wall.name} through initial stones'
    return ''


@dataclass(frozen=True)
class ProjectConfig:
    """Validated aggregate of field and robot configuration."""

    field: FieldConfig
    robot: RobotConfig

    @property
    def loaded_footprint(self) -> Footprint:
        """
        Return the chassis with a whole stack held on the gripper plate (ADR-047).

        The stones lie across the plate as in a quarry: as deep as a stone is
        wide, as wide as it is long, centred, and up to ``cup_reach`` off the
        face, where a cup still holds.
        """
        empty = self.robot.empty_footprint
        gripper = self.robot.gripper
        if gripper is None:
            return empty
        length, width, _ = self.field.game_map.initial_objects[0].size
        face = self.robot.bumper_offset + gripper.cup_reach
        return Footprint(convex_hull(empty.vertices + rectangle(face + width, -face, length / 2)))

    def load_parameters(self) -> Dict[str, Any]:
        """
        Return what the HAL needs to tell what the robot carries (ADR-047).

        Both footprints as vertex columns in base_footprint, the caps while
        carrying, and the pumps whose command decides it. Without a gripper
        the robot never carries and the loaded footprint is the empty one.
        """
        values: Dict[str, Any] = {}
        for name, footprint in (('empty', self.robot.empty_footprint),
                                ('loaded', self.loaded_footprint)):
            values[f'footprint.{name}.x'] = [x for x, _ in footprint.vertices]
            values[f'footprint.{name}.y'] = [y for _, y in footprint.vertices]
        gripper = self.robot.gripper
        if gripper is not None:
            values['load.vacuums'] = list(gripper.vacuums)
            values.update({f'carrying.{name}': value for name, value in zip(
                ('linear_speed', 'angular_speed', 'linear_acceleration',
                 'angular_acceleration'), gripper.carrying.values)})
        return values

    def hal_parameters(self, start_side: str) -> Dict[str, Any]:
        """Return backend-neutral ROS parameters derived from domain config."""
        start = self.field.start_pose(start_side)
        return {
            **self.load_parameters(),
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            **self.docking_parameters(),
            'start_pose.x': start.x,
            'start_pose.y': start.y,
            'start_pose.theta': start.theta,
        }

    def docking_parameters(self) -> Dict[str, float]:
        """Return the contact face and the docking span of each edge, as ROS parameters."""
        return {
            'robot.bumper_offset': self.robot.bumper_offset,
            **{f'docking.{wall}.{bound}': span[index]
               for wall, span in self.field.docking.items()
               for index, bound in enumerate(('min', 'max'))},
        }

    def localization_parameters(self) -> Dict[str, Any]:
        """Return both colours' start sequences, already mirrored."""
        # The colour is chosen per goal, not at launch: the future match layer
        # reads it from the robot. Mirroring stays here, in the one place that
        # owns table symmetry.
        values: Dict[str, Any] = {
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            'robot.footprint_radius': self.robot.footprint_radius,
        }
        for side in ('yellow', 'blue'):
            stages = self.field.calibration_stages(side)
            for name, pose in (
                ('placement', self.field.corner_placement(side)),
                ('start', self.field.start_pose(side)),
            ):
                values.update({
                    f'{side}.{name}.x': pose.x,
                    f'{side}.{name}.y': pose.y,
                    f'{side}.{name}.theta': pose.theta,
                })
            values[f'{side}.stages.walls'] = [int(wall) for wall, _ in stages]
            values[f'{side}.stages.x'] = [staging.x for _, staging in stages]
            values[f'{side}.stages.y'] = [staging.y for _, staging in stages]
            values[f'{side}.stages.theta'] = [staging.theta for _, staging in stages]
        return values

    def navigation_parameters(self) -> Dict[str, float]:
        """Return the table bounds and docking spans navigation needs, and nothing else."""
        # Navigation validates targets against the same field the HAL does,
        # and chooses the edge a recalibration docks where the HAL will
        # admit it (ADR-055); it has no business knowing the starting pose or
        # the docking profile. The stones to drive around come from
        # game/state (ADR-042), what the robot occupies from robot/load (ADR-047).
        return {
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            **self.docking_parameters(),
        }

    def game_parameters(self) -> Dict[str, Any]:
        """
        Return every element of the map that can hold stones, as play starts.

        Quarries hold their initial stack, towers and walls nothing yet; both
        colours, absolute names and table shapes (ADR-042). galileo_game owns
        what becomes of them.
        """
        stacks = Counter(stone.group for stone in self.field.game_map.initial_objects)
        zones = [zone for zone in self.field.game_map.zones if zone.role in STONE_HOLDERS]
        values: Dict[str, Any] = {
            'elements.names': [zone.name for zone in zones],
            'elements.roles': [zone.role for zone in zones],
            'elements.stones': [stacks.get(zone.name, 0) for zone in zones],
            'elements.shapes': [
                'circle' if isinstance(zone.shape, Circle) else 'rectangle' for zone in zones],
        }
        for key in ('x', 'y', 'yaw', 'length', 'width', 'radius'):
            values[f'elements.{key}'] = [_shape_value(zone.shape, key) for zone in zones]
        return values

    def turning_radius(self, loaded: bool) -> float:
        """Return the circle the robot sweeps turning on the spot, carrying or not."""
        return (self.loaded_footprint if loaded else self.robot.empty_footprint).radius

    def place_problem(self, pose: Pose, loaded: bool) -> str:
        """
        Return what is wrong with a place, or nothing (ADR-041, ADR-047).

        Empty, the robot must be able to turn there whatever its heading.
        Where stones are put it arrives carrying them, and leaves empty: its
        loaded footprint must fit at the place's heading and keep the loaded
        turning circle off the stones, while the turn it makes there with the
        stack depends on the heading it arrives with, which navigation judges
        on the route (an approach nearly aligned with the place).
        """
        field, empty = self.field, self.robot.footprint_radius
        if not is_pose_within_field(pose, field.length_x, field.width_y, empty):
            return f'leaves no room to turn ({empty:.3f} m needed from the table edges)'
        if loaded and not self.loaded_footprint.turn_fits(
                pose, 0.0, field.length_x, field.width_y):
            return 'puts the carried stack over a table edge'
        radius = self.turning_radius(loaded)
        clearance = self.stone_clearance(pose)
        if clearance < radius:
            how = ' carrying stones' if loaded else ''
            return (f'turns into initial stones{how} '
                    f'({clearance:.3f} m from them, {radius:.3f} m needed)')
        return ''

    def stone_clearance(self, pose: Pose) -> float:
        """
        Return how far a pose stands from the initial stones.

        Below the footprint radius, turning there would sweep them: navigation
        refuses such a target (ADR-041), so themes may not name one.
        """
        return min((point_distance(group, (pose.x, pose.y))
                    for group in self.field.game_map.stone_groups), default=math.inf)

    def strategy_parameters(self, points_path: str) -> Dict[str, Any]:
        """
        Return a theme's named points for both colours, already mirrored.

        Trees name places, points files place them on the yellow side only:
        blue goes through the one mirror of the repository. ``start`` is the
        configured start pose and cannot be redefined by a theme. A place
        ``at`` a map element must exist in ``game_map`` and carry its name.
        """
        document = _load_and_validate(points_path, 'points.schema.json')
        yellow = {'start': self.field.start_pose('yellow')}
        # A place may name the edge to recalibrate against from it (ADR-032).
        walls: Dict[str, Wall] = {}
        anchors: Dict[str, str] = {}
        for name, entry in document['points'].items():
            if name in yellow:
                raise ValueError(f'{points_path}: point {name!r} is reserved')
            yellow[name] = _pose(entry, f'points.{name}')
            if 'wall' in entry:
                walls[name] = Wall[entry['wall'].upper()]
            # A place serving a map element is named after it: the map of the
            # rules stays the one source of element names (field-map.md).
            element = entry.get('at')
            if element is not None:
                if self.field.game_map.element(element, 'yellow') is None:
                    raise ValueError(
                        f'{points_path}: point {name!r} is at {element!r}, '
                        'which game_map does not name')
                if name != element and not name.startswith(element + '_'):
                    raise ValueError(
                        f'{points_path}: point {name!r} must be named after {element!r}')
                anchors[name] = element
        for name, pose in yellow.items():
            loaded = name in anchors and self._element_role(anchors[name]) in PUT_ROLES
            problem = self.place_problem(pose, loaded)
            if problem:
                raise ValueError(f'{points_path}: point {name!r} {problem}')
        for name, wall in walls.items():
            problem = _docking_problem(self.field, self.robot, yellow[name], wall)
            if problem:
                raise ValueError(f'{points_path}: point {name!r} {problem}')
        values: Dict[str, Any] = {'points.names': list(yellow)}
        for side in ('yellow', 'blue'):
            poses = [
                pose if side == 'yellow' else self.field.mirror(pose)
                for pose in yellow.values()
            ]
            values[f'points.{side}.x'] = [pose.x for pose in poses]
            values[f'points.{side}.y'] = [pose.y for pose in poses]
            values[f'points.{side}.theta'] = [pose.theta for pose in poses]
            # Recalibrate wall constants; NO_WALL where a place names none.
            values[f'points.{side}.wall'] = [
                NO_WALL if name not in walls
                else int(walls[name] if side == 'yellow' else walls[name].mirrored())
                for name in yellow
            ]
            # The element each place serves, by its name on that colour's table
            # (ADR-040), where game/move_stones takes or puts stones (ADR-042).
            values[f'points.{side}.at'] = [
                self._element_name(anchors[name], side) if name in anchors else ''
                for name in yellow
            ]
        values['points.at_role'] = [
            self._element_role(anchors[name]) if name in anchors else '' for name in yellow]
        return values

    def _element_name(self, element: str, side: str) -> str:
        zone = self.field.game_map.element(element, side)
        assert zone is not None, element
        return zone.name

    def _element_role(self, element: str) -> str:
        zone = self.field.game_map.element(element, 'yellow')
        assert zone is not None, element
        return zone.role

    def actuator_parameters(self) -> Dict[str, Any]:
        """
        Return the actuators for the HAL that moves them and the trees that name them.

        Empty without actuators: an empty list has no ROS parameter type, and
        every consumer declares the names with an empty default.
        """
        actuators = self.robot.actuators
        if not actuators:
            return {}
        values: Dict[str, Any] = {'actuators.names': list(actuators)}
        for name, actuator in actuators.items():
            prefix = f'actuators.{name}.'
            values.update({
                prefix + 'feedback': actuator.feedback,
                prefix + 'minimum': actuator.minimum,
                prefix + 'maximum': actuator.maximum,
                prefix + 'speed': actuator.speed,
                prefix + 'tolerance': actuator.tolerance,
                prefix + 'initial': actuator.initial,
                prefix + 'position_names': list(actuator.positions),
                prefix + 'position_values': list(actuator.positions.values()),
            })
        return values

    def perception_parameters(self) -> Dict[str, float]:
        """Return the table and where the LiDAR sits; the body comes from robot/load."""
        return {
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            'lidar.x': self.robot.lidar['x'],
            'lidar.y': self.robot.lidar['y'],
            'lidar.yaw': self.robot.lidar['yaw'],
        }

    def lidar_parameters(self) -> Dict[str, Any]:
        """Return the LiDAR mount and datasheet, for whatever stands in for it."""
        lidar = self.robot.lidar
        return {
            # Above the table: what stands taller is seen.
            'lidar.height': self.robot.scan_height,
            **{f'lidar.{name}': lidar[name] for name in (
                'x', 'y', 'yaw', 'range_min', 'range_max', 'scan_rate',
                'range_noise_stddev',
            )},
            'lidar.samples': int(lidar['samples']),
        }

    def match_parameters(self) -> Dict[str, float]:
        """Return the rules timing the match cycle enforces."""
        return {'match.duration': self.field.match_duration}

    def world_xacro_mappings(
        self, *, headless: bool = False, lidar: bool = False,
    ) -> Dict[str, str]:
        """Return the complete field-to-world Xacro mapping."""
        return {
            'field_length_x': str(self.field.length_x),
            'field_width_y': str(self.field.width_y),
            'field_border_height_z': str(self.field.border_height_z),
            'headless': str(headless).lower(),
            'lidar': str(lidar).lower(),
        }

    def robot_xacro_mappings(self) -> Dict[str, str]:
        """Return the complete mechanical-to-URDF Xacro mapping."""
        robot = self.robot
        values: Dict[str, Any] = {
            'base_x': robot.footprint['length_x'],
            'base_y': robot.footprint['width_y'],
            'base_z': robot.footprint['height_z'],
            'base_mass': robot.mass['base'],
            'ground_clearance': robot.footprint['ground_clearance'],
            'front_contact_offset': robot.bumper_offset,
            'wheel_radius': robot.drive['wheel_radius'],
            'wheel_width': robot.drive['wheel_width'],
            'wheel_separation': robot.drive['wheel_separation'],
            'wheel_mass': robot.mass['drive_wheel'],
            'caster_radius': robot.caster['radius'],
            'caster_front_x': robot.caster['front_x'],
            'caster_rear_x': robot.caster['rear_x'],
            'caster_rear_y': robot.caster['rear_y'],
            'caster_mass': robot.mass['caster'],
            'lidar_mass': robot.mass['lidar'],
            'lidar_x': robot.lidar['x'],
            'lidar_y': robot.lidar['y'],
            'lidar_z': robot.lidar['z'],
            'lidar_roll': robot.lidar['roll'],
            'lidar_pitch': robot.lidar['pitch'],
            'lidar_yaw': robot.lidar['yaw'],
            'lidar_visual_radius': robot.lidar['visual_radius'],
            'lidar_visual_length': robot.lidar['visual_length'],
            'lidar_range_min': robot.lidar['range_min'],
            'lidar_range_max': robot.lidar['range_max'],
            'lidar_samples': int(robot.lidar['samples']),
            'lidar_scan_rate': robot.lidar['scan_rate'],
            'lidar_range_noise_stddev': robot.lidar['range_noise_stddev'],
            'mast_x': robot.mast['x'],
            'mast_y': robot.mast['y'],
            'mast_side': robot.mast['side'],
            'mast_top_z': robot.mast['top_z'],
            'estop_x': robot.emergency_stop['x'],
            'estop_y': robot.emergency_stop['y'],
            'estop_diameter': robot.emergency_stop['diameter'],
            'estop_height': robot.emergency_stop['height'],
        }
        gripper = robot.gripper
        if gripper is not None:
            lift = robot.actuators[gripper.lift]
            values.update({
                'gripper_mass': robot.mass['gripper'],
                'gripper_depth_x': gripper.depth_x,
                'gripper_bottom_z': gripper.bottom_z,
                'gripper_height_z': gripper.height_z,
                'gripper_cup_spacing': gripper.cup_spacing,
                'gripper_cup_diameter': gripper.cup_diameter,
                'gripper_cup_reach': gripper.cup_reach,
                'gripper_lift': gripper.lift,
                'gripper_lift_min': lift.minimum,
                'gripper_lift_max': lift.maximum,
                'gripper_lift_speed': lift.speed,
                # Xacro reads both lists as Python literals.
                'gripper_rows_z': repr([row.z for row in gripper.rows]),
                'gripper_rows_vacuum': repr([row.vacuum for row in gripper.rows]),
            })
        return {name: str(value) for name, value in values.items()}


def _is_yellow(side: str) -> bool:
    normalized_side = side.lower()
    if normalized_side not in ('yellow', 'blue'):
        raise ValueError("start_side must be 'yellow' or 'blue'")
    return normalized_side == 'yellow'


def installed_config_paths() -> Tuple[str, str]:
    """Return installed authoritative field and robot configuration paths."""
    from ament_index_python.packages import get_package_share_directory

    share = get_package_share_directory('galileo_config')
    return (
        os.path.join(share, 'config', 'field.yaml'),
        os.path.join(share, 'config', 'robot.yaml'),
    )


def _load_and_validate(path: str, schema_name: str) -> Dict[str, Any]:
    if not os.path.isfile(path):
        raise ValueError(f'configuration file does not exist: {path}')
    from ament_index_python.packages import get_package_share_directory

    share = get_package_share_directory('galileo_config')
    schema_path = os.path.join(share, 'schema', schema_name)
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    with open(schema_path, encoding='utf-8') as stream:
        schema = json.load(stream)
    errors = sorted(
        Draft7Validator(schema).iter_errors(document),
        key=lambda error: list(error.absolute_path),
    )
    if errors:
        details = '; '.join(
            f"{'.'.join(str(item) for item in error.absolute_path) or '<root>'}: "
            f'{error.message}'
            for error in errors
        )
        raise ValueError(f'invalid {path}: {details}')
    return document


def load_project_config(field_path: str, robot_path: str) -> ProjectConfig:
    """Load, schema-check and cross-validate the complete configuration."""
    field_doc = _load_and_validate(field_path, 'field.schema.json')
    robot_doc = _load_and_validate(robot_path, 'robot.schema.json')
    field_values = field_doc['field']
    start_values = field_doc['start_pose']['yellow']
    zone_values = field_doc['start_zone']['yellow']
    calibration = field_doc['start_calibration']
    start_zone = Zone(*(
        _finite_float(value, f'start_zone.yellow.{axis}')
        for axis in ('x', 'y') for value in zone_values[axis]
    ))
    game_map = load_field_map(
        field_doc['game_map'],
        _finite_float(field_values['length_x'], 'field.length_x'),
        _finite_float(field_values['width_y'], 'field.width_y'),
        Rectangle(((start_zone.x_min + start_zone.x_max) / 2,
                   (start_zone.y_min + start_zone.y_max) / 2),
                  (start_zone.x_max - start_zone.x_min, start_zone.y_max - start_zone.y_min)),
    )
    field = FieldConfig(
        docking=MappingProxyType({
            name: (float(span[0]), float(span[1]))
            for name, span in field_doc['docking'].items()
        }),
        length_x=_finite_float(field_values['length_x'], 'field.length_x'),
        width_y=_finite_float(field_values['width_y'], 'field.width_y'),
        border_height_z=_finite_float(
            field_values['border_height_z'],
            'field.border_height_z',
        ),
        yellow_start=Pose(
            x=_finite_float(start_values['x'], 'start_pose.yellow.x'),
            y=_finite_float(start_values['y'], 'start_pose.yellow.y'),
            theta=_finite_float(start_values['theta'], 'start_pose.yellow.theta'),
        ),
        yellow_start_zone=start_zone,
        game_map=game_map,
        yellow_placement=_pose(calibration['placement'], 'start_calibration.placement'),
        yellow_calibration=tuple(
            (
                Wall[contact['wall'].upper()],
                _pose(contact['staging'], 'start_calibration.contacts.staging'),
            )
            for contact in calibration['contacts']
        ),
        match_duration=_finite_float(field_doc['match']['duration'], 'match.duration'),
    )
    robot_values = robot_doc['robot']
    robot = RobotConfig(
        footprint=_immutable_float_mapping(robot_values['footprint']),
        drive=_immutable_float_mapping(robot_values['drive']),
        odometry=_immutable_float_mapping(robot_values['odometry']),
        mass=_immutable_float_mapping(robot_values['mass']),
        caster=_immutable_float_mapping(robot_values['caster']),
        lidar=_immutable_float_mapping(robot_values['sensors']['lidar']),
        motion=_immutable_float_mapping(robot_values['motion']),
        docking=_immutable_float_mapping(robot_values['docking']),
        mast=_immutable_float_mapping(robot_values['mast']),
        emergency_stop=_immutable_float_mapping(robot_values['emergency_stop']),
        rules=_immutable_float_mapping(robot_doc['rules']),
        actuators=MappingProxyType({
            name: _actuator(name, values)
            for name, values in robot_values.get('actuators', {}).items()
        }),
        gripper=_gripper(robot_values['gripper']) if 'gripper' in robot_values else None,
        grail_arm=_grail_arm(robot_values['grail_arm']) if 'grail_arm' in robot_values else None,
    )
    _validate_cross_constraints(field, robot)
    return ProjectConfig(field=field, robot=robot)


def _validate_rules(robot: RobotConfig) -> None:
    """Refuse a robot the general rules would not homologate (F.3, F.4.c, F.6)."""
    rules, mast, stop = robot.rules, robot.mast, robot.emergency_stop
    length, width = robot.footprint['length_x'], robot.footprint['width_y']
    if 2.0 * (length + width) > rules['max_start_perimeter']:
        raise ValueError(f'start perimeter {2.0 * (length + width):.3f} m exceeds '
                         f'{rules["max_start_perimeter"]} m (rules F.3)')
    if robot.chassis_top > rules['max_height']:
        raise ValueError(f'chassis top {robot.chassis_top:.3f} m exceeds '
                         f'{rules["max_height"]} m (rules F.3)')

    def inside(x: float, y: float, half: float) -> bool:
        return (abs(y) + half <= width / 2.0 + 1e-9
                and -robot.rear_reach - 1e-9 <= x - half
                and x + half <= robot.bumper_offset + 1e-9)

    if stop['diameter'] < rules['min_emergency_stop_diameter']:
        raise ValueError('the emergency stop button is too small (rules F.4.c)')
    if robot.chassis_top + stop['height'] > rules['max_emergency_stop_height']:
        raise ValueError('the emergency stop button stands too high (rules F.3)')
    if not inside(stop['x'], stop['y'], stop['diameter'] / 2.0):
        raise ValueError('the emergency stop button must stand on the chassis top')
    if abs(mast['top_z'] - rules['beacon_support_height']) > rules['beacon_support_tolerance']:
        raise ValueError('the beacon support must stand at 430 +/- 5 mm (rules F.6)')
    if not rules['mast_min_width'] <= mast['side'] <= rules['mast_max_width']:
        raise ValueError('the mast section must lie between 70 and 100 mm (rules F.6)')
    if math.hypot(mast['x'] - robot.centre_x, mast['y']) > rules['mast_max_offset']:
        raise ValueError('the mast must stand within 100 mm of the robot centre (rules F.6)')
    if not inside(mast['x'], mast['y'], mast['side'] / 2.0):
        raise ValueError('the mast must stand on the chassis')
    reach = (stop['diameter'] + mast['side']) / 2.0
    if abs(stop['x'] - mast['x']) < reach and abs(stop['y'] - mast['y']) < reach:
        raise ValueError('the emergency stop button stands on the mast')
    lidar = robot.lidar
    if (max(abs(lidar['x'] - mast['x']), abs(lidar['y'] - mast['y'])) + lidar['visual_radius']
            > mast['side'] / 2.0):
        raise ValueError('the LiDAR must turn inside the mast section')
    if lidar['visual_length'] > rules['mast_max_opening']:
        raise ValueError('the mast opening for the LiDAR must stay under 20 mm (rules F.6)')
    if robot.scan_height + lidar['visual_length'] / 2.0 >= mast['top_z']:
        raise ValueError('the LiDAR slot must lie below the beacon support')


def _gripper(values: Mapping[str, Any]) -> GripperConfig:
    return GripperConfig(
        **{key: _finite_float(values[key], f'gripper.{key}') for key in (
            'depth_x', 'bottom_z', 'height_z', 'cup_spacing', 'cup_diameter', 'cup_reach')},
        lift=str(values['lift']),
        carrying=MotionLimits(*(
            _finite_float(values['carrying'][key], f'gripper.carrying.{key}') for key in (
                'linear_speed', 'angular_speed', 'linear_acceleration',
                'angular_acceleration'))),
        rows=tuple(
            GripperRow(_finite_float(row['z'], f'gripper.rows[{index}].z'), str(row['vacuum']))
            for index, row in enumerate(values['rows'])
        ),
    )


def _validate_gripper(field: FieldConfig, robot: RobotConfig) -> None:
    """
    Refuse a gripper that cannot serve a quarry stack or breaks the rules.

    Each row must face the middle band of one stone of a stack, both its cups
    on that stone; its pump is a 0/1 actuator, the lift a measured one
    starting from the plate's lowest position; the plate, and a stack it
    holds, raised to the top of its stroke stay under the rules' height (F.3).
    """
    gripper = robot.gripper
    if gripper is None:
        return
    radius = gripper.cup_diameter / 2.0
    width = robot.footprint['width_y']
    if gripper.depth_x >= robot.bumper_offset - robot.caster['front_x'] - robot.caster['radius']:
        raise ValueError('gripper: the plate slab reaches into the front caster')
    if gripper.cup_spacing / 2.0 + radius > width / 2.0:
        raise ValueError('gripper: the cups of a row must fit across the plate')
    if gripper.bottom_z >= field.border_height_z:
        raise ValueError('gripper: the plate, the front face, must overlap the table borders')
    lift = robot.actuators.get(gripper.lift)
    if lift is None:
        raise ValueError(f'gripper: lift {gripper.lift!r} is not an actuator')
    if not lift.feedback or lift.minimum != 0.0:
        raise ValueError('gripper: the lift must be measured and count from the plate lowest')
    plate_top = gripper.bottom_z + gripper.height_z + lift.maximum
    if plate_top > robot.rules['max_height']:
        raise ValueError(f'gripper: the raised plate top {plate_top:.3f} m exceeds '
                         f'{robot.rules["max_height"]} m (rules F.3)')
    stones = field.game_map.initial_objects
    if not stones:
        raise ValueError('gripper: the map has no stones to take')
    length, _, height = stones[0].size
    levels = 1 + max(stone.level for stone in stones)
    if len(gripper.rows) != levels:
        raise ValueError(f'gripper: {len(gripper.rows)} rows for stacks of {levels} stones')
    # Any lift command, a jog from the screen included, keeps a held stack
    # under the rules' height, within the lift's tolerance (ADR-060).
    stack_top = levels * height + lift.maximum + lift.tolerance
    if stack_top > robot.rules['max_height'] + 1e-9:
        raise ValueError(f'gripper: a stack raised to the top of the lift reaches '
                         f'{stack_top:.3f} m, over {robot.rules["max_height"]} m (rules F.3)')
    if gripper.cup_spacing + gripper.cup_diameter > length:
        raise ValueError('gripper: both cups of a row must fit on one stone')
    vacuums = [row.vacuum for row in gripper.rows]
    if len(set(vacuums)) != len(vacuums) or gripper.lift in vacuums:
        raise ValueError('gripper: every row needs its own vacuum circuit')
    for level, row in enumerate(gripper.rows):
        where = f'gripper.rows[{level}]'
        if not level * height + radius <= row.z <= (level + 1) * height - radius:
            raise ValueError(f'{where}: its cups must face stone {level + 1} of a stack')
        if not gripper.bottom_z + radius <= row.z <= gripper.bottom_z + gripper.height_z - radius:
            raise ValueError(f'{where}: its cups must lie on the plate')
        vacuum = robot.actuators.get(row.vacuum)
        if vacuum is None:
            raise ValueError(f'{where}: vacuum {row.vacuum!r} is not an actuator')
        if (vacuum.minimum, vacuum.maximum) != (0.0, 1.0):
            raise ValueError(f'{where}: vacuum {row.vacuum!r} must run from 0 (off) to 1 (on)')


def _actuator(name: str, values: Mapping[str, Any]) -> ActuatorConfig:
    where = f'actuators.{name}'
    actuator = ActuatorConfig(
        feedback=bool(values['feedback']),
        minimum=_finite_float(values['min'], f'{where}.min'),
        maximum=_finite_float(values['max'], f'{where}.max'),
        speed=_finite_float(values['speed'], f'{where}.speed'),
        tolerance=_finite_float(values.get('tolerance', 0.0), f'{where}.tolerance'),
        initial=str(values['initial']),
        positions=MappingProxyType({
            position: _finite_float(value, f'{where}.positions.{position}')
            for position, value in values['positions'].items()
        }),
    )
    if actuator.minimum >= actuator.maximum:
        raise ValueError(f'{where}: min must be below max')
    for position, value in actuator.positions.items():
        if not actuator.minimum <= value <= actuator.maximum:
            raise ValueError(f'{where}: position {position!r} lies outside [min, max]')
    if actuator.initial not in actuator.positions:
        raise ValueError(f'{where}: initial {actuator.initial!r} is not one of its positions')
    if actuator.feedback and actuator.tolerance >= actuator.maximum - actuator.minimum:
        raise ValueError(f'{where}: a tolerance as wide as the range verifies nothing')
    return actuator


def _immutable_float_mapping(values: Dict[str, Any]) -> Mapping[str, float]:
    return MappingProxyType({
        name: _finite_float(value, name)
        for name, value in values.items()
    })


def _pose(values: Mapping[str, Any], name: str) -> Pose:
    return Pose(*(_finite_float(values[axis], f'{name}.{axis}') for axis in ('x', 'y', 'theta')))


def _finite_float(value: Any, name: str) -> float:
    converted = float(value)
    if not math.isfinite(converted):
        raise ValueError(f'{name} must be finite')
    return converted


def _grail_arm(values: Mapping[str, Any]) -> GrailArmConfig:
    def point(name: str) -> Tuple[float, float]:
        return (_finite_float(values[name]['x'], f'grail_arm.{name}.x'),
                _finite_float(values[name]['z'], f'grail_arm.{name}.z'))

    return GrailArmConfig(
        pivot=point('pivot'), take=point('take'), roof=point('roof'),
        half_width=_finite_float(values['half_width'], 'grail_arm.half_width'),
        half_thickness=_finite_float(values['half_thickness'], 'grail_arm.half_thickness'),
    )


Clash = Callable[[GrailArmConfig], bool]


def _solids(robot: RobotConfig) -> Iterator[Tuple[str, Tuple[float, float], Clash]]:
    """
    Yield each modelled part, its extent across y and whether the arm sweeps it.

    In the x-z plane the casters and wheels are discs; the mast, the button
    and the plate are boxes, sampled every 2 mm, finer than any clearance
    worth keeping.
    """
    def disc(x: float, z: float, radius: float) -> Clash:
        return lambda arm: arm.distance(x, z) < radius + arm.half_thickness

    def box(x0: float, x1: float, z0: float, z1: float) -> Clash:
        def clash(arm: GrailArmConfig) -> bool:
            columns = max(2, math.ceil((x1 - x0) / 0.002) + 1)
            rows = max(2, math.ceil((z1 - z0) / 0.002) + 1)
            return any(
                arm.distance(x0 + (x1 - x0) * i / (columns - 1),
                             z0 + (z1 - z0) * j / (rows - 1)) < arm.half_thickness
                for i in range(columns) for j in range(rows))
        return clash

    caster, radius = robot.caster, robot.caster['radius']
    yield 'the front caster', (-radius, radius), disc(caster['front_x'], radius, radius)
    yield 'a rear caster', (caster['rear_y'] - radius, caster['rear_y'] + radius), disc(
        caster['rear_x'], radius, radius)
    wheel, half = robot.drive['wheel_radius'], robot.drive['wheel_separation'] / 2.0
    yield 'a drive wheel', (half - robot.drive['wheel_width'] / 2.0,
                            half + robot.drive['wheel_width'] / 2.0), disc(0.0, wheel, wheel)
    mast, stop, top = robot.mast, robot.emergency_stop, robot.chassis_top
    yield 'the mast', (mast['y'] - mast['side'] / 2.0, mast['y'] + mast['side'] / 2.0), box(
        mast['x'] - mast['side'] / 2.0, mast['x'] + mast['side'] / 2.0, top, mast['top_z'])
    yield 'the emergency stop', (stop['y'] - stop['diameter'] / 2.0,
                                 stop['y'] + stop['diameter'] / 2.0), box(
        stop['x'] - stop['diameter'] / 2.0, stop['x'] + stop['diameter'] / 2.0,
        top, top + stop['height'])
    gripper = robot.gripper
    if gripper is not None:
        lift = robot.actuators[gripper.lift]
        yield 'the gripper plate', (-robot.footprint['width_y'] / 2.0,
                                    robot.footprint['width_y'] / 2.0), box(
            robot.bumper_offset - gripper.depth_x, robot.bumper_offset, gripper.bottom_z,
            gripper.bottom_z + gripper.height_z + lift.maximum)


def _validate_grail_arm(robot: RobotConfig) -> None:
    """Refuse an arm that leaves the rules' height or sweeps through another part."""
    arm = robot.grail_arm
    if arm is None:
        return
    if abs(math.dist(arm.pivot, arm.roof) - arm.length) > 1e-3:
        raise ValueError('grail_arm: take and roof must lie at the same distance from the pivot')
    if arm.take[0] >= -robot.rear_reach:
        raise ValueError('grail_arm: take must reach behind the rear face')
    if not -robot.rear_reach < arm.roof[0] < robot.bumper_offset:
        raise ValueError('grail_arm: roof must lie over the robot')
    low, high = arm.height_range()
    if low < 0.0:
        raise ValueError(f'grail_arm: the arm goes {-low:.3f} m into the table')
    if high > robot.rules['max_height'] + 1e-9:
        raise ValueError(f'grail_arm: the arm rises to {high:.3f} m, over '
                         f'{robot.rules["max_height"]} m (rules F.3)')
    for name, (y0, y1), clashes in _solids(robot):
        # Parts come in mirrored pairs across: one beside the band, both are.
        if y1 > -arm.half_width and y0 < arm.half_width and clashes(arm):
            raise ValueError(f'grail_arm: {name} lies in what the arm sweeps')


def _validate_casters(robot: RobotConfig) -> None:
    """Refuse a caster outside the footprint or on a drive wheel."""
    caster, radius = robot.caster, robot.caster['radius']
    if caster['front_x'] + radius > robot.bumper_offset:
        raise ValueError('the front caster extends beyond the front face')
    if radius - caster['rear_x'] > robot.rear_reach:
        raise ValueError('a rear caster extends beyond the rear face')
    if caster['rear_y'] + radius > robot.footprint['width_y'] / 2.0:
        raise ValueError('a rear caster extends beyond the side face')
    wheel, half = robot.drive['wheel_radius'], robot.drive['wheel_separation'] / 2.0
    beside = abs(caster['rear_y'] - half) >= radius + robot.drive['wheel_width'] / 2.0
    if not beside and abs(caster['rear_x']) < radius + wheel:
        raise ValueError('a rear caster lies on a drive wheel')


def _validate_cross_constraints(field: FieldConfig, robot: RobotConfig) -> None:
    for wall, (lower, upper) in field.docking.items():
        extent = field.length_x if wall in ('north', 'south') else field.width_y
        if not all(math.isfinite(v) for v in (lower, upper)) or not 0 <= lower < upper <= extent:
            raise ValueError(f'invalid docking span for {wall}')
    rear_reach = robot.footprint['length_x'] - robot.bumper_offset
    if rear_reach <= 0.0:
        raise ValueError('front contact face must lie within the robot footprint')
    _validate_casters(robot)
    # The footprint is the chassis box: whatever turns with it must lie inside.
    wheels = Footprint(rectangle(
        robot.drive['wheel_radius'], robot.drive['wheel_radius'],
        0.5 * (robot.drive['wheel_separation'] + robot.drive['wheel_width'])))
    if not robot.empty_footprint.contains(wheels):
        raise ValueError('the drive wheels stick out of the footprint')
    if robot.footprint['ground_clearance'] >= field.border_height_z:
        raise ValueError('the contact face must overlap the table borders')
    if robot.drive['wheel_radius'] + robot.lidar['z'] <= field.border_height_z:
        raise ValueError(
            'the LiDAR must sit above the table borders so it only detects '
            'opponents, never the field walls'
        )
    if robot.scan_height <= robot.chassis_top:
        raise ValueError('the LiDAR scan plane must clear the chassis it sits on')
    _validate_rules(robot)
    _validate_gripper(field, robot)
    _validate_grail_arm(robot)
    if not robot.lidar['visual_radius'] < robot.lidar['range_min'] < robot.lidar['range_max']:
        raise ValueError(
            'LiDAR ranges must start beyond its own housing and end past their start'
        )
    for side in ('yellow', 'blue'):
        if not is_pose_within_field(
            field.start_pose(side),
            field.length_x,
            field.width_y,
            robot.footprint_radius,
        ):
            raise ValueError(f'{side} starting pose is outside robot-centre bounds')
    _validate_start_sequence(field, robot)


def _validate_start_sequence(field: FieldConfig, robot: RobotConfig) -> None:
    zone = field.yellow_start_zone
    if not (0.0 <= zone.x_min < zone.x_max <= field.length_x
            and 0.0 <= zone.y_min < zone.y_max <= field.width_y):
        raise ValueError('start zone must be a non-empty rectangle on the table')
    for side in ('yellow', 'blue'):
        # The rules check the vertical projection, so the whole chassis must
        # fit, not only its reference point.
        if not all(
            field.start_zone(side).contains(x, y)
            for x, y in robot.footprint_corners(field.start_pose(side))
        ):
            raise ValueError(f'{side} starting pose footprint leaves the start zone')
        # The first contact begins with a turn on the spot, so the nominal
        # placement needs the whole turning circle; the envelope around it is
        # checked by the sequence, which owns that tolerance.
        if not is_pose_within_field(
            field.corner_placement(side), field.length_x, field.width_y,
            robot.footprint_radius,
        ):
            raise ValueError(f'{side} corner placement has no turning clearance')
        for wall, staging in field.calibration_stages(side):
            if not is_pose_within_field(
                staging, field.length_x, field.width_y, robot.footprint_radius,
            ):
                raise ValueError(f'{side} {wall.name} staging pose has no turning clearance')
            problem = _docking_problem(field, robot, staging, wall)
            if problem:
                raise ValueError(f'{side} {wall.name} staging pose {problem}')
    axes = {
        field.wall_contact(wall, robot.bumper_offset).axis
        for wall, _ in field.yellow_calibration
    }
    if axes != {ContactAxis.X, ContactAxis.Y}:
        raise ValueError(
            'the start sequence needs two perpendicular edges: one contact never '
            'fixes the coordinate along its wall'
        )
