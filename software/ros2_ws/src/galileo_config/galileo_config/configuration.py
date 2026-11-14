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
from typing import Any, Dict, Iterator, List, Mapping, Tuple

from galileo_config.body import (
    convex_hull, Footprint, MotionLimits, Pace, PACE_CAPS, rectangle,
)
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
# The element a theme names for the Graal on its pallet (ADR-060): not in
# game_map, it stands at grail_pose with the size of robot.grail.
GRAIL = 'grail'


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
    # Where the operator stands the Graal before the match (theme E.2.b).
    yellow_grail: Pose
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

    def grail_pose(self, side: str) -> Pose:
        """Return where the Graal stands before the match, mirrored for blue."""
        if _is_yellow(side):
            return self.yellow_grail
        return self.mirror(self.yellow_grail)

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

    def wall_contact(self, wall: Wall, dock_offset: float) -> WallContact:
        """Return the pose constraint a flush rear-face contact on ``wall`` produces."""
        return _wall_contact(self.length_x, self.width_y, wall, dock_offset)

    def docking_table(self, dock_offset: float) -> DockingTable:
        """Return the edges and their docking spans, for a robot of ``dock_offset``."""
        return DockingTable(self.length_x, self.width_y, dock_offset, MappingProxyType({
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
    """Two suction cups side by side, each on its own vacuum circuit (ADR-068)."""

    # Cup centres above the table with the lift down.
    z: float
    # The actuator group moving both circuits as one.
    vacuum: str
    # The actuators running each cup's pump and vent valve, seen from behind.
    left: str
    right: str
    # Whether the row rides the lower plate and its drawer, else the lintel
    # head fixed on the lift (ADR-075).
    on_plate: bool

    @property
    def circuits(self) -> Tuple[str, str]:
        """Return the row's two circuit actuators, left first."""
        return (self.left, self.right)


@dataclass(frozen=True)
class GripperTof:
    """The ToF sensors of the gripper, one per row (ADR-066)."""

    # Behind the plate face, where a reading starts.
    recess: float
    # Bound on one reading's error on a stone.
    accuracy: float
    # Face-to-stack distance an approach stops at.
    stop_distance: float


@dataclass(frozen=True)
class GripperConfig:
    """
    The front plate on its lift, with rows of suction cups (theme E.1).

    The plate is the front slab of the footprint: its face is the contact
    face, with the cup lips flush on it.
    """

    depth_x: float
    # Plate width across the robot, centred.
    width_y: float
    # Plate bottom above the table with the lift down, and plate height.
    bottom_z: float
    height_z: float
    # Plate bottom above the table at the lift's mechanical stop, its lowest.
    floor_clearance: float
    cup_spacing: float
    cup_diameter: float
    # How far ahead of the face a cup still seals.
    cup_reach: float
    # The actuator raising the plate, in metres above its lowest position.
    lift: str
    # The actuator turning the plate in its plane, in rad from rows across.
    plate: str
    # The actuator sliding the plate forward, in metres from in (ADR-075).
    drawer: str
    # Lift bands, (min, max), where the plate may turn, drawer out: empty,
    # and holding stones on its own rows (ADR-075).
    turning_lift: Tuple[float, float]
    turning_lift_loaded: Tuple[float, float]
    # Highest lift while a circuit sucks or holds (ADR-068).
    loaded_lift_max: float
    # Lift positions reached loaded over a construction zone only (ADR-072).
    construction_lift: Tuple[str, ...]
    rows: Tuple[GripperRow, ...]
    # Caps on the base while a row holds, or may hold, a stone (ADR-047).
    carrying: MotionLimits
    tof: GripperTof

    @property
    def vacuums(self) -> Tuple[str, ...]:
        """Return the circuit actuators: one of them on means a stone may be held."""
        return tuple(circuit for row in self.rows for circuit in row.circuits)

    @property
    def plate_vacuums(self) -> Tuple[str, ...]:
        """Return the circuits of the rows on the plate: on, the plate may hold stones."""
        return tuple(circuit for row in self.rows if row.on_plate for circuit in row.circuits)

    @property
    def groups(self) -> Mapping[str, Tuple[str, ...]]:
        """Return each row's group: its name and the circuits it moves as one."""
        return MappingProxyType({row.vacuum: row.circuits for row in self.rows})


@dataclass(frozen=True)
class GrailConfig:
    """
    The Graal the team builds, on its pallet (theme E.2, ADR-060).

    A square deck stands on two feet running along x at its sides; the
    lift's tines go in the channel between them. ``height`` is the whole,
    pallet included.
    """

    side: float
    feet: float
    foot_width: float
    deck: float
    height: float
    mass: float


@dataclass(frozen=True)
class GrailLiftConfig:
    """
    The lift that sets the Graal on the roof (ADR-060).

    The robot backs until the Graal's pallet sits in a bay open at the rear,
    the lift's tines under it. The lift raises it straight up past pawls,
    then lowers: the pallet stays on the pawls. ``actuator`` reports the top
    of the tines above the table.
    """

    actuator: str
    bay_depth: float
    bay_half_width: float
    pawl_z: float
    pawl_thickness: float
    pawl_reach: float
    tine_y: float
    tine_width: float
    tine_thickness: float
    pawl_clearance: float
    carriage_height: float

    def carriage_span(self, tines_top: float) -> Tuple[float, float]:
        """Return the lowest and highest the carriage reaches, its tines under it."""
        bottom = tines_top - self.tine_thickness
        return bottom, bottom + self.carriage_height


@dataclass(frozen=True)
class RobotConfig:
    """Mechanically meaningful robot geometry used by model and backends."""

    footprint: Mapping[str, float]
    drive: Mapping[str, float]
    odometry: Mapping[str, float]
    mass: Mapping[str, float]
    # Corner skids, just above the table: the robot tips onto them.
    skids: Mapping[str, float]
    lidar: Mapping[str, float]
    # The motor board's motion and docking profiles, compiled into its
    # firmware (ADR-057).
    motion: Mapping[str, float] = MappingProxyType({})
    docking: Mapping[str, float] = MappingProxyType({})
    # Paces a motion may ask for by name, under the motion profile (ADR-062).
    paces: Mapping[str, Pace] = MappingProxyType({})
    # Beacon support mast holding the LiDAR, and the emergency stop button.
    mast: Mapping[str, float] = MappingProxyType({})
    emergency_stop: Mapping[str, float] = MappingProxyType({})
    # Construction limits of the general rules, checked on load.
    rules: Mapping[str, float] = MappingProxyType({})
    actuators: Mapping[str, ActuatorConfig] = MappingProxyType({})
    gripper: GripperConfig | None = None
    grail_lift: GrailLiftConfig | None = None
    grail: GrailConfig | None = None

    @property
    def commandable_actuators(self) -> Mapping[str, ActuatorConfig]:
        """
        Return what a tree may name in MoveActuator: the actuators and their groups.

        A gripper row's group moves its circuits as one (ADR-068): it offers
        their positions, at their speed.
        """
        names: Dict[str, ActuatorConfig] = dict(self.actuators)
        if self.gripper is not None:
            for group, members in self.gripper.groups.items():
                names[group] = self.actuators[members[0]]
        return MappingProxyType(names)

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
        """Return the reference-point to front-face distance: the gripper plate's."""
        return self.footprint['front_contact_offset']

    @property
    def rear_reach(self) -> float:
        """Return the reference-point to rear-face distance."""
        return self.footprint['length_x'] - self.bumper_offset

    @property
    def dock_offset(self) -> float:
        """Return the reference-point to docking-face distance: the rear face (ADR-065)."""
        return self.rear_reach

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
    table = field.docking_table(robot.dock_offset)
    if not table.within_span(wall, pose):
        return f'faces {wall.name} outside its docking span'
    if not table.corridor_clear(
            wall, pose, field.game_map.stone_groups, robot.empty_footprint.half_width):
        return f'docks {wall.name} through initial stones'
    return ''


def _grail_docking_problem(
    field: FieldConfig, robot: RobotConfig, side: str, pose: Pose, wall: Wall,
) -> str:
    """
    Return why the start sequence cannot dock ``wall`` beside the Graal, or nothing.

    The operator may stand the Graal before the sequence has run: the
    robot must still turn at the staging pose, which navigation refuses
    within the turning circle of an element (ADR-041), and slide to the
    wall clear of the pallet, which the HAL does not know (ADR-060).
    """
    if robot.grail is None:
        return ''
    grail = field.grail_pose(side)
    pallet = Rectangle((grail.x, grail.y), (robot.grail.side, robot.grail.side), grail.theta)
    clearance = point_distance(pallet, (pose.x, pose.y))
    if clearance < robot.footprint_radius:
        return (f'turns into the Graal ({clearance:.3f} m from it, '
                f'{robot.footprint_radius:.3f} m needed)')
    if not field.docking_table(robot.dock_offset).corridor_clear(
            wall, pose, [pallet], robot.empty_footprint.half_width):
        return f'docks {wall.name} through the Graal'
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
            # The robot drives only with the drawer in (ADR-075).
            values['load.drawer'] = gripper.drawer
            values['load.drawer_tolerance'] = self.robot.actuators[gripper.drawer].tolerance
            values.update({f'carrying.{name}': value for name, value in zip(
                ('linear_speed', 'angular_speed', 'linear_acceleration',
                 'angular_acceleration'), gripper.carrying.values)})
        return values

    def pace_parameters(self) -> Dict[str, Any]:
        """
        Return the paces for the HAL that applies them and the trees that name them.

        One column per cap, 0 where a pace leaves it to the profile. Empty
        without paces: an empty list has no ROS parameter type, and every
        consumer declares the names with an empty default.
        """
        paces = self.robot.paces
        if not paces:
            return {}
        values: Dict[str, Any] = {'paces.names': list(paces)}
        for index, cap in enumerate(PACE_CAPS):
            values[f'paces.{cap}'] = [pace.caps[index] or 0.0 for pace in paces.values()]
        return values

    def hal_parameters(self, start_side: str) -> Dict[str, Any]:
        """Return backend-neutral ROS parameters derived from domain config."""
        start = self.field.start_pose(start_side)
        return {
            **self.load_parameters(),
            **self.pace_parameters(),
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            **self.docking_parameters(),
            **self.landmark_parameters(),
            'start_pose.x': start.x,
            'start_pose.y': start.y,
            'start_pose.theta': start.theta,
        }

    def docking_parameters(self) -> Dict[str, float]:
        """Return the docking face and the docking span of each edge, as ROS parameters."""
        return {
            'robot.dock_offset': self.robot.dock_offset,
            **{f'docking.{wall}.{bound}': span[index]
               for wall, span in self.field.docking.items()
               for index, bound in enumerate(('min', 'max'))},
        }

    def landmark_parameters(self) -> Dict[str, Any]:
        """
        Return the quarry stacks the gripper's ToF sensors may correct on (ADR-066).

        Their footprints before play, the front face that meets them, and the
        bound on one correction: a reading's error and the stack's placement.
        """
        stacks = self.field.game_map.stone_groups
        gripper = self.robot.gripper
        tolerance = 0.0 if gripper is None else (
            gripper.tof.accuracy + self.field.game_map.placement_tolerance)
        return {
            'robot.front_offset': self.robot.bumper_offset,
            'landmarks.x': [stack.center[0] for stack in stacks],
            'landmarks.y': [stack.center[1] for stack in stacks],
            'landmarks.length': [stack.size[0] for stack in stacks],
            'landmarks.width': [stack.size[1] for stack in stacks],
            'landmarks.yaw': [stack.yaw for stack in stacks],
            'landmarks.tolerance': tolerance,
            # Square to a face within the window a docking admits.
            'landmarks.heading_window': self.robot.docking['max_heading_error'],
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
        """Return the table bounds, docking spans and backing reach navigation needs."""
        # Navigation validates targets against the same field the HAL does,
        # and chooses the edge a recalibration docks where the HAL will
        # admit it (ADR-055); it has no business knowing the starting pose or
        # the docking profile. The stones to drive around come from
        # game/state (ADR-042), what the robot occupies from robot/load (ADR-047).
        return {
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            'route.back_contact_reach': self.back_contact_reach,
            **self.docking_parameters(),
        }

    @property
    def back_contact_reach(self) -> float:
        """
        Return how far the robot may back into contact, 0 without a Graal bay.

        It backs onto the Graal from a place where it can turn, so the
        pallet at most clear of the turning circle, half a diagonal past it,
        until the pallet sits in the middle of the bay; the base stops within
        its arrival tolerance (ADR-060).
        """
        grail, lift = self.robot.grail, self.robot.grail_lift
        if grail is None or lift is None:
            return 0.0
        return (self.robot.footprint_radius + grail.side * math.sqrt(2.0) / 2.0
                - (self.robot.rear_reach - lift.bay_depth / 2.0)
                + self.robot.motion['dist_tolerance'])

    def game_parameters(self) -> Dict[str, Any]:
        """
        Return every element of the map that can hold stones, as play starts.

        Quarries hold their initial stack, towers and walls nothing yet; both
        colours, absolute names and table shapes (ADR-042). The Graal of
        each colour stands on its pallet at grail_pose (ADR-060); galileo_game
        believes only the playing colour's there. galileo_game owns what
        becomes of them.
        """
        stacks = Counter(stone.group for stone in self.field.game_map.initial_objects)
        zones = [zone for zone in self.field.game_map.zones if zone.role in STONE_HOLDERS]
        elements: List[Tuple[str, str, str, int, Any]] = [
            (zone.name, zone.role, zone.team, stacks.get(zone.name, 0), zone.shape)
            for zone in zones]
        grail = self.robot.grail
        if grail is not None:
            for side in ('yellow', 'blue'):
                pose = self.field.grail_pose(side)
                elements.append((f'{side}_{GRAIL}', GRAIL, side, 1, Rectangle(
                    (pose.x, pose.y), (grail.side, grail.side), pose.theta)))
        values: Dict[str, Any] = {
            'elements.names': [name for name, *_ in elements],
            'elements.roles': [role for _, role, *_ in elements],
            'elements.teams': [team for _, _, team, *_ in elements],
            'elements.stones': [stones for *_, stones, _ in elements],
            'elements.shapes': [
                'circle' if isinstance(shape, Circle) else 'rectangle'
                for *_, shape in elements],
        }
        for key in ('x', 'y', 'yaw', 'length', 'width', 'radius'):
            values[f'elements.{key}'] = [_shape_value(shape, key) for *_, shape in elements]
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
                if element not in self.element_names:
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

    def strategy_themes_parameters(
        self, themes: Mapping[str, str], theme: str,
    ) -> Dict[str, Any]:
        """
        Return what galileo_strategy reads of the themes it offers (ADR-030).

        ``themes`` maps each theme to its folder: its tree.xml, its
        sequences/*.xml (ADR-031) and its points.yaml, mirrored here. The
        bringups, the editor's engine check and the editor's simulation all
        hand the engine the same parameters.
        """
        if theme not in themes:
            raise ValueError(f'unknown strategy theme {theme!r}, offered: {sorted(themes)}')
        values: Dict[str, Any] = {'themes.names': list(themes), 'theme': theme}
        for name, folder in themes.items():
            values[f'themes.{name}.tree_file'] = os.path.join(folder, 'tree.xml')
            # An empty list is left out: a ROS parameter cannot be declared from one.
            sequences = os.path.join(folder, 'sequences')
            files = sorted(
                os.path.join(sequences, file) for file in os.listdir(sequences)
                if file.endswith('.xml')
            ) if os.path.isdir(sequences) else []
            if files:
                values[f'themes.{name}.sequence_files'] = files
            values.update({
                f'themes.{name}.{key}': value for key, value in
                self.strategy_parameters(os.path.join(folder, 'points.yaml')).items()
            })
        return values

    def _element_name(self, element: str, side: str) -> str:
        if element == GRAIL:
            return f'{side}_{GRAIL}'
        zone = self.field.game_map.element(element, side)
        assert zone is not None, element
        return zone.name

    def _element_role(self, element: str) -> str:
        role = self.element_role(element)
        assert role is not None, element
        return role

    @property
    def element_names(self) -> Tuple[str, ...]:
        """Return the names a theme may put a place at: game_map's, and the Graal."""
        names = self.field.game_map.element_names
        return names + (GRAIL,) if self.robot.grail is not None else names

    def element_role(self, element: str) -> str | None:
        """Return the role of an element a theme names, or None."""
        if element not in self.element_names:
            return None
        if element == GRAIL:
            return GRAIL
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
        gripper = self.robot.gripper
        if gripper is not None:
            # A row's group moves both its circuits to one named position;
            # the lift and the plate guard each other and a held stack (ADR-068).
            values['actuator_groups.names'] = list(gripper.groups)
            for group, members in gripper.groups.items():
                values[f'actuator_groups.{group}.members'] = list(members)
                values[f'actuator_groups.{group}.position_names'] = list(
                    actuators[members[0]].positions)
            values.update({
                'gripper.lift': gripper.lift,
                'gripper.plate': gripper.plate,
                'gripper.drawer': gripper.drawer,
                'gripper.turning_lift_min': gripper.turning_lift[0],
                'gripper.turning_lift_max': gripper.turning_lift[1],
                'gripper.turning_lift_loaded_min': gripper.turning_lift_loaded[0],
                'gripper.turning_lift_loaded_max': gripper.turning_lift_loaded[1],
                'gripper.loaded_lift_max': gripper.loaded_lift_max,
            })
            if gripper.plate_vacuums:
                values['gripper.plate_vacuums'] = list(gripper.plate_vacuums)
            # An empty list has no ROS parameter type: left out, read as none.
            if gripper.construction_lift:
                values['gripper.construction_lift'] = list(gripper.construction_lift)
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
        """
        Return the mechanical-to-URDF Xacro mapping (ADR-068).

        The parts, their masses and joints come from the CAD export; robot.yaml
        gives the simulation's primitive collisions and the actuators driving
        the joints.
        """
        robot = self.robot
        values: Dict[str, Any] = {
            'base_x': robot.footprint['length_x'],
            'base_y': robot.footprint['width_y'],
            'base_z': robot.footprint['height_z'],
            'ground_clearance': robot.footprint['ground_clearance'],
            'front_contact_offset': robot.bumper_offset,
            'wheel_radius': robot.drive['wheel_radius'],
            'skid_front_x': robot.skids['front_x'],
            'skid_rear_x': robot.skids['rear_x'],
            'skid_y': robot.skids['y'],
            'skid_length_x': robot.skids['length_x'],
            'skid_width_y': robot.skids['width_y'],
            'skid_height_z': robot.skids['height_z'],
            'skid_clearance': robot.skids['clearance'],
            'lidar_range_min': robot.lidar['range_min'],
            'lidar_range_max': robot.lidar['range_max'],
            'lidar_samples': int(robot.lidar['samples']),
            'lidar_scan_rate': robot.lidar['scan_rate'],
            'lidar_range_noise_stddev': robot.lidar['range_noise_stddev'],
            'dock_switch_y': robot.docking['switch_y'],
            'dock_switch_z': robot.docking['switch_z'],
            'dock_trigger_reach': robot.docking['trigger_reach'],
        }
        gripper = robot.gripper
        if gripper is not None:
            lift = robot.actuators[gripper.lift]
            plate = robot.actuators[gripper.plate]
            drawer = robot.actuators[gripper.drawer]
            values.update({
                'gripper_depth_x': gripper.depth_x,
                'gripper_cup_diameter': gripper.cup_diameter,
                'gripper_cup_reach': gripper.cup_reach,
                'gripper_lift': gripper.lift,
                'gripper_lift_speed': lift.speed,
                'gripper_plate': gripper.plate,
                'gripper_plate_speed': plate.speed,
                'gripper_drawer': gripper.drawer,
                'gripper_drawer_speed': drawer.speed,
                # Xacro reads the list as a Python literal, bottom row first.
                'gripper_circuits': repr([list(row.circuits) for row in gripper.rows]),
                # What the ToF sensors see in Gazebo (ADR-066): the stones and
                # the table borders.
                'tof_stone_size': ' '.join(
                    str(v) for v in self.field.game_map.initial_objects[0].size),
                'tof_table': f'{self.field.length_x} {self.field.width_y} '
                             f'{self.field.border_height_z}',
            })
        grail_lift = robot.grail_lift
        if grail_lift is not None:
            actuator = robot.actuators[grail_lift.actuator]
            values.update({
                'grail_lift': grail_lift.actuator,
                'grail_lift_min': actuator.minimum,
                'grail_lift_max': actuator.maximum,
                'grail_lift_speed': actuator.speed,
                'grail_bay_depth': grail_lift.bay_depth,
                'grail_bay_half_width': grail_lift.bay_half_width,
                'grail_pawl_z': grail_lift.pawl_z,
                'grail_pawl_reach': grail_lift.pawl_reach,
                'grail_pawl_thickness': grail_lift.pawl_thickness,
                'grail_tine_y': grail_lift.tine_y,
                'grail_tine_width': grail_lift.tine_width,
                'grail_tine_thickness': grail_lift.tine_thickness,
                'grail_carriage_height': grail_lift.carriage_height,
            })
        return {name: str(value) for name, value in values.items()}

    def grail_xacro_mappings(self, side: str) -> Dict[str, str]:
        """Return the Graal model's inputs: where it stands for ``side``, and its pallet."""
        grail = self.robot.grail
        if grail is None:
            raise ValueError('robot.yaml describes no Graal')
        pose = self.field.grail_pose(side)
        values = {
            'x': pose.x, 'y': pose.y, 'yaw': pose.theta, 'side': grail.side,
            'feet': grail.feet, 'foot_width': grail.foot_width, 'deck': grail.deck,
            'height': grail.height, 'mass': grail.mass,
        }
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
        yellow_grail=_pose(field_doc['grail_pose']['yellow'], 'grail_pose.yellow'),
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
        skids=_immutable_float_mapping(robot_values['skids']),
        lidar=_immutable_float_mapping(robot_values['sensors']['lidar']),
        motion=_immutable_float_mapping(robot_values['motion']),
        docking=_immutable_float_mapping(robot_values['docking']),
        paces=MappingProxyType({
            name: Pace(**{cap: _finite_float(value, f'paces.{name}.{cap}')
                          for cap, value in caps.items()})
            for name, caps in robot_values.get('paces', {}).items()
        }),
        mast=_immutable_float_mapping(robot_values['mast']),
        emergency_stop=_immutable_float_mapping(robot_values['emergency_stop']),
        rules=_immutable_float_mapping(robot_doc['rules']),
        actuators=MappingProxyType({
            name: _actuator(name, values)
            for name, values in robot_values.get('actuators', {}).items()
        }),
        gripper=_gripper(robot_values['gripper']) if 'gripper' in robot_values else None,
        grail_lift=(_grail_lift(robot_values['grail_lift'])
                    if 'grail_lift' in robot_values else None),
        grail=_grail(robot_values['grail']) if 'grail' in robot_values else None,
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


def _validate_paces(robot: RobotConfig) -> None:
    """
    Refuse a pace that would not do what its caps say (ADR-062).

    A cap above the board's profile would never apply; a speed under the
    profile's least speed would leave the board unable to finish a motion.
    """
    motion = robot.motion
    profile = MotionLimits(motion['v_max'], motion['w_max'],
                           motion['linear_accel_max'], motion['angular_accel_max'])
    floors = (motion['v_min'], motion['w_min'], 0.0, 0.0)
    for name, pace in robot.paces.items():
        for cap_name, cap, top, floor in zip(PACE_CAPS, pace.caps, profile.values, floors):
            if cap is not None and cap > top:
                raise ValueError(f'pace {name}: {cap_name} exceeds the motion profile')
            if cap is not None and cap <= floor:
                raise ValueError(f'pace {name}: {cap_name} lies under the least motion speed')


def _band(values: Mapping[str, Any], key: str) -> Tuple[float, float]:
    return (_finite_float(values[key]['min'], f'gripper.{key}.min'),
            _finite_float(values[key]['max'], f'gripper.{key}.max'))


def _gripper(values: Mapping[str, Any]) -> GripperConfig:
    return GripperConfig(
        **{key: _finite_float(values[key], f'gripper.{key}') for key in (
            'depth_x', 'width_y', 'bottom_z', 'height_z', 'floor_clearance', 'cup_spacing',
            'cup_diameter', 'cup_reach')},
        lift=str(values['lift']),
        plate=str(values['plate']),
        drawer=str(values['drawer']),
        turning_lift=_band(values, 'turning_lift'),
        turning_lift_loaded=_band(values, 'turning_lift_loaded'),
        loaded_lift_max=_finite_float(values['loaded_lift_max'], 'gripper.loaded_lift_max'),
        construction_lift=tuple(str(name) for name in values['construction_lift']),
        carrying=MotionLimits(*(
            _finite_float(values['carrying'][key], f'gripper.carrying.{key}') for key in (
                'linear_speed', 'angular_speed', 'linear_acceleration',
                'angular_acceleration'))),
        rows=tuple(
            GripperRow(_finite_float(row['z'], f'gripper.rows[{index}].z'), str(row['vacuum']),
                       str(row['left']), str(row['right']), bool(row['on_plate']))
            for index, row in enumerate(values['rows'])
        ),
        tof=GripperTof(**{key: _finite_float(values['tof'][key], f'gripper.tof.{key}')
                          for key in ('recess', 'accuracy', 'stop_distance')}),
    )


def _validate_gripper(field: FieldConfig, robot: RobotConfig) -> None:
    """
    Refuse a gripper that cannot serve a quarry stack or breaks the rules.

    Each row must face the middle band of one stone of a stack, both its cups
    on that stone; each cup's circuit is a 0/1 actuator, the lift a measured
    one starting from the plate's lowest position, the plate a measured one
    from rows across; the plate raised to the top of its stroke, and a stack
    it holds raised as high as a loaded lift may go, stay under the rules'
    height (F.3).
    """
    gripper = robot.gripper
    if gripper is None:
        return
    radius = gripper.cup_diameter / 2.0
    width = robot.footprint['width_y']
    skids = robot.skids
    if gripper.depth_x >= robot.bumper_offset - skids['front_x'] - skids['length_x'] / 2.0:
        raise ValueError('gripper: the plate slab reaches into the front skids')
    if gripper.width_y > width:
        raise ValueError('gripper: the plate is wider than the footprint')
    if gripper.cup_spacing / 2.0 + radius > gripper.width_y / 2.0:
        raise ValueError('gripper: the cups of a row must fit across the plate')
    if not 0.0 < gripper.floor_clearance <= gripper.bottom_z:
        raise ValueError('gripper: the lift stop must hold the plate off the table, '
                         'at or under its lowest command')
    if gripper.bottom_z >= field.border_height_z:
        raise ValueError('gripper: the plate, the front face, must overlap the table borders')
    if not gripper.tof.stop_distance < gripper.cup_reach:
        raise ValueError('gripper: an approach must stop where the cups still seal')
    lift = robot.actuators.get(gripper.lift)
    if lift is None:
        raise ValueError(f'gripper: lift {gripper.lift!r} is not an actuator')
    if not lift.feedback or lift.minimum != 0.0:
        raise ValueError('gripper: the lift must be measured and count from the plate lowest')
    plate = robot.actuators.get(gripper.plate)
    if plate is None or gripper.plate == gripper.lift:
        raise ValueError(f'gripper: plate {gripper.plate!r} is not an actuator of its own')
    if not plate.feedback or plate.minimum != 0.0:
        raise ValueError('gripper: the plate must be measured and count from rows across')
    drawer = robot.actuators.get(gripper.drawer)
    if drawer is None or gripper.drawer in (gripper.lift, gripper.plate):
        raise ValueError(f'gripper: drawer {gripper.drawer!r} is not an actuator of its own')
    if not drawer.feedback or drawer.minimum != 0.0:
        raise ValueError('gripper: the drawer must be measured and count from in')
    for key in ('turning_lift', 'turning_lift_loaded'):
        low, high = getattr(gripper, key)
        if not lift.minimum <= low < high <= lift.maximum:
            raise ValueError(f'gripper: {key} must be a band within the lift stroke')
    if not lift.minimum <= gripper.loaded_lift_max <= lift.maximum:
        raise ValueError('gripper: loaded_lift_max must lie within the lift stroke')
    for name in gripper.construction_lift:
        if name not in lift.positions:
            raise ValueError(f'gripper: construction_lift {name!r} is not a lift position')
        if lift.positions[name] <= gripper.loaded_lift_max:
            raise ValueError(f'gripper: construction_lift {name!r} is reached loaded anywhere: '
                             'it needs no construction zone')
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
    stack_top = levels * height + gripper.loaded_lift_max + lift.tolerance
    if stack_top > robot.rules['max_height'] + 1e-9:
        raise ValueError(f'gripper: a stack raised to loaded_lift_max reaches '
                         f'{stack_top:.3f} m, over {robot.rules["max_height"]} m (rules F.3)')
    if gripper.cup_spacing + gripper.cup_diameter > length:
        raise ValueError('gripper: both cups of a row must fit on one stone')
    groups = [row.vacuum for row in gripper.rows]
    circuits = list(gripper.vacuums)
    if (len(set(groups)) != len(groups) or len(set(circuits)) != len(circuits)
            or {gripper.lift, gripper.plate, gripper.drawer} & set(circuits)):
        raise ValueError('gripper: every cup needs its own vacuum circuit')
    clashing = sorted(set(groups) & (set(robot.actuators) | set(circuits)))
    if clashing:
        raise ValueError(f'gripper: row vacuum {clashing} names a group, not an actuator')
    for level, row in enumerate(gripper.rows):
        where = f'gripper.rows[{level}]'
        if not level * height + radius <= row.z <= (level + 1) * height - radius:
            raise ValueError(f'{where}: its cups must face stone {level + 1} of a stack')
        # The cups' fittings go through the plate; their lips may overhang
        # its edge, as the bottom and top rows of the CAD do by 2.5 mm.
        if not gripper.bottom_z < row.z < gripper.bottom_z + gripper.height_z:
            raise ValueError(f'{where}: its cups must stand on the plate')
        positions = None
        for circuit in row.circuits:
            vacuum = robot.actuators.get(circuit)
            if vacuum is None:
                raise ValueError(f'{where}: circuit {circuit!r} is not an actuator')
            if (vacuum.minimum, vacuum.maximum) != (0.0, 1.0):
                raise ValueError(f'{where}: circuit {circuit!r} must run from 0 (off) to 1 (on)')
            if positions is not None and dict(vacuum.positions) != positions:
                raise ValueError(f'{where}: both circuits of a row need the same positions')
            positions = dict(vacuum.positions)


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


def _grail_lift(values: Mapping[str, Any]) -> GrailLiftConfig:
    return GrailLiftConfig(actuator=str(values['actuator']), **{
        key: _finite_float(values[key], f'grail_lift.{key}') for key in (
            'bay_depth', 'bay_half_width', 'pawl_z', 'pawl_thickness', 'pawl_reach',
            'tine_y', 'tine_width',
            'tine_thickness', 'pawl_clearance', 'carriage_height')})


def _grail(values: Mapping[str, Any]) -> GrailConfig:
    return GrailConfig(**{
        key: _finite_float(values[key], f'grail.{key}') for key in (
            'side', 'feet', 'foot_width', 'deck', 'height', 'mass')})


Extent = Tuple[float, float]


def _plan_parts(robot: RobotConfig) -> Iterator[Tuple[str, Extent, Extent]]:
    """Yield each modelled part standing in the footprint, as its x and y extents."""
    skids = robot.skids
    for name, x in (('a front skid', skids['front_x']), ('a rear skid', -skids['rear_x'])):
        yield name, (x - skids['length_x'] / 2.0, x + skids['length_x'] / 2.0), (
            skids['y'] - skids['width_y'] / 2.0, skids['y'] + skids['width_y'] / 2.0)
    wheel, half = robot.drive['wheel_radius'], robot.drive['wheel_separation'] / 2.0
    yield 'a drive wheel', (-wheel, wheel), (
        half - robot.drive['wheel_width'] / 2.0, half + robot.drive['wheel_width'] / 2.0)
    mast, stop = robot.mast, robot.emergency_stop
    yield 'the mast', (mast['x'] - mast['side'] / 2.0, mast['x'] + mast['side'] / 2.0), (
        mast['y'] - mast['side'] / 2.0, mast['y'] + mast['side'] / 2.0)
    yield 'the emergency stop', (
        stop['x'] - stop['diameter'] / 2.0, stop['x'] + stop['diameter'] / 2.0), (
        stop['y'] - stop['diameter'] / 2.0, stop['y'] + stop['diameter'] / 2.0)


def _validate_grail_lift(robot: RobotConfig) -> None:
    """Refuse a lift that leaves the rules' height or a bay that another part fills."""
    lift = robot.grail_lift
    if lift is None:
        return
    rules = robot.rules
    if lift.pawl_z <= rules['min_grail_roof']:
        raise ValueError(f'grail_lift: the pawls must stand over {rules["min_grail_roof"]} m, '
                         'the roof of level 4 (theme E.2.b)')
    gripper = robot.gripper
    slab = gripper.depth_x if gripper is not None else 0.0
    if lift.bay_depth >= robot.footprint['length_x'] - slab:
        raise ValueError('grail_lift: the bay must end behind the gripper slab')
    if lift.bay_half_width >= robot.footprint['width_y'] / 2.0:
        raise ValueError('grail_lift: the bay must leave the sides of the chassis')
    grail = robot.grail
    if grail is None:
        raise ValueError('grail_lift: the lift needs the grail it lifts')
    _validate_grail(robot, grail)
    if grail.side > min(lift.bay_depth, 2.0 * lift.bay_half_width):
        raise ValueError('grail_lift: the pallet must fit in the bay')
    channel = grail.side / 2.0 - grail.foot_width
    if lift.tine_y + lift.tine_width / 2.0 > channel:
        raise ValueError("grail_lift: the tines must run between the pallet's feet")
    if lift.tine_thickness >= grail.feet:
        raise ValueError('grail_lift: the tines must fit under the pallet')
    # The pawls hinge in a pocket of the bay side, their thickness deep; their
    # tips under the feet, past the channel, even with the pallet pushed
    # against the far side of the bay.
    tip = lift.bay_half_width + lift.pawl_thickness - lift.pawl_reach
    play = lift.bay_half_width - grail.side / 2.0
    if not channel < tip < grail.side / 2.0 - play:
        raise ValueError("grail_lift: the pawls must reach under the pallet's feet")
    # A pawl the pallet lifts leans its tip on the pallet's side: it falls
    # back flat only once the feet clear the highest that tip reaches, the
    # pallet against that side.
    fold = math.sqrt(max(lift.pawl_reach ** 2 - lift.pawl_thickness ** 2, 0.0))
    if lift.pawl_clearance < fold:
        raise ValueError(f'grail_lift: the pallet must clear the pawls by {fold:.4f} m '
                         'for them to fall back under it')
    actuator = robot.actuators.get(lift.actuator)
    if actuator is None or not actuator.feedback:
        raise ValueError(f'grail_lift: {lift.actuator!r} must be a measured actuator')
    if actuator.positions.get('down') is None or actuator.positions.get('up') is None:
        raise ValueError(f'grail_lift: {lift.actuator!r} needs positions down and up')
    down, up = actuator.positions['down'], actuator.positions['up']
    if not lift.tine_thickness <= down < grail.feet:
        raise ValueError('grail_lift: down must slip the tines under the deck, '
                         'above the table')
    if up < lift.pawl_z + lift.pawl_clearance + grail.feet - 1e-9:
        raise ValueError('grail_lift: up must lift the pallet over the pawls')
    bottom, _ = lift.carriage_span(actuator.minimum)
    if bottom < 0.0:
        raise ValueError('grail_lift: the tines go into the table')
    _, top = lift.carriage_span(actuator.maximum + actuator.tolerance)
    if top > rules['max_height'] + 1e-9:
        raise ValueError(f'grail_lift: the carriage rises to {top:.3f} m, over '
                         f'{rules["max_height"]} m (rules F.3)')
    bay_x = (-robot.rear_reach, -robot.rear_reach + lift.bay_depth)
    for name, (x0, x1), (y0, y1) in _plan_parts(robot):
        # Parts come in mirrored pairs across: one clear of the bay, both are.
        if (x1 > bay_x[0] and x0 < bay_x[1]
                and y1 > -lift.bay_half_width and y0 < lift.bay_half_width):
            raise ValueError(f'grail_lift: {name} stands in the Graal bay')


def _validate_grail(robot: RobotConfig, grail: GrailConfig) -> None:
    """Refuse a Graal the rules would not let on the table (theme E.2.b, rules F.7)."""
    rules = robot.rules
    if min(grail.side, grail.height) < rules['grail_min_size']:
        raise ValueError(f'grail: it must be bigger than a {rules["grail_min_size"]} m cube')
    if 4.0 * grail.side > rules['grail_max_perimeter'] + 1e-9:
        raise ValueError(f'grail: its perimeter passes {rules["grail_max_perimeter"]} m')
    if grail.mass > rules['grail_max_mass']:
        raise ValueError(f'grail: it weighs over {rules["grail_max_mass"]} kg')
    if grail.height > rules['grail_max_height']:
        raise ValueError(f'grail: it stands over {rules["grail_max_height"]} m')
    if 2.0 * grail.foot_width >= grail.side or grail.feet + grail.deck >= grail.height:
        raise ValueError('grail: its pallet leaves no channel or no Graal')


def _validate_skids(robot: RobotConfig) -> None:
    """Refuse a skid outside the footprint or on a drive wheel."""
    skids = robot.skids
    if skids['front_x'] + skids['length_x'] / 2.0 > robot.bumper_offset:
        raise ValueError('the front skids extend beyond the front face')
    if skids['rear_x'] + skids['length_x'] / 2.0 > robot.rear_reach:
        raise ValueError('the rear skids extend beyond the rear face')
    if skids['y'] + skids['width_y'] / 2.0 > robot.footprint['width_y'] / 2.0:
        raise ValueError('the skids extend beyond the side faces')
    wheel, half = robot.drive['wheel_radius'], robot.drive['wheel_separation'] / 2.0
    beside = abs(skids['y'] - half) >= (skids['width_y'] + robot.drive['wheel_width']) / 2.0
    ahead = min(skids['front_x'], skids['rear_x']) >= skids['length_x'] / 2.0 + wheel
    if not (beside or ahead):
        raise ValueError('a skid lies on a drive wheel')


def _validate_dock_switches(field: FieldConfig, robot: RobotConfig) -> None:
    """
    Refuse rear limit switches that cannot meet a table border (ADR-065).

    Both stand on the rear face, either side of the axis: within its width,
    clear of the Graal bay, below the top of the borders; their tolerance
    must make a heading tighter than the plausibility window it confirms.
    """
    docking = robot.docking
    across = docking['switch_y']
    if across >= robot.footprint['width_y'] / 2.0:
        raise ValueError('the rear switches lie beyond the side faces')
    if robot.grail_lift is not None and across <= robot.grail_lift.bay_half_width:
        raise ValueError('the rear switches lie in the Graal bay')
    if docking['switch_z'] >= field.border_height_z:
        raise ValueError('the rear switches pass over the table borders')
    if docking['trigger_reach'] >= docking['contact_margin']:
        raise ValueError('the rear switches trigger beyond the docking margin')
    if (docking['switch_tolerance'] >= docking['max_contact_error']
            or docking['switch_tolerance'] / across >= docking['max_heading_error']):
        raise ValueError('the rear switches measure no tighter than the docking window')


def _validate_cross_constraints(field: FieldConfig, robot: RobotConfig) -> None:
    for wall, (lower, upper) in field.docking.items():
        extent = field.length_x if wall in ('north', 'south') else field.width_y
        if not all(math.isfinite(v) for v in (lower, upper)) or not 0 <= lower < upper <= extent:
            raise ValueError(f'invalid docking span for {wall}')
    rear_reach = robot.footprint['length_x'] - robot.bumper_offset
    if rear_reach <= 0.0:
        raise ValueError('front contact face must lie within the robot footprint')
    _validate_skids(robot)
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
    _validate_paces(robot)
    _validate_gripper(field, robot)
    _validate_grail_lift(robot)
    _validate_dock_switches(field, robot)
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
    _validate_grail_pose(field, robot)


def _validate_grail_pose(field: FieldConfig, robot: RobotConfig) -> None:
    """
    Refuse a Graal the robot cannot leave at the start, or come back for.

    The Graal stands wholly in the throne room, clear of the turning circle
    of the start pose. At the end the robot backs onto it along the
    pallet's channel, its pallet in the middle of the bay, and must then
    stand wholly in the room, with room to turn: one of the two headings
    along the channel must allow that (ADR-060).
    """
    grail, lift = robot.grail, robot.grail_lift
    if grail is None or lift is None:
        return
    half = grail.side / 2.0
    for side in ('yellow', 'blue'):
        zone, pose, start = field.start_zone(side), field.grail_pose(side), field.start_pose(side)
        # The pallet is square: its corners lie at half a diagonal, whatever its yaw.
        corners = [(pose.x + math.sqrt(2.0) * half * math.cos(pose.theta + math.pi / 4.0 * k),
                    pose.y + math.sqrt(2.0) * half * math.sin(pose.theta + math.pi / 4.0 * k))
                   for k in (1, 3, 5, 7)]
        if not all(zone.contains(x, y) for x, y in corners):
            raise ValueError(f'{side} Graal leaves the throne room')
        nearest = math.hypot(max(abs(start.x - pose.x) - half, 0.0),
                             max(abs(start.y - pose.y) - half, 0.0))
        if nearest < robot.footprint_radius:
            raise ValueError(f'{side} Graal stands in the turning circle of the start pose')
        # The base stops within its arrival tolerance either side of the take
        # pose; the chassis must stay in the room wherever it stops.
        tolerance = robot.motion['dist_tolerance']
        reach = robot.rear_reach - lift.bay_depth / 2.0
        if not any(
            all(zone.contains(x, y)
                for along in (reach - tolerance, reach + tolerance)
                for x, y in robot.footprint_corners(Pose(
                    pose.x + along * math.cos(heading), pose.y + along * math.sin(heading),
                    heading)))
            and is_pose_within_field(
                Pose(pose.x + reach * math.cos(heading), pose.y + reach * math.sin(heading),
                     heading),
                field.length_x, field.width_y, robot.footprint_radius)
            for heading in (pose.theta, pose.theta + math.pi)
        ):
            raise ValueError(f'{side} robot cannot back onto the Graal inside the throne room')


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
            problem = _grail_docking_problem(field, robot, side, staging, wall)
            if problem:
                raise ValueError(f'{side} {wall.name} staging pose {problem}')
    axes = {
        field.wall_contact(wall, robot.dock_offset).axis
        for wall, _ in field.yellow_calibration
    }
    if axes != {ContactAxis.X, ContactAxis.Y}:
        raise ValueError(
            'the start sequence needs two perpendicular edges: one contact never '
            'fixes the coordinate along its wall'
        )
