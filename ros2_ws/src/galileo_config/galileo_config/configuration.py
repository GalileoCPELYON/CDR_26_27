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

from dataclasses import dataclass
import json
import math
import os
from types import MappingProxyType
from typing import Any, Dict, Mapping, Tuple

from galileo_config.geometry import is_pose_within_field, normalize_angle, Pose
from galileo_config.walls import Wall, wall_contact as _wall_contact, WallContact
from jsonschema import Draft7Validator
import yaml  # type: ignore[import-untyped]


EXPECTED_SCHEMA_VERSION = 2


@dataclass(frozen=True)
class FieldConfig:
    """Table geometry and canonical yellow starting pose."""

    length_x: float
    width_y: float
    border_height_z: float
    yellow_start: Pose
    docking: Mapping[str, Tuple[float, float]]

    @property
    def symmetry_axis_x(self) -> float:
        """Return the centre line implied by the rectangular table length."""
        return self.length_x / 2.0

    def start_pose(self, side: str) -> Pose:
        """Return the configured pose or its generated table-symmetry mirror."""
        normalized_side = side.lower()
        if normalized_side == 'yellow':
            return self.yellow_start
        if normalized_side != 'blue':
            raise ValueError("start_side must be 'yellow' or 'blue'")
        return self.mirror(self.yellow_start)

    def mirror(self, pose: Pose) -> Pose:
        """Reflect a table pose about the field symmetry axis."""
        # Colour symmetry is one rule; every mirrored waypoint, target and
        # start pose in the repository goes through this implementation.
        return Pose(
            x=2.0 * self.symmetry_axis_x - pose.x,
            y=pose.y,
            theta=normalize_angle(math.pi - pose.theta),
        )

    def wall_contact(self, wall: Wall, bumper_offset: float) -> WallContact:
        """Return the pose constraint a flush contact on ``wall`` produces."""
        return _wall_contact(self.length_x, self.width_y, wall, bumper_offset)


@dataclass(frozen=True)
class RobotConfig:
    """Mechanically meaningful robot geometry used by model and backends."""

    footprint: Mapping[str, float]
    drive: Mapping[str, float]
    odometry: Mapping[str, float]
    mass: Mapping[str, float]
    caster: Mapping[str, float]
    lidar: Mapping[str, float]

    @property
    def footprint_radius(self) -> float:
        """Return the robot-centre clearance that holds for any heading."""
        reach_x = max(self.bumper_offset, self.footprint['length_x'] - self.bumper_offset)
        body = math.hypot(reach_x, 0.5 * self.footprint['width_y'])
        wheels = math.hypot(
            self.drive['wheel_radius'],
            0.5 * (self.drive['wheel_separation'] + self.drive['wheel_width']),
        )
        casters = abs(self.caster['x_offset']) + self.caster['radius']
        return max(body, wheels, casters)

    @property
    def bumper_offset(self) -> float:
        """Return the reference-point to front-face distance used on contact."""
        return self.footprint['front_contact_offset']


@dataclass(frozen=True)
class ProjectConfig:
    """Validated aggregate of field and robot configuration."""

    field: FieldConfig
    robot: RobotConfig

    def hal_parameters(self, start_side: str) -> Dict[str, float]:
        """Return backend-neutral ROS parameters derived from domain config."""
        start = self.field.start_pose(start_side)
        return {
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            'robot.footprint_radius': self.robot.footprint_radius,
            'robot.bumper_offset': self.robot.bumper_offset,
            'start_pose.x': start.x,
            'start_pose.y': start.y,
            'start_pose.theta': start.theta,
            **{f'docking.{wall}.{bound}': span[index]
               for wall, span in self.field.docking.items()
               for index, bound in enumerate(('min', 'max'))},
        }

    def navigation_parameters(self) -> Dict[str, float]:
        """Return the table bounds navigation needs, and nothing else."""
        # Navigation validates targets against the same field the HAL does; it
        # has no business knowing the starting pose or the docking profile.
        return {
            'field.length_x': self.field.length_x,
            'field.width_y': self.field.width_y,
            'robot.footprint_radius': self.robot.footprint_radius,
        }

    def world_xacro_mappings(self, *, headless: bool = False) -> Dict[str, str]:
        """Return the complete field-to-world Xacro mapping."""
        return {
            'field_length_x': str(self.field.length_x),
            'field_width_y': str(self.field.width_y),
            'field_border_height_z': str(self.field.border_height_z),
            'headless': str(headless).lower(),
        }

    def robot_xacro_mappings(self) -> Dict[str, str]:
        """Return the complete mechanical-to-URDF Xacro mapping."""
        robot = self.robot
        values = {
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
            'caster_x': robot.caster['x_offset'],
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
        }
        return {name: str(value) for name, value in values.items()}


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
    if document['schema_version'] != EXPECTED_SCHEMA_VERSION:
        raise ValueError(
            f"unsupported schema_version {document['schema_version']} in {path}"
        )
    return document


def load_project_config(field_path: str, robot_path: str) -> ProjectConfig:
    """Load, schema-check and cross-validate the complete configuration."""
    field_doc = _load_and_validate(field_path, 'field.schema.json')
    robot_doc = _load_and_validate(robot_path, 'robot.schema.json')
    field_values = field_doc['field']
    start_values = field_doc['start_pose']['yellow']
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
    )
    robot_values = robot_doc['robot']
    robot = RobotConfig(
        footprint=_immutable_float_mapping(robot_values['footprint']),
        drive=_immutable_float_mapping(robot_values['drive']),
        odometry=_immutable_float_mapping(robot_values['odometry']),
        mass=_immutable_float_mapping(robot_values['mass']),
        caster=_immutable_float_mapping(robot_values['caster']),
        lidar=_immutable_float_mapping(robot_values['sensors']['lidar']),
    )
    _validate_cross_constraints(field, robot)
    return ProjectConfig(field=field, robot=robot)


def _immutable_float_mapping(values: Dict[str, Any]) -> Mapping[str, float]:
    return MappingProxyType({
        name: _finite_float(value, name)
        for name, value in values.items()
    })


def _finite_float(value: Any, name: str) -> float:
    converted = float(value)
    if not math.isfinite(converted):
        raise ValueError(f'{name} must be finite')
    return converted


def _validate_cross_constraints(field: FieldConfig, robot: RobotConfig) -> None:
    if robot.caster['x_offset'] >= robot.footprint['length_x'] / 2.0:
        raise ValueError('caster x offset lies outside the footprint')
    for wall, (lower, upper) in field.docking.items():
        extent = field.length_x if wall in ('north', 'south') else field.width_y
        if not all(math.isfinite(v) for v in (lower, upper)) or not 0 <= lower < upper <= extent:
            raise ValueError(f'invalid docking span for {wall}')
    rear_reach = robot.footprint['length_x'] - robot.bumper_offset
    if rear_reach <= 0.0:
        raise ValueError('front contact face must lie within the robot footprint')
    if robot.caster['x_offset'] + robot.caster['radius'] > min(robot.bumper_offset, rear_reach):
        raise ValueError('caster extends beyond the configured contact footprint')
    if robot.footprint['ground_clearance'] >= field.border_height_z:
        raise ValueError('the contact face must overlap the table borders')
    if robot.drive['wheel_radius'] + robot.lidar['z'] <= field.border_height_z:
        raise ValueError(
            'the LiDAR must sit above the table borders so it only detects '
            'opponents, never the field walls'
        )
    for side in ('yellow', 'blue'):
        if not is_pose_within_field(
            field.start_pose(side),
            field.length_x,
            field.width_y,
            robot.footprint_radius,
        ):
            raise ValueError(f'{side} starting pose is outside robot-centre bounds')
