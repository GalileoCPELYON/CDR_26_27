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

"""Startup parameters of the HAL contract, whatever backend drives the robot."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable, Mapping, Optional, Tuple

from galileo_config.body import Footprint, MotionLimits, Pace, PACE_CAPS
from galileo_config.field_map import Rectangle
from galileo_config.geometry import is_pose_within_field, Pose
from rcl_interfaces.msg import ParameterDescriptor
import rclpy


WALL_NAMES = ('north', 'south', 'east', 'west')
FOOTPRINT_PARAMETERS = (
    'footprint.empty.x', 'footprint.empty.y', 'footprint.loaded.x', 'footprint.loaded.y',
)
# The quarry stacks the gripper's ToF sensors may correct on (ADR-066).
LANDMARK_COLUMNS = (
    'landmarks.x', 'landmarks.y', 'landmarks.length', 'landmarks.width', 'landmarks.yaw',
)
CARRYING_LIMITS = (
    'carrying.linear_speed', 'carrying.angular_speed',
    'carrying.linear_acceleration', 'carrying.angular_acceleration',
)
FLOAT_PARAMETERS = (
    'field.length_x', 'field.width_y', 'robot.dock_offset', 'robot.front_offset',
    'load.drawer_tolerance',
    'landmarks.tolerance', 'landmarks.heading_window',
    'start_pose.x', 'start_pose.y', 'start_pose.theta',
    'start_pose.position_bound', 'start_pose.heading_bound',
    'control.period', 'control.feedback_period', 'publication.period',
    'safety.odom_stale_timeout',
    'command_timeout', 'timeout.rotate', 'timeout.translate',
    'timeout.go_to_pose', 'timeout.recalibrate',
)


@dataclass(frozen=True)
class HalConfiguration:
    """Validated startup configuration of the public contract."""

    # Per-wall (min, max) of the tangential coordinate where docking is
    # configured free in field.yaml; indexed by the Wall wire constant.
    docking: Mapping[int, Tuple[float, float]]
    permit_sources: Tuple[str, ...]
    map_frame: str
    odom_frame: str
    base_frame: str
    field_length: float
    field_width: float
    # The robot alone, and holding a stack on its gripper (ADR-047).
    empty_footprint: Footprint
    loaded_footprint: Footprint
    # Pumps whose command tells whether a stone may hang on the gripper, and
    # the caps on the drive meanwhile; none without a gripper.
    vacuums: Tuple[str, ...]
    carrying: Optional[MotionLimits]
    # The gripper's drawer, which reaches past the footprint once out: the
    # robot drives only with it in, within its tolerance (ADR-075). Empty
    # without one.
    drawer: str
    drawer_tolerance: float
    # Paces a motion goal may name, applied under the drive's profile (ADR-062).
    paces: Mapping[str, Pace]
    # From the reference point to the rear face, which docks (ADR-065).
    dock_offset: float
    # From the reference point to the front face, the gripper plate's.
    front_offset: float
    # Quarry stacks before play, the bound on one correction on them, and the
    # heading window square to a face (ADR-066).
    landmarks: Tuple[Rectangle, ...]
    landmark_tolerance: float
    landmark_heading_window: float
    start_pose: Pose
    # Envelope the HAL boots with around start_pose: only whoever put the
    # robot there can vouch for it (ADR-029).
    start_position_bound: float
    start_heading_bound: float
    # Supervision period of an active motion.
    control_period: float
    feedback_period: float
    # Period of the public pose: /odom, TF and localization/state.
    publication_period: float
    odom_stale_timeout: float
    command_timeout: float
    rotate_timeout: float
    translate_timeout: float
    goto_timeout: float
    recalibrate_timeout: float

    @property
    def footprint_radius(self) -> float:
        """Return the turning radius of the robot alone, its smallest."""
        return self.empty_footprint.radius


def read_only_descriptor() -> ParameterDescriptor:
    """Return the descriptor of a parameter only read at startup."""
    return ParameterDescriptor(
        read_only=True,
        description='Loaded at startup; restart the node to apply a new value.',
    )


def declare_parameters(node: Any) -> None:
    """Declare every contract input read-only, with neutral fallback values."""
    descriptor = read_only_descriptor()
    node.declare_parameter(
        'safety.required_permits', rclpy.Parameter.Type.STRING_ARRAY, descriptor,
    )
    for name, default in (
        ('frames.map', 'map'),
        ('frames.odom', 'odom'),
        ('frames.base', 'base_footprint'),
        ('load.drawer', ''),
    ):
        node.declare_parameter(name, default, descriptor)
    for name in FLOAT_PARAMETERS + CARRYING_LIMITS:
        node.declare_parameter(name, 0.0, descriptor)
    for name in FOOTPRINT_PARAMETERS + LANDMARK_COLUMNS:
        node.declare_parameter(name, rclpy.Parameter.Type.DOUBLE_ARRAY, descriptor)
    node.declare_parameter('load.vacuums', rclpy.Parameter.Type.STRING_ARRAY, descriptor)
    node.declare_parameter('paces.names', rclpy.Parameter.Type.STRING_ARRAY, descriptor)
    for cap in PACE_CAPS:
        node.declare_parameter(f'paces.{cap}', rclpy.Parameter.Type.DOUBLE_ARRAY, descriptor)
    for wall in WALL_NAMES:
        node.declare_parameter(f'docking.{wall}.min', 0.0, descriptor)
        node.declare_parameter(f'docking.{wall}.max', 0.0, descriptor)


def load_configuration(value: Callable[[str], Any]) -> HalConfiguration:
    """Assemble and validate one immutable configuration snapshot."""
    vacuums = tuple(value('load.vacuums') or ())
    config = HalConfiguration(
        docking={
            index: (
                float(value(f'docking.{wall}.min')),
                float(value(f'docking.{wall}.max')),
            )
            for index, wall in enumerate(WALL_NAMES)
        },
        permit_sources=tuple(value('safety.required_permits') or ()),
        map_frame=str(value('frames.map')),
        odom_frame=str(value('frames.odom')),
        base_frame=str(value('frames.base')),
        field_length=float(value('field.length_x')),
        field_width=float(value('field.width_y')),
        empty_footprint=_footprint(value, 'empty'),
        loaded_footprint=_footprint(value, 'loaded'),
        vacuums=vacuums,
        carrying=MotionLimits(*(float(value(name)) for name in CARRYING_LIMITS))
        if vacuums else None,
        drawer=str(value('load.drawer')),
        drawer_tolerance=float(value('load.drawer_tolerance')),
        paces=_paces(value),
        dock_offset=float(value('robot.dock_offset')),
        front_offset=float(value('robot.front_offset')),
        landmarks=_landmarks(value),
        landmark_tolerance=float(value('landmarks.tolerance')),
        landmark_heading_window=float(value('landmarks.heading_window')),
        start_pose=Pose(*(float(value(f'start_pose.{axis}')) for axis in ('x', 'y', 'theta'))),
        start_position_bound=float(value('start_pose.position_bound')),
        start_heading_bound=float(value('start_pose.heading_bound')),
        control_period=float(value('control.period')),
        feedback_period=float(value('control.feedback_period')),
        publication_period=float(value('publication.period')),
        odom_stale_timeout=float(value('safety.odom_stale_timeout')),
        command_timeout=float(value('command_timeout')),
        rotate_timeout=float(value('timeout.rotate')),
        translate_timeout=float(value('timeout.translate')),
        goto_timeout=float(value('timeout.go_to_pose')),
        recalibrate_timeout=float(value('timeout.recalibrate')),
    )
    validate_configuration(config)
    return config


def _footprint(value: Callable[[str], Any], name: str) -> Footprint:
    xs = list(value(f'footprint.{name}.x') or ())
    ys = list(value(f'footprint.{name}.y') or ())
    if len(xs) != len(ys):
        raise ValueError(f'footprint.{name}.x and .y must list as many vertices')
    return Footprint(tuple(zip((float(x) for x in xs), (float(y) for y in ys))))


def _landmarks(value: Callable[[str], Any]) -> Tuple[Rectangle, ...]:
    columns = [[float(v) for v in value(name) or ()] for name in LANDMARK_COLUMNS]
    if any(len(column) != len(columns[0]) for column in columns):
        raise ValueError('every landmarks column must list one value per stack')
    return tuple(Rectangle((x, y), (length, width), yaw)
                 for x, y, length, width, yaw in zip(*columns))


def _paces(value: Callable[[str], Any]) -> Mapping[str, Pace]:
    """Read the paces, one column per cap, 0 where a pace keeps the profile's."""
    names = [str(name) for name in value('paces.names') or ()]
    columns = [list(value(f'paces.{cap}') or ()) for cap in PACE_CAPS]
    if any(len(column) != len(names) for column in columns):
        raise ValueError('every paces column must list one cap per pace name')
    if '' in names or len(set(names)) != len(names):
        raise ValueError('pace names must be distinct and not empty')
    return {
        name: Pace(*(float(column[index]) or None for column in columns))
        for index, name in enumerate(names)
    }


def validate_configuration(config: HalConfiguration) -> None:
    """Reject cross-parameter combinations that would weaken the contract."""
    positive = {
        'field.length_x': config.field_length,
        'field.width_y': config.field_width,
        'robot.dock_offset': config.dock_offset,
        'start_pose.position_bound': config.start_position_bound,
        'start_pose.heading_bound': config.start_heading_bound,
        'control.period': config.control_period,
        'control.feedback_period': config.feedback_period,
        'publication.period': config.publication_period,
        'safety.odom_stale_timeout': config.odom_stale_timeout,
        'command_timeout': config.command_timeout,
        'timeout.rotate': config.rotate_timeout,
        'timeout.translate': config.translate_timeout,
        'timeout.go_to_pose': config.goto_timeout,
        'timeout.recalibrate': config.recalibrate_timeout,
    }
    invalid = [name for name, item in positive.items()
               if not math.isfinite(item) or item <= 0.0]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    if config.control_period >= config.command_timeout:
        raise ValueError('control.period must be shorter than command_timeout')
    if config.publication_period >= config.odom_stale_timeout:
        raise ValueError('publication.period must be shorter than safety.odom_stale_timeout')
    if 2.0 * config.loaded_footprint.radius >= min(config.field_length, config.field_width):
        raise ValueError('robot footprint does not fit inside the field')
    if not config.loaded_footprint.contains(config.empty_footprint):
        raise ValueError('the loaded footprint must contain the empty one')
    if not is_pose_within_field(
        config.start_pose, config.field_length, config.field_width,
        config.footprint_radius,
    ):
        raise ValueError('configured starting pose is outside field bounds')
    if config.dock_offset >= config.footprint_radius:
        raise ValueError('robot.dock_offset must stay inside the footprint radius')
