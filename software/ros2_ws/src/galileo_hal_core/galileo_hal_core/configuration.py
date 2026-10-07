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
from typing import Any, Callable, Mapping, Tuple

from galileo_config.geometry import is_pose_within_field, Pose
from rcl_interfaces.msg import ParameterDescriptor
import rclpy


WALL_NAMES = ('north', 'south', 'east', 'west')
FLOAT_PARAMETERS = (
    'field.length_x', 'field.width_y', 'robot.footprint_radius',
    'robot.bumper_offset', 'start_pose.x', 'start_pose.y', 'start_pose.theta',
    'start_pose.position_bound', 'start_pose.heading_bound',
    'control.period', 'control.feedback_period', 'safety.odom_stale_timeout',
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
    footprint_radius: float
    bumper_offset: float
    start_pose: Pose
    # Envelope the HAL boots with around start_pose: only whoever put the
    # robot there can vouch for it (ADR-029).
    start_position_bound: float
    start_heading_bound: float
    # Supervision period of an active motion and of the public pose.
    control_period: float
    feedback_period: float
    odom_stale_timeout: float
    command_timeout: float
    rotate_timeout: float
    translate_timeout: float
    goto_timeout: float
    recalibrate_timeout: float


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
    ):
        node.declare_parameter(name, default, descriptor)
    for name in FLOAT_PARAMETERS:
        node.declare_parameter(name, 0.0, descriptor)
    for wall in WALL_NAMES:
        node.declare_parameter(f'docking.{wall}.min', 0.0, descriptor)
        node.declare_parameter(f'docking.{wall}.max', 0.0, descriptor)


def load_configuration(value: Callable[[str], Any]) -> HalConfiguration:
    """Assemble and validate one immutable configuration snapshot."""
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
        footprint_radius=float(value('robot.footprint_radius')),
        bumper_offset=float(value('robot.bumper_offset')),
        start_pose=Pose(*(float(value(f'start_pose.{axis}')) for axis in ('x', 'y', 'theta'))),
        start_position_bound=float(value('start_pose.position_bound')),
        start_heading_bound=float(value('start_pose.heading_bound')),
        control_period=float(value('control.period')),
        feedback_period=float(value('control.feedback_period')),
        odom_stale_timeout=float(value('safety.odom_stale_timeout')),
        command_timeout=float(value('command_timeout')),
        rotate_timeout=float(value('timeout.rotate')),
        translate_timeout=float(value('timeout.translate')),
        goto_timeout=float(value('timeout.go_to_pose')),
        recalibrate_timeout=float(value('timeout.recalibrate')),
    )
    validate_configuration(config)
    return config


def validate_configuration(config: HalConfiguration) -> None:
    """Reject cross-parameter combinations that would weaken the contract."""
    positive = {
        'field.length_x': config.field_length,
        'field.width_y': config.field_width,
        'robot footprint radius': config.footprint_radius,
        'robot.bumper_offset': config.bumper_offset,
        'start_pose.position_bound': config.start_position_bound,
        'start_pose.heading_bound': config.start_heading_bound,
        'control.period': config.control_period,
        'control.feedback_period': config.feedback_period,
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
    if 2.0 * config.footprint_radius >= min(config.field_length, config.field_width):
        raise ValueError('robot footprint does not fit inside the field')
    if not is_pose_within_field(
        config.start_pose, config.field_length, config.field_width,
        config.footprint_radius,
    ):
        raise ValueError('configured starting pose is outside field bounds')
    if config.bumper_offset >= config.footprint_radius:
        raise ValueError('robot.bumper_offset must stay inside the footprint radius')
