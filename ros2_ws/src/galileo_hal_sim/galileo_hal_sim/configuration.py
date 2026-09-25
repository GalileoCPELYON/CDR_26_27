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

"""Startup-only parameter assembly and validation for the simulation HAL."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable, Mapping, Tuple

from galileo_config.geometry import is_pose_within_field, Pose
from galileo_hal_sim.controller import ControllerConfig
from galileo_hal_sim.odometry import OdometryErrorModel
from galileo_hal_sim.recalibration import (
    approach_controller_config,
    RecalibrationConfig,
    validate_config as validate_recalibration_config,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy


WALL_NAMES = ('north', 'south', 'east', 'west')
FLOAT_PARAMETERS = (
    'field.length_x', 'field.width_y', 'robot.footprint_radius',
    'robot.bumper_offset', 'start_pose.x', 'start_pose.y', 'start_pose.theta',
    'start_pose.position_bound', 'start_pose.heading_bound',
    'control.period', 'control.feedback_period', 'control.v_max', 'control.w_max',
    'control.v_min', 'control.w_min', 'control.k_lin', 'control.k_ang',
    'control.linear_accel_max', 'control.angular_accel_max',
    'control.translation_heading_w_max', 'control.dist_tolerance',
    'control.angle_tolerance', 'odometry.distance_scale',
    'odometry.heading_drift_rate', 'safety.odom_stale_timeout',
    'command_timeout', 'safety.stall_window',
    'safety.min_linear_progress', 'safety.min_angular_progress',
    'recalibrate.approach_speed', 'recalibrate.contact_window',
    'recalibrate.contact_progress', 'recalibrate.contact_margin',
    'recalibrate.max_approach', 'recalibrate.max_contact_error',
    'recalibrate.max_heading_error', 'timeout.rotate', 'timeout.translate',
    'timeout.go_to_pose', 'timeout.recalibrate',
)


@dataclass(frozen=True)
class HalConfiguration:
    """Validated startup configuration consumed by the ROS adapter."""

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
    control_period: float
    feedback_period: float
    odom_stale_timeout: float
    command_timeout: float
    rotate_timeout: float
    translate_timeout: float
    goto_timeout: float
    recalibrate_timeout: float
    error_model: OdometryErrorModel
    controller: ControllerConfig
    recalibration: RecalibrationConfig

    @property
    def approach_controller(self) -> ControllerConfig:
        return approach_controller_config(self.controller, self.recalibration)


def declare_parameters(node: Any) -> None:
    """Declare every startup input read-only, with neutral fallback values."""
    descriptor = ParameterDescriptor(
        read_only=True,
        description='Loaded at startup; restart the node to apply a new value.',
    )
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
    controller = ControllerConfig(
        v_max=float(value('control.v_max')),
        w_max=float(value('control.w_max')),
        v_min=float(value('control.v_min')),
        w_min=float(value('control.w_min')),
        k_lin=float(value('control.k_lin')),
        k_ang=float(value('control.k_ang')),
        linear_accel_max=float(value('control.linear_accel_max')),
        angular_accel_max=float(value('control.angular_accel_max')),
        translation_heading_w_max=float(value('control.translation_heading_w_max')),
        dist_tolerance=float(value('control.dist_tolerance')),
        angle_tolerance=float(value('control.angle_tolerance')),
        stall_window=float(value('safety.stall_window')),
        min_linear_progress=float(value('safety.min_linear_progress')),
        min_angular_progress=float(value('safety.min_angular_progress')),
    )
    recalibration = RecalibrationConfig(
        approach_speed=float(value('recalibrate.approach_speed')),
        contact_window=float(value('recalibrate.contact_window')),
        contact_progress=float(value('recalibrate.contact_progress')),
        contact_margin=float(value('recalibrate.contact_margin')),
        max_approach=float(value('recalibrate.max_approach')),
        max_contact_error=float(value('recalibrate.max_contact_error')),
        max_heading_error=float(value('recalibrate.max_heading_error')),
    )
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
        error_model=OdometryErrorModel(
            distance_scale=float(value('odometry.distance_scale')),
            heading_drift_rate=float(value('odometry.heading_drift_rate')),
        ),
        controller=controller,
        recalibration=recalibration,
    )
    validate_configuration(config)
    return config


def validate_configuration(config: HalConfiguration) -> None:
    """Reject cross-parameter combinations that would weaken the HAL."""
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
        'odometry.distance_scale': config.error_model.distance_scale,
        'timeout.rotate': config.rotate_timeout,
        'timeout.translate': config.translate_timeout,
        'timeout.go_to_pose': config.goto_timeout,
        'timeout.recalibrate': config.recalibrate_timeout,
        'control.v_max': config.controller.v_max,
        'control.w_max': config.controller.w_max,
        'control.k_lin': config.controller.k_lin,
        'control.k_ang': config.controller.k_ang,
        'control.linear_accel_max': config.controller.linear_accel_max,
        'control.angular_accel_max': config.controller.angular_accel_max,
        'control.translation_heading_w_max': config.controller.translation_heading_w_max,
        'control.dist_tolerance': config.controller.dist_tolerance,
        'control.angle_tolerance': config.controller.angle_tolerance,
        'safety.stall_window': config.controller.stall_window,
        'safety.min_linear_progress': config.controller.min_linear_progress,
        'safety.min_angular_progress': config.controller.min_angular_progress,
    }
    invalid = [name for name, item in positive.items()
               if not math.isfinite(item) or item <= 0.0]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    finite = {
        'control.v_min': config.controller.v_min,
        'control.w_min': config.controller.w_min,
        'odometry.heading_drift_rate': config.error_model.heading_drift_rate,
    }
    invalid = [name for name, item in finite.items() if not math.isfinite(item)]
    if invalid:
        raise ValueError(f"parameters must be finite: {', '.join(invalid)}")
    if not 0.0 <= config.controller.v_min <= config.controller.v_max:
        raise ValueError('control.v_min must be between zero and control.v_max')
    if not 0.0 <= config.controller.w_min <= config.controller.w_max:
        raise ValueError('control.w_min must be between zero and control.w_max')
    if config.control_period >= config.command_timeout:
        raise ValueError('control.period must be shorter than command_timeout')
    if config.controller.translation_heading_w_max > config.controller.w_max:
        raise ValueError('translation heading correction must not exceed control.w_max')
    if 2.0 * config.footprint_radius >= min(config.field_length, config.field_width):
        raise ValueError('robot footprint does not fit inside the field')
    if not is_pose_within_field(
        config.start_pose, config.field_length, config.field_width,
        config.footprint_radius,
    ):
        raise ValueError('configured starting pose is outside field bounds')
    if config.bumper_offset >= config.footprint_radius:
        raise ValueError('robot.bumper_offset must stay inside the footprint radius')
    validate_recalibration_config(config.recalibration)
