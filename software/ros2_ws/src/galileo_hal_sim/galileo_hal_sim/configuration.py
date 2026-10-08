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

"""Startup parameters of the emulated motor board, and nothing of the contract."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable

from galileo_hal_core.configuration import read_only_descriptor
from galileo_hal_sim.controller import ControllerConfig
from galileo_hal_sim.odometry import OdometryErrorModel
from galileo_hal_sim.recalibration import (
    approach_controller_config,
    RecalibrationConfig,
    validate_config as validate_recalibration_config,
)


FLOAT_PARAMETERS = (
    'control.v_max', 'control.w_max', 'control.v_min', 'control.w_min',
    'control.k_lin', 'control.k_ang', 'control.linear_accel_max',
    'control.angular_accel_max', 'control.translation_heading_w_max',
    'control.dist_tolerance', 'control.angle_tolerance',
    'odometry.distance_scale', 'odometry.heading_drift_rate',
    'safety.stall_window', 'safety.min_linear_progress', 'safety.min_angular_progress',
    'recalibrate.approach_speed', 'recalibrate.contact_window',
    'recalibrate.contact_progress', 'recalibrate.contact_margin',
    'recalibrate.max_approach', 'recalibrate.max_contact_error',
    'recalibrate.max_heading_error',
)


@dataclass(frozen=True)
class SimConfiguration:
    """What the G473 firmware will own on the robot, emulated here."""

    error_model: OdometryErrorModel
    controller: ControllerConfig
    recalibration: RecalibrationConfig

    @property
    def approach_controller(self) -> ControllerConfig:
        return approach_controller_config(self.controller, self.recalibration)


def declare_parameters(node: Any) -> None:
    """Declare every emulated-board input read-only, with neutral fallbacks."""
    descriptor = read_only_descriptor()
    for name in FLOAT_PARAMETERS:
        node.declare_parameter(name, 0.0, descriptor)


def load_configuration(value: Callable[[str], Any]) -> SimConfiguration:
    """Assemble and validate one immutable configuration snapshot."""
    config = SimConfiguration(
        error_model=OdometryErrorModel(
            distance_scale=float(value('odometry.distance_scale')),
            heading_drift_rate=float(value('odometry.heading_drift_rate')),
        ),
        controller=ControllerConfig(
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
        ),
        recalibration=RecalibrationConfig(
            approach_speed=float(value('recalibrate.approach_speed')),
            contact_window=float(value('recalibrate.contact_window')),
            contact_progress=float(value('recalibrate.contact_progress')),
            contact_margin=float(value('recalibrate.contact_margin')),
            max_approach=float(value('recalibrate.max_approach')),
            max_contact_error=float(value('recalibrate.max_contact_error')),
            max_heading_error=float(value('recalibrate.max_heading_error')),
        ),
    )
    validate_configuration(config)
    return config


def validate_configuration(config: SimConfiguration) -> None:
    """Reject cross-parameter combinations that would weaken the emulation."""
    controller = config.controller
    positive = {
        'odometry.distance_scale': config.error_model.distance_scale,
        'control.v_max': controller.v_max,
        'control.w_max': controller.w_max,
        'control.k_lin': controller.k_lin,
        'control.k_ang': controller.k_ang,
        'control.linear_accel_max': controller.linear_accel_max,
        'control.angular_accel_max': controller.angular_accel_max,
        'control.translation_heading_w_max': controller.translation_heading_w_max,
        'control.dist_tolerance': controller.dist_tolerance,
        'control.angle_tolerance': controller.angle_tolerance,
        'safety.stall_window': controller.stall_window,
        'safety.min_linear_progress': controller.min_linear_progress,
        'safety.min_angular_progress': controller.min_angular_progress,
    }
    invalid = [name for name, item in positive.items()
               if not math.isfinite(item) or item <= 0.0]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    finite = {
        'control.v_min': controller.v_min,
        'control.w_min': controller.w_min,
        'odometry.heading_drift_rate': config.error_model.heading_drift_rate,
    }
    invalid = [name for name, item in finite.items() if not math.isfinite(item)]
    if invalid:
        raise ValueError(f"parameters must be finite: {', '.join(invalid)}")
    if not 0.0 <= controller.v_min <= controller.v_max:
        raise ValueError('control.v_min must be between zero and control.v_max')
    if not 0.0 <= controller.w_min <= controller.w_max:
        raise ValueError('control.w_min must be between zero and control.w_max')
    if controller.translation_heading_w_max > controller.w_max:
        raise ValueError('translation heading correction must not exceed control.w_max')
    validate_recalibration_config(config.recalibration)
