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

"""Pure wall-recalibration logic: budget, verdict and pose correction."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import math

from galileo_config.geometry import compose_pose, inverse_pose, normalize_angle, Pose
from galileo_config.walls import WallContact
from galileo_hal_sim.controller import ControllerConfig
from galileo_interfaces.msg import MotionOutcome


@dataclass(frozen=True)
class RecalibrationConfig:
    """Backend-owned docking profile."""

    # ADR-018 keeps this out of the goal: the approach speed and the contact
    # threshold belong to whoever closes the motor loop. These are the
    # simulation values; the G474 firmware will own its own equivalents.
    approach_speed: float
    contact_window: float
    contact_progress: float
    contact_margin: float
    max_approach: float
    max_contact_error: float = 0.12
    max_heading_error: float = 0.15


class ContactVerdict(Enum):
    """What the approach phase established about the wall."""

    INFERRED = 'inferred'
    UNCONFIRMED = 'unconfirmed'
    NO_CONTACT = 'no_contact'
    PROPAGATE = 'propagate'


def approach_controller_config(
    base: ControllerConfig,
    config: RecalibrationConfig,
) -> ControllerConfig:
    """Derive the docking controller from the shared motion controller."""
    # Same control law, slower and more sensitive: contact must be recognised
    # from a short absence of progress, not from the coarse stall window that
    # exists to catch an obstacle mid-match.
    return replace(
        base,
        v_max=config.approach_speed,
        v_min=min(base.v_min, config.approach_speed),
        stall_window=config.contact_window,
        min_linear_progress=config.contact_progress,
    )


def is_within_reach(
    pose: Pose,
    contact: WallContact,
    config: RecalibrationConfig,
) -> bool:
    """Return whether the wall is close enough to dock against it honestly."""
    # A long blind push at contact speed crosses ground the robot cannot see
    # and costs match time; the strategy layer is expected to navigate near the
    # edge first, then square up.
    return contact.remaining_approach(pose) <= config.max_approach


def approach_distance(
    pose: Pose,
    contact: WallContact,
    config: RecalibrationConfig,
) -> float:
    """Return the travel budget to command toward the wall."""
    # The margin is what makes the primitive work at all: the robot commands
    # the distance it *believes* separates it from the wall, and that belief is
    # exactly what has drifted.
    return contact.remaining_approach(pose) + config.contact_margin


def classify_approach(approach_code: int, plausible: bool = False) -> ContactVerdict:
    """Read the docking translation as a statement about the wall."""
    # Loss of progress establishes an obstruction, never its identity.
    # Only the configured docking envelope permits a sensorless inference.
    if approach_code == MotionOutcome.BLOCKED:
        return ContactVerdict.INFERRED if plausible else ContactVerdict.UNCONFIRMED
    if approach_code == MotionOutcome.SUCCEEDED:
        return ContactVerdict.NO_CONTACT
    return ContactVerdict.PROPAGATE


def plausible_contact(pose: Pose, contact: WallContact, config: RecalibrationConfig) -> bool:
    """Reject an early or off-angle stall; plausibility is not identification."""
    return (
        abs(contact.measured(pose) - contact.coordinate) <= config.max_contact_error
        and abs(normalize_angle(pose.theta - contact.heading)) <= config.max_heading_error
    )


def corrected_map_from_odom(
    map_from_odom: Pose,
    odom_from_base: Pose,
    contact: WallContact,
) -> Pose:
    """Return the table correction that places the robot on the wall."""
    # The whole correction lands in map -> odom; the continuous
    # odom -> base_footprint estimate is never rewritten (ADR-012).
    believed = compose_pose(map_from_odom, odom_from_base)
    return compose_pose(
        contact.corrected(believed),
        inverse_pose(odom_from_base),
    )


def validate_config(config: RecalibrationConfig) -> None:
    """Reject a docking profile that could not detect a contact."""
    positive = {
        'recalibrate.approach_speed': config.approach_speed,
        'recalibrate.contact_window': config.contact_window,
        'recalibrate.contact_progress': config.contact_progress,
        'recalibrate.contact_margin': config.contact_margin,
        'recalibrate.max_approach': config.max_approach,
        'recalibrate.max_contact_error': config.max_contact_error,
        'recalibrate.max_heading_error': config.max_heading_error,
    }
    invalid = [
        name
        for name, value in positive.items()
        if not math.isfinite(value) or value <= 0.0
    ]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    if config.max_contact_error >= config.max_approach:
        raise ValueError('contact error window must be smaller than the approach budget')
    # Below this ratio a moving robot fails to travel its own progress
    # threshold within the window, so free travel would be read as contact.
    travelled = config.approach_speed * config.contact_window
    if travelled <= 2.0 * config.contact_progress:
        raise ValueError(
            'recalibrate.contact_progress is too large for the configured '
            'approach speed and window: a free approach would be reported as '
            'a wall contact'
        )
