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

"""Pure supervision rules of an active motion, without ROS."""

from __future__ import annotations

from enum import Enum

from galileo_interfaces.msg import MotionOutcome


class SafetyStop(Enum):
    """Safety condition which must terminate an active motion."""

    NONE = 'none'
    CANCELED = 'canceled'
    ESTOPPED = 'estopped'
    ODOM_STALE = 'odom_stale'


class Terminal(Enum):
    """ROS status a goal ends with."""

    SUCCEEDED = 'succeeded'
    CANCELED = 'canceled'
    ABORTED = 'aborted'


def evaluate_motion_safety(
    cancel_requested: bool,
    estop_active: bool,
    estop_generation_changed: bool,
    odom_age: float,
    odom_stale_timeout: float,
) -> SafetyStop:
    """Apply safety termination precedence."""
    if cancel_requested:
        return SafetyStop.CANCELED
    if estop_active or estop_generation_changed:
        return SafetyStop.ESTOPPED
    if odom_age > odom_stale_timeout:
        return SafetyStop.ODOM_STALE
    return SafetyStop.NONE


def terminal_state(code: int) -> Terminal:
    """Return the ROS status matching an outcome, so the two never disagree."""
    # ADR-023: a consumer distrusts a SUCCEEDED the ROS status contradicts.
    if code in (MotionOutcome.SUCCEEDED, MotionOutcome.CONTACT_INFERRED,
                MotionOutcome.CONTACT_CONFIRMED):
        return Terminal.SUCCEEDED
    if code == MotionOutcome.CANCELED:
        return Terminal.CANCELED
    return Terminal.ABORTED
