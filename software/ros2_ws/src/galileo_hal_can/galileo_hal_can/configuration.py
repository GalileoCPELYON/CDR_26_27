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

"""Startup parameters of the links to the boards, and nothing of the contract."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable

from galileo_hal_core.configuration import read_only_descriptor


FLOAT_PARAMETERS = (
    'can.link_timeout', 'can.reply_timeout', 'can.heartbeat_timeout', 'can.grant_margin',
)


@dataclass(frozen=True)
class CanSettings:
    """How the Pi talks to the motor board; what the board does is its own."""

    channel: str
    # Time for the board to answer link_open and send its identity and profile.
    link_timeout: float
    # Wait for one answer before a command is sent again, and how many times.
    reply_timeout: float
    attempts: int
    # Silence after which the board counts as lost.
    heartbeat_timeout: float
    # Deducted from every grant: the board counts from reception, after the bus.
    grant_margin: float


def declare_parameters(node: Any) -> None:
    """Declare every link input read-only, with neutral fallbacks."""
    descriptor = read_only_descriptor()
    node.declare_parameter('can.channel', '', descriptor)
    node.declare_parameter('can.attempts', 0, descriptor)
    for name in FLOAT_PARAMETERS:
        node.declare_parameter(name, 0.0, descriptor)


def load_settings(value: Callable[[str], Any]) -> CanSettings:
    """Assemble and validate the link settings."""
    settings = CanSettings(
        channel=str(value('can.channel')),
        link_timeout=float(value('can.link_timeout')),
        reply_timeout=float(value('can.reply_timeout')),
        attempts=int(value('can.attempts')),
        heartbeat_timeout=float(value('can.heartbeat_timeout')),
        grant_margin=float(value('can.grant_margin')),
    )
    if not settings.channel:
        raise ValueError('can.channel must name the SocketCAN interface, or sim:<bus>')
    positive = {
        'can.link_timeout': settings.link_timeout,
        'can.reply_timeout': settings.reply_timeout,
        'can.heartbeat_timeout': settings.heartbeat_timeout,
    }
    invalid = [name for name, item in positive.items()
               if not math.isfinite(item) or item <= 0.0]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    if settings.attempts < 1:
        raise ValueError('can.attempts must be at least 1')
    if not math.isfinite(settings.grant_margin) or settings.grant_margin < 0.0:
        raise ValueError('can.grant_margin must not be negative')
    return settings


LINK_FLOAT_PARAMETERS = ('can.link_timeout', 'can.reply_timeout', 'can.heartbeat_timeout')


@dataclass(frozen=True)
class LinkSettings:
    """How the Pi talks to the actuator board (ADR-069): its set-points need no retries."""

    channel: str
    # Time for the board to answer actuators_link_open and send its identity.
    link_timeout: float
    # Wait for the answer before actuators_link_open is sent again.
    reply_timeout: float
    # Silence after which the board counts as lost.
    heartbeat_timeout: float


def declare_link_parameters(node: Any) -> None:
    """Declare the actuator board's link inputs read-only, with neutral fallbacks."""
    descriptor = read_only_descriptor()
    node.declare_parameter('can.channel', '', descriptor)
    for name in LINK_FLOAT_PARAMETERS:
        node.declare_parameter(name, 0.0, descriptor)


def load_link_settings(value: Callable[[str], Any]) -> LinkSettings:
    """Assemble and validate the actuator board's link settings."""
    settings = LinkSettings(
        channel=str(value('can.channel')),
        link_timeout=float(value('can.link_timeout')),
        reply_timeout=float(value('can.reply_timeout')),
        heartbeat_timeout=float(value('can.heartbeat_timeout')),
    )
    if not settings.channel:
        raise ValueError('can.channel must name the SocketCAN interface')
    invalid = [name for name in LINK_FLOAT_PARAMETERS
               if not math.isfinite(float(value(name))) or float(value(name)) <= 0.0]
    if invalid:
        raise ValueError(f"parameters must be positive: {', '.join(invalid)}")
    return settings
