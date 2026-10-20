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

"""The independent command watchdog below the simulation HAL."""

import time
from types import SimpleNamespace
from typing import Any

from galileo_hal_sim.watchdog_node import CommandWatchdog
from galileo_interfaces.msg import DriveCommand


def test_delayed_or_old_session_commands_cannot_restart_the_drive() -> None:
    outputs = []
    node: Any = SimpleNamespace(
        _timeout=0.15, _session='', _sequence=-1, _retired_sessions=set(),
        _publisher=SimpleNamespace(publish=lambda m: outputs.append(m.linear.x)),
        _publish_stop=lambda: outputs.append(0.0),
    )
    message = DriveCommand()
    message.session_id = 'first'
    message.sequence = 1
    message.valid_until = time.monotonic() + 0.1
    message.linear = 0.4
    CommandWatchdog._on_command(node, message)
    assert outputs[-1] == 0.4
    message.sequence = 2
    message.valid_until = time.monotonic() - 1.0
    CommandWatchdog._on_command(node, message)
    assert outputs[-1] == 0.0
    assert node._deadline < time.monotonic()
    message.session_id = 'second'
    message.sequence = 1
    message.linear = 0.0
    message.valid_until = time.monotonic() + 0.1
    CommandWatchdog._on_command(node, message)
    message.session_id = 'first'
    message.sequence = 3
    message.linear = 0.4
    CommandWatchdog._on_command(node, message)
    assert outputs[-1] == 0.0
    assert node._session == 'second'


def test_expiry_stops_the_drive_before_warning() -> None:
    events = []
    node: Any = SimpleNamespace(
        _timeout=0.15, _deadline=time.monotonic() - 0.01, _expired=False,
        _last_command_nonzero=True,
        _publish_stop=lambda: events.append('stop'),
        get_logger=lambda: SimpleNamespace(warning=lambda _: events.append('warning')),
    )
    CommandWatchdog._stop_when_expired(node)
    assert events == ['stop', 'warning']
    CommandWatchdog._stop_when_expired(node)
    assert events == ['stop', 'warning', 'stop']
