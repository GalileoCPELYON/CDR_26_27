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

"""The startup check accepts a HAL that is up, even one already moving."""

from galileo_hal_core.readiness_node import came_up
from galileo_interfaces.msg import HalStatus


def _status(state: int) -> HalStatus:
    status = HalStatus()
    status.state = state
    return status


def test_a_ready_or_busy_hal_has_come_up() -> None:
    # A test or a strategy may send the first goal before the check spins:
    # BUSY then hides READY, yet it proves every action server exists.
    assert came_up(_status(HalStatus.READY))
    assert came_up(_status(HalStatus.BUSY))


def test_anything_else_has_not() -> None:
    assert not came_up(None)
    for state in (HalStatus.INITIALIZING, HalStatus.DEGRADED, HalStatus.ESTOPPED,
                  HalStatus.FAULT):
        assert not came_up(_status(state)), state
