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

"""The envelope a contact is judged against is the one just before its correction."""

import asyncio
import threading
from types import SimpleNamespace
from typing import Any

from galileo_config.walls import Wall
from galileo_interfaces.msg import LocalizationState, MotionOutcome
from galileo_localization.sequence import ConsistencyConfig
from galileo_localization.start_calibration_node import StartCalibration

CONFIG = ConsistencyConfig(
    placement_position_bound=0.03,
    placement_heading_bound=0.05,
    position_margin=0.02,
    heading_margin=0.02,
    heading_agreement=0.05,
)


def _state(revision: int, second: int, bound: float) -> LocalizationState:
    """Build one published state of session `s`."""
    state = LocalizationState()
    state.session_id, state.correction_revision = 's', revision
    state.stamp.sec = second
    state.pose.x, state.pose.y = 0.5, 1.0
    state.error_bound_x = state.error_bound_y = bound
    state.error_bound_theta = bound
    return state


async def _nothing(*_: Any) -> None:
    """Stand in for a lease request that succeeds."""


def test_the_envelope_grown_during_the_approach_judges_the_contact() -> None:
    captured = _state(1, 1, 0.02)
    # The envelope grows with the path driven toward the wall, at the same
    # revision, until the contact correction moves to the next one.
    grown = _state(1, 2, 0.05)
    corrected = _state(2, 3, 0.05)
    node: Any = SimpleNamespace(
        _pose_lock=threading.Lock(), _localization=None, _superseded=None,
        _pose_received=0.0, _seconds=StartCalibration._seconds, _consistency=CONFIG,
        _recalibrate=None, _acquire=_nothing, _release=_nothing,
        _require_state=lambda: captured,
    )
    StartCalibration._on_localization(node, captured)

    async def delegate(*_: Any) -> Any:
        StartCalibration._on_localization(node, grown)
        StartCalibration._on_localization(node, corrected)
        return MotionOutcome.CONTACT_INFERRED, '', SimpleNamespace(correction_revision=2)

    async def await_revision(*_: Any) -> LocalizationState:
        return corrected

    node._delegate, node._await_revision = delegate, await_revision
    run: Any = SimpleNamespace(lease='lease')
    envelope, after, _ = asyncio.run(StartCalibration._dock(node, run, Wall.WEST, False))
    assert after is corrected
    assert envelope.bound_x == 0.05 and envelope.bound_theta == 0.05
