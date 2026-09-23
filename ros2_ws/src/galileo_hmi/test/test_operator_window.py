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

"""Offscreen check that each touch reaches the right request."""

from dataclasses import replace
import os
from typing import List, Tuple

from galileo_hmi.operator_window import OperatorWindow
from galileo_hmi.screen_model import (
    HAL_READY,
    Phase,
    Placement,
    present,
    RobotState,
    SequenceState,
    Side,
)
import pytest
from python_qt_binding.QtWidgets import QApplication

READY = RobotState(
    hal_state=HAL_READY, session_id='s', pose=(0.22, 0.22, 0.0),
    bounds=(0.04, 0.04, 0.1), pose_valid=True, calibration_available=True,
)


@pytest.fixture(scope='session')
def application() -> QApplication:
    """Keep one application alive: its destruction deletes every widget."""
    # Read when the application is created: CI and containers have no display.
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    return QApplication.instance() or QApplication([])


@pytest.fixture
def screen(application: QApplication) -> Tuple[OperatorWindow, List[object]]:
    """Build the window with recording callbacks."""
    calls: List[object] = []
    window = OperatorWindow(
        lambda side, placement: calls.append((side, placement)),
        lambda: calls.append('cancel'),
        lambda engage: calls.append(('estop', engage)),
        lambda side: calls.append(('side', side)),
        lambda side: calls.append(('reset', side)),
    )
    return window, calls


def test_calibrate_sends_the_selected_colour_from_the_corner(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, calls = screen
    window.render(present(READY, SequenceState(), window.side))
    window.blue.click()
    window.calibrate.click()
    assert calls == [('side', Side.BLUE), (Side.BLUE, Placement.PLACED_AT_CORNER)]


def test_disabled_buttons_send_nothing(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, calls = screen
    window.render(present(RobotState(), SequenceState(), window.side))
    for button in (window.calibrate, window.relaunch, window.cancel):
        button.click()
    assert calls == []


def test_relaunch_and_cancel_follow_the_view(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, calls = screen
    done = SequenceState(phase=Phase.SUCCEEDED, outcome_code=1, session_id='s')
    window.render(present(READY, done, window.side))
    window.relaunch.click()
    running = SequenceState(phase=Phase.RUNNING, session_id='s')
    window.render(present(READY, running, window.side))
    window.cancel.click()
    assert calls == [(Side.YELLOW, Placement.KEEP_ESTIMATE), 'cancel']


def test_the_stop_button_engages_then_rearms(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, calls = screen
    window.render(present(READY, SequenceState(), window.side))
    assert window.stop.text() == 'ARRÊT'
    window.stop.click()
    window.render(present(replace(READY, estop_active=True), SequenceState(), window.side))
    window.stop.click()
    assert calls == [('estop', True), ('estop', False)]


def test_reset_is_always_offered_and_carries_the_colour(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, calls = screen
    running = SequenceState(phase=Phase.RUNNING, session_id='s')
    window.render(present(READY, running, window.side))
    window.reset.click()
    assert calls == [('reset', Side.YELLOW)]


def test_rendering_never_changes_team_by_itself(
    application: QApplication,
) -> None:
    calls: List[object] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None,
        lambda side: calls.append(side), lambda _: None, initial_side=Side.BLUE,
    )
    window.render(present(READY, SequenceState(), window.side))
    assert window.side is Side.BLUE
    assert calls == []
