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
import math
import os
from typing import List, Tuple

from galileo_config import installed_config_paths, load_project_config, Pose
from galileo_hmi import theme
from galileo_hmi.operator_window import OperatorWindow
from galileo_hmi.pages import Page
from galileo_hmi.screen_model import (
    ActuatorReading,
    HAL_READY,
    MatchAction,
    MatchInfo,
    MatchPhase,
    Phase,
    Placement,
    present,
    RobotState,
    ScanSnapshot,
    SequenceState,
    Side,
    ToolState,
)
from galileo_hmi.table_view import fit_table, scan_points
import pytest
from python_qt_binding.QtGui import QColor, QPalette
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


def test_the_table_fits_whole_and_keeps_its_proportions() -> None:
    scale, left, top = fit_table(412.0, 400.0, 3.0, 2.0)
    assert scale == pytest.approx(400.0 / 3.0)
    assert left == pytest.approx(6.0)
    assert top == pytest.approx((400.0 - 2.0 * scale) / 2.0)


def test_the_table_view_draws_the_published_estimate(
    application: QApplication,
) -> None:
    config = load_project_config(*installed_config_paths())
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None,
        lambda _: None, config=config,
    )
    assert window.table is not None
    window.resize(800, 480)
    window.render(present(READY, SequenceState(), window.side))
    assert window.table.estimate == READY.pose
    # Table y points up on screen: the south edge is drawn below the north one.
    south = window.table.to_widget(1.5, 0.0)
    north = window.table.to_widget(1.5, config.field.width_y)
    assert south.y() > north.y()
    window.table.grab()
    window.render(present(RobotState(), SequenceState(), window.side))
    assert window.table.estimate is None
    window.table.grab()


def test_scan_returns_land_where_the_robot_believes_it_looks() -> None:
    scan = ScanSnapshot(
        angle_min=0.0, angle_increment=math.pi / 2.0, range_min=0.05, range_max=12.0,
        ranges=(1.0, 0.5, math.inf, 0.01, 20.0),
    )
    # Facing +y: the first beam looks north, the second west. Out-of-range and
    # infinite returns are no obstacle and are not drawn.
    points = scan_points((1.0, 1.0, math.pi / 2.0), Pose(0.0, 0.0, 0.0), scan)
    assert points == [pytest.approx((1.0, 2.0)), pytest.approx((0.5, 1.0))]
    shifted = scan_points((1.0, 1.0, 0.0), Pose(0.1, 0.0, math.pi), scan)
    assert shifted[0] == pytest.approx((0.1, 1.0))


def test_a_scan_is_only_shown_with_a_pose(application: QApplication) -> None:
    scan = ScanSnapshot(0.0, 0.1, 0.05, 12.0, (1.0,))
    assert present(replace(READY, scan=scan), SequenceState(), Side.YELLOW).scan == scan
    unknown = replace(RobotState(), scan=scan)
    assert present(unknown, SequenceState(), Side.YELLOW).scan is None


def test_the_match_button_sends_the_action_of_the_view(application: QApplication) -> None:
    actions: List[object] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        match_action=actions.append,
    )
    armed = MatchInfo(MatchPhase.ARMED, Side.BLUE, 100.0)
    window.render(present(
        replace(READY, match=armed, sim_start_cord=True), SequenceState(), window.side,
    ))
    assert window.side is Side.BLUE, 'the side follows the match'
    assert window.match.text() == 'Tirer la tirette (simulation)'
    window.match.click()
    assert actions == [MatchAction.PULL_CORD]
    assert not window.reset.isEnabled() and not window.calibrate.isEnabled()


def test_picking_a_strategy_asks_the_engine(application: QApplication) -> None:
    picked: List[str] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        select_strategy=picked.append,
    )
    robot = replace(READY, strategies=('coupe', 'demo'), strategy='demo')
    window.render(present(robot, SequenceState(), window.side))
    demo = window.strategy_buttons['demo']
    assert demo.isChecked() and demo.isEnabled()
    assert picked == [], 'rendering never picks a strategy'
    window.strategy_buttons['coupe'].click()
    assert picked == ['coupe']
    # The list follows the engine, without asking it anything.
    window.render(present(replace(robot, strategies=('demo',)), SequenceState(), window.side))
    assert list(window.strategy_buttons) == ['demo'] and picked == ['coupe']


def test_the_overlay_toggle_only_changes_the_display(application: QApplication) -> None:
    config = load_project_config(*installed_config_paths())
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        config=config,
    )
    window.go_to(Page.MAP)
    assert window.table is not None and not window.table.overlay_visible
    robot = replace(
        READY, yellow_places=(('start', (0.25, 1.0, 0.0)), ('pile', (1.0, 1.4, 0.0))),
        route=('pile', 'start'),
    )
    window.render(present(robot, SequenceState(), window.side))
    window.overlay.click()
    assert window.table.overlay_visible
    window.table.grab()
    window.overlay.click()
    assert not window.table.overlay_visible


def test_the_strategy_page_always_draws_the_route(application: QApplication) -> None:
    config = load_project_config(*installed_config_paths())
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        config=config,
    )
    window.go_to(Page.STRATEGY)
    assert window.table is not None and window.table.overlay_visible
    assert window.table.parent() is window.pages.currentWidget()
    window.go_to(Page.MAP)
    assert not window.table.overlay_visible, 'the map keeps the operator’s choice'


def test_the_rail_opens_pages_and_next_follows_the_order(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, calls = screen
    window.render(present(READY, SequenceState(), window.side))
    assert window.page is Page.COLOUR
    assert window.entries[Page.COLOUR].property('current')
    window.entries[Page.TOOLS].click()
    assert window.page is Page.TOOLS and window.title.text() == 'Outils'
    assert not window.entries[Page.COLOUR].property('current')
    window.entries[Page.COLOUR].click()
    for expected in (Page.STRATEGY, Page.CALIBRATION):
        window._next[window.page].click()
        assert window.page is expected
    assert window.pages.currentWidget() is window._page_widgets[Page.CALIBRATION]
    assert calls == [], 'moving between pages asks nothing of the robot'


def test_the_rail_shows_each_step_state(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, _ = screen
    done = SequenceState(phase=Phase.SUCCEEDED, outcome_code=1, session_id='s')
    preparing = replace(READY, match=MatchInfo(MatchPhase.PREPARING, Side.YELLOW, 100.0))
    window.render(present(preparing, done, window.side))
    entry = window.entries[Page.CALIBRATION]
    assert entry.badge.text() == '✓' and entry.summary.text() == 'Fait · ± 4.0 cm'
    assert window.entries[Page.MATCH].badge.text() == '4'


def test_calibration_offers_only_what_can_be_done_now(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, _ = screen
    window.show()
    window.go_to(Page.CALIBRATION)
    window.render(present(READY, SequenceState(), window.side))
    assert window.calibrate.isVisible() and not window.cancel.isVisible()
    assert not window._next[Page.CALIBRATION].isVisible()
    running = SequenceState(phase=Phase.RUNNING, session_id='s')
    window.render(present(READY, running, window.side))
    assert window.cancel.isVisible() and not window.calibrate.isVisible()
    done = SequenceState(phase=Phase.SUCCEEDED, outcome_code=1, session_id='s')
    window.render(present(READY, done, window.side))
    assert window._next[Page.CALIBRATION].isVisible() and window.relaunch.isVisible()
    assert not window.calibrate.isVisible()
    window.hide()


def test_a_notice_appears_above_the_page(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, _ = screen
    window.show()
    window.render(present(READY, SequenceState(notice='Armement refusé'), window.side))
    assert window.notice.isVisible() and window.notice.text() == 'Armement refusé'
    window.render(present(READY, SequenceState(), window.side))
    assert not window.notice.isVisible()
    window.hide()


def test_armed_the_screen_locks_on_the_match_then_returns_to_the_first_step(
    application: QApplication,
) -> None:
    config = load_project_config(*installed_config_paths())
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        config=config,
    )
    window.render(present(READY, SequenceState(), window.side))
    window.go_to(Page.MATCH)
    assert window.table is not None
    assert window.table.parent() is not window.pages.currentWidget(), (
        'preparing, the match page is about arming'
    )
    armed = replace(READY, match=MatchInfo(MatchPhase.ARMED, Side.YELLOW, 100.0))
    window.render(present(armed, SequenceState(), window.side))
    assert window.page is Page.MATCH
    window.entries[Page.CALIBRATION].click()
    assert window.page is Page.MATCH
    assert not window.entries[Page.CALIBRATION].isEnabled()
    # The table follows onto the match page, and the stop stays at hand.
    assert window.table.parent() is window.pages.currentWidget()
    assert window.stop.isEnabled()
    preparing = replace(READY, match=MatchInfo(MatchPhase.PREPARING, Side.YELLOW, 100.0))
    window.render(present(preparing, SequenceState(), window.side))
    assert window.page is Page.COLOUR
    assert window.entries[Page.CALIBRATION].isEnabled()


def test_the_screen_ignores_the_desktop_palette(application: QApplication) -> None:
    dark_desktop = QPalette()
    dark_desktop.setColor(QPalette.ColorRole.ButtonText, QColor('white'))
    dark_desktop.setColor(QPalette.ColorRole.Button, QColor('#eeeeee'))
    application.setPalette(dark_desktop)
    theme.apply(application)
    assert application.palette().color(QPalette.ColorRole.ButtonText) == QColor(theme.TEXT)
    assert application.palette().color(QPalette.ColorRole.Button) == QColor(theme.RAISED)


PREPARING_READY = replace(READY, match=MatchInfo(MatchPhase.PREPARING, Side.YELLOW, 100.0))


def test_a_tool_leads_back_to_the_tools_page(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, _ = screen
    window.show()
    window.go_to(Page.TOOLS)
    assert not window.back.isVisible()
    window.tiles[Page.SEQUENCES].click()
    assert window.page is Page.SEQUENCES and window.back.isVisible()
    assert window.entries[Page.TOOLS].property('current'), 'the rail shows the tools'
    window.back.click()
    assert window.page is Page.TOOLS
    window.go_to(Page.STRATEGY)
    window.try_sequence.click()
    assert window.page is Page.SEQUENCES
    window.hide()


def test_the_tools_page_asks_navigation_to_rearm(application: QApplication) -> None:
    asked: List[str] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        recover_navigation=lambda: asked.append('recover'),
    )
    window.go_to(Page.TOOLS)
    window.recover.click()
    assert asked == ['recover']


def test_playing_a_sequence_sends_its_places(application: QApplication) -> None:
    played: List[object] = []
    stopped: List[object] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        play_sequence=lambda *args: played.append(args),
        stop_sequence=lambda: stopped.append(True),
    )
    robot = replace(
        PREPARING_READY, sequences=(('GoAndBack', ('place',)), ('PickUp', ('place',))),
        yellow_places=(('start', (0.25, 1.0, 0.0)), ('tour_a', (1.0, 1.4, 0.0))),
    )
    window.render(present(robot, SequenceState(), window.side))
    window.sequence_buttons['PickUp'].click()
    window.render(present(robot, SequenceState(), window.side))
    window.place_pickers['place'].setCurrentText('tour_a')
    window.play.click()
    assert played == [('PickUp', ('place',), ('tour_a',))]
    playing = ToolState(run_phase=Phase.RUNNING, run_name='PickUp')
    window.render(present(robot, SequenceState(), window.side, playing))
    assert not window.play.isEnabled() or not window.play.isVisibleTo(window)
    window.stop_run.click()
    assert stopped == [True]


def test_actuators_go_to_named_positions_and_jog_within_bounds(
    application: QApplication,
) -> None:
    config = load_project_config(*installed_config_paths())
    moves: List[object] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        config=config, move_actuator=lambda *args: moves.append(args),
    )
    lift = config.robot.actuators['lift']
    reading = ActuatorReading('lift', lift.positions['carry'], measured=True, moving=False)
    robot = replace(PREPARING_READY, actuators=(reading,))
    window.render(present(robot, SequenceState(), window.side))
    window.actuator_buttons['lift'].click()
    window.render(present(robot, SequenceState(), window.side))
    window.position_buttons['down'].click()
    assert moves[-1] == ('lift', 'down', lift.positions['down'])
    window.jog_steps[0.01].click()
    window.jog_up.click()
    assert moves[-1] == ('lift', '', pytest.approx(lift.positions['down'] + 0.01))
    for _ in range(100):
        window.jog_down.click()
    assert moves[-1] == ('lift', '', lift.minimum), 'never past robot.yaml'
    frozen = replace(robot, estop_active=True)
    window.render(present(frozen, SequenceState(), window.side))
    count = len(moves)
    window.position_buttons['carry'].click()
    window.jog_up.click()
    assert len(moves) == count, 'frozen, nothing is sent'


def test_initial_layout_is_optional_and_never_shown_as_live_match_state(
    application: QApplication,
) -> None:
    """A diagnostic initial plan disappears on leaving the map page."""
    config = load_project_config(*installed_config_paths())
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None,
        lambda _: None, config=config,
    )
    window.resize(800, 480)
    window.go_to(Page.MAP)
    window.show()
    application.processEvents()
    assert window.table is not None
    assert not window.table.initial_layout_visible
    point = window.table.to_widget(0.75, 0.055).toPoint()
    without = window.table.grab().toImage().pixelColor(point)
    window.initial_layout.setChecked(True)
    application.processEvents()
    assert window.table.initial_layout_visible
    assert window.table.grab().toImage().pixelColor(point) != without
    window.go_to(Page.MATCH)
    assert not window.table.initial_layout_visible
    window.go_to(Page.MAP)
    assert window.table.initial_layout_visible
    window.close()


def test_the_calibration_page_homes_the_lift_again(application: QApplication) -> None:
    config = load_project_config(*installed_config_paths())
    homed: List[bool] = []
    window = OperatorWindow(
        lambda *_: None, lambda: None, lambda _: None, lambda _: None, lambda _: None,
        config=config, home_lift=lambda: homed.append(True),
    )
    lift = config.robot.actuators['lift']
    reading = ActuatorReading('lift', lift.positions['down'], measured=True, moving=False)
    robot = replace(PREPARING_READY, actuators=(reading,))
    window.render(present(robot, SequenceState(), window.side))
    assert not window.home_lift.isHidden() and window.home_lift.isEnabled()
    window.home_lift.click()
    assert homed == [True]
    homing = ToolState(move_phase=Phase.RUNNING, move_actuator='lift', move_home=True)
    window.render(present(robot, SequenceState(), window.side, homing))
    assert not window.home_lift.isEnabled()
    assert 'Réarmement' in window.home_status.text()
    window.home_lift.click()
    assert homed == [True]


def test_without_a_gripper_no_lift_to_home(
    screen: Tuple[OperatorWindow, List[object]],
) -> None:
    window, _ = screen
    window.render(present(READY, SequenceState(), window.side))
    assert window.home_lift.isHidden()
