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

"""Qt display of the operator screen: pages showing a ScreenView, touches forwarded."""

from __future__ import annotations

import html
from typing import Callable, Dict, Mapping, Optional, Tuple

from galileo_config import ActuatorConfig, ProjectConfig
from galileo_hmi import theme
from galileo_hmi.pages import Navigator, next_step, Page, PURPOSE, section, STEPS
from galileo_hmi.screen_model import (
    Level,
    MatchAction,
    Placement,
    ScreenView,
    Side,
    StepState,
    StepView,
)
from galileo_hmi.table_view import TableView
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtGui import QColor
from python_qt_binding.QtWidgets import (
    QBoxLayout,
    QButtonGroup,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QScroller,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)


MINIMUM_SIZE = (800, 480)
RAIL_WIDTH = 200
STATUS_WIDTH = 300
# Jog steps on the actuators page, in the actuator's unit.
JOG_STEPS = (0.01, 0.1)
BADGES = {StepState.DONE: '✓', StepState.WARN: '!'}


def _label(object_name: str = '', centred: bool = False) -> QLabel:
    label = QLabel()
    label.setWordWrap(True)
    if object_name:
        label.setObjectName(object_name)
    if centred:
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
    return label


def _button(text: str, object_name: str = '') -> QPushButton:
    button = QPushButton(text)
    if object_name:
        button.setObjectName(object_name)
    return button


def _set_flag(widget: QWidget, name: str, value: object) -> None:
    # A polish pass restyles the widget and its children even for the value
    # it already has: the screen renders ten times a second.
    if widget.property(name) == value:
        return
    widget.setProperty(name, value)
    theme.restyle(widget)


class RailEntry(QPushButton):
    """One entry of the side rail: a badge, a name and a word on its state."""

    def __init__(self, title: str, number: Optional[int] = None) -> None:
        super().__init__()
        self.setObjectName('step' if number is not None else 'tool')
        self.number = number
        self.marker = QLabel()
        self.marker.setObjectName('marker')
        self.marker.setFixedSize(4, 36)
        self.badge = _label('badge', centred=True)
        self.badge.setWordWrap(False)
        self.badge.setText(str(number) if number is not None else '◎')
        self.heading = QLabel(title)
        self.heading.setObjectName('stepTitle')
        self.summary = QLabel()
        self.summary.setObjectName('stepSummary')
        text = QVBoxLayout()
        text.setSpacing(0)
        text.addWidget(self.heading)
        text.addWidget(self.summary)
        row = QHBoxLayout(self)
        row.setContentsMargins(4, 4, 8, 4)
        row.setSpacing(10)
        row.addWidget(self.marker)
        row.addWidget(self.badge)
        row.addLayout(text, 1)
        # The whole entry is the touch target, labels included.
        for label in (self.marker, self.badge, self.heading, self.summary):
            label.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)

    def show_state(self, step: Optional[StepView], current: bool) -> None:
        """Show where the operator is and how far this step is."""
        if step is not None:
            self.summary.setText(step.summary)
            self.badge.setText(BADGES.get(step.state, str(self.number)))
            _set_flag(self.badge, 'state', step.state.value)
        _set_flag(self.badge, 'current', current)
        _set_flag(self.marker, 'current', current)
        _set_flag(self, 'current', current)


class OperatorWindow(QWidget):
    """Touch screen pages; every decision comes from the ScreenView."""

    def __init__(
        self,
        start_sequence: Callable[[Side, Placement], None],
        cancel_sequence: Callable[[], None],
        set_emergency_stop: Callable[[bool], None],
        select_side: Callable[[Side], None],
        reset: Callable[[Side], None],
        initial_side: Side = Side.YELLOW,
        config: Optional[ProjectConfig] = None,
        table_image: str = '',
        match_action: Callable[[MatchAction], None] = lambda _: None,
        select_strategy: Callable[[str], None] = lambda _: None,
        play_sequence: Callable[[str, Tuple[str, ...], Tuple[str, ...]], None] = (
            lambda *_: None
        ),
        stop_sequence: Callable[[], None] = lambda: None,
        move_actuator: Callable[[str, str, float], None] = lambda *_: None,
        recover_navigation: Callable[[], None] = lambda: None,
        home_lift: Callable[[], None] = lambda: None,
    ) -> None:
        super().__init__()
        self.setWindowTitle('Galileo')
        self.setObjectName('window')
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground)
        self.setMinimumSize(*MINIMUM_SIZE)
        self.setStyleSheet(theme.STYLE)
        self._start = start_sequence
        self._select_strategy = select_strategy
        self._estop_active = False
        self._set_estop = set_emergency_stop
        self._view: Optional[ScreenView] = None
        self.navigator = Navigator()
        self._play_sequence = play_sequence
        self._move_actuator = move_actuator
        self._home_lift = home_lift
        self._has_lift = config is not None and config.robot.gripper is not None
        # Positions and bounds come from robot.yaml; readings from the HAL.
        self._actuator_configs: Mapping[str, ActuatorConfig] = (
            config.robot.actuators if config is not None else {}
        )

        # Without configuration there is no table to draw: the pages without it.
        self.table = TableView(config, table_image) if config is not None else None

        self._match_action = MatchAction.NONE
        self.match = _button('', 'primary')
        self.match.clicked.connect(lambda: match_action(self._match_action))
        self.stop = _button('')
        self.stop.clicked.connect(lambda: self._set_estop(not self._estop_active))

        self.pages = QStackedWidget()
        self._table_slots: Dict[Page, Tuple[QBoxLayout, int]] = {}
        self._next: Dict[Page, QPushButton] = {}
        self._page_widgets = {
            Page.COLOUR: self._colour_page(select_side),
            Page.STRATEGY: self._strategy_page(),
            Page.CALIBRATION: self._calibration_page(cancel_sequence, reset),
            Page.MATCH: self._match_page(),
            Page.TOOLS: self._tools_page(recover_navigation),
            Page.MAP: self._map_page(),
            Page.SEQUENCES: self._sequences_page(stop_sequence),
            Page.ACTUATORS: self._actuators_page(),
        }
        for widget in self._page_widgets.values():
            self.pages.addWidget(widget)
        (self.blue if initial_side is Side.BLUE else self.yellow).setChecked(True)

        self.title = _label('title')
        # A tool leads back to the tools page, and only a tool.
        self.back = _button('←', 'back')
        self.back.setToolTip('Retour aux outils')
        self.back.clicked.connect(lambda: self.go_to(Page.TOOLS))
        self.status = QLabel()
        self.status.setObjectName('status')
        self.purpose = _label('purpose')
        self.notice = _label('notice')
        self.notice.setVisible(False)
        header = QHBoxLayout()
        header.addWidget(self.back)
        header.addWidget(self.title, 1)
        header.addWidget(self.status)
        content = QVBoxLayout()
        content.setSpacing(6)
        content.addLayout(header)
        content.addWidget(self.purpose)
        content.addWidget(self.notice)
        content.addSpacing(4)
        content.addWidget(self.pages, 1)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(14)
        layout.addWidget(self._rail())
        layout.addLayout(content, 1)
        self.resize(*MINIMUM_SIZE)
        self._show_page()

    # -- building ------------------------------------------------------------

    def _rail(self) -> QFrame:
        """Build the steps in their order, the tools, and the stop always at hand."""
        rail = QFrame()
        rail.setObjectName('rail')
        rail.setFixedWidth(RAIL_WIDTH)
        self.entries: Dict[Page, RailEntry] = {}
        for number, page in enumerate(STEPS, start=1):
            self.entries[page] = RailEntry(page.value, number)
        self.entries[Page.TOOLS] = RailEntry(Page.TOOLS.value)
        self.entries[Page.TOOLS].summary.setText('Carte, essais')
        for page, entry in self.entries.items():
            entry.clicked.connect(lambda _=False, page=page: self.go_to(page))
        layout = QVBoxLayout(rail)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(4)
        for page in STEPS:
            layout.addWidget(self.entries[page])
        separator = QFrame()
        separator.setFrameShape(QFrame.Shape.HLine)
        separator.setStyleSheet(f'color: {theme.BORDER};')
        layout.addWidget(separator)
        layout.addWidget(self.entries[Page.TOOLS])
        layout.addStretch(1)
        layout.addWidget(self.stop)
        return rail

    def _footer(self, page: Page, *buttons: Optional[QPushButton]) -> QHBoxLayout:
        """Actions of a page, left to right (None stretches), then the next step."""
        footer = QHBoxLayout()
        footer.setSpacing(8)
        for button in buttons:
            if button is None:
                footer.addStretch(1)
            else:
                footer.addWidget(button)
        following = next_step(page)
        if following is not None:
            onward = _button(f'Suivant : {following.value}  →', 'primary')
            onward.clicked.connect(lambda: self.go_to(following))
            self._next[page] = onward
            footer.addWidget(onward)
        return footer

    def _colour_page(self, select_side: Callable[[Side], None]) -> QWidget:
        page = QWidget()
        self.yellow = _button('', 'yellow')
        self.blue = _button('', 'blue')
        self._sides = QButtonGroup(self)
        self._sides.setExclusive(True)
        for button in (self.yellow, self.blue):
            button.setCheckable(True)
            self._sides.addButton(button)
            button.toggled.connect(lambda _: self._name_sides())
        # Only an operator touch changes team; render() never emits it.
        self._sides.buttonClicked.connect(lambda _: select_side(self.side))
        self._name_sides()
        self.side_hint = _label('advice')
        sides = QHBoxLayout()
        sides.setSpacing(14)
        sides.addWidget(self.yellow)
        sides.addWidget(self.blue)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(sides)
        layout.addWidget(self.side_hint)
        layout.addStretch(1)
        layout.addLayout(self._footer(Page.COLOUR, None))
        return page

    def _name_sides(self) -> None:
        for button, name in ((self.yellow, 'JAUNE'), (self.blue, 'BLEU')):
            button.setText(f'✓  {name}' if button.isChecked() else name)

    def _strategy_page(self) -> QWidget:
        page = QWidget()
        self.strategy_buttons: Dict[str, QPushButton] = {}
        self._strategy_group = QButtonGroup(self)
        self._strategy_group.setExclusive(True)
        self.strategy_hint = _label('advice')
        self._strategy_list = QVBoxLayout()
        self._strategy_list.setSpacing(8)
        column = QVBoxLayout()
        column.addLayout(self._strategy_list)
        column.addWidget(self.strategy_hint)
        column.addStretch(1)
        body = QHBoxLayout()
        body.setSpacing(12)
        body.addWidget(_scrolling(column), 2)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(body, 1)
        self.try_sequence = _button('Tester une séquence')
        self.try_sequence.clicked.connect(lambda: self.go_to(Page.SEQUENCES))
        layout.addLayout(self._footer(Page.STRATEGY, self.try_sequence, None))
        self._table_slots[Page.STRATEGY] = (body, 3)
        return page

    def _calibration_page(
        self, cancel_sequence: Callable[[], None], reset: Callable[[Side], None],
    ) -> QWidget:
        page = QWidget()
        self.headline = _label('headline')
        self.advice = _label('advice')
        self.pose = _label('pose')
        card = QFrame()
        card.setObjectName('card')
        text = QVBoxLayout(card)
        text.setContentsMargins(18, 16, 18, 16)
        text.setSpacing(10)
        text.addWidget(self.headline)
        text.addWidget(self.advice)
        text.addStretch(1)
        # The lift homed again on its switch, before the sequence (ADR-071).
        self.home_status = _label('result')
        text.addWidget(self.home_status)
        text.addWidget(self.pose)
        self.home_lift = _button('Réarmer l’ascenseur')
        self.home_lift.clicked.connect(lambda: self._home_lift())
        self.calibrate = _button('Lancer le recalage', 'primary')
        self.calibrate.clicked.connect(
            lambda: self._start(self.side, Placement.PLACED_AT_CORNER),
        )
        self.relaunch = _button('Relancer ici')
        self.relaunch.clicked.connect(
            lambda: self._start(self.side, Placement.KEEP_ESTIMATE),
        )
        self.cancel = _button('Annuler', 'danger')
        self.cancel.clicked.connect(cancel_sequence)
        self.reset = _button('Recommencer')
        self.reset.clicked.connect(lambda: reset(self.side))
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        layout.addWidget(card, 1)
        layout.addLayout(self._footer(
            Page.CALIBRATION, self.reset, self.home_lift, self.relaunch, None, self.cancel,
            self.calibrate,
        ))
        return page

    def _match_page(self) -> QWidget:
        page = QWidget()
        self.match_headline = _label('headline')
        self.match_advice = _label('advice')
        self.blockers = _label()
        self.blockers.setTextFormat(Qt.TextFormat.RichText)
        text = QVBoxLayout()
        text.setSpacing(10)
        text.addWidget(self.match_headline)
        text.addWidget(self.match_advice)
        text.addWidget(self.blockers)
        text.addStretch(1)
        text.addWidget(self.match)
        body = QHBoxLayout(page)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(12)
        body.addLayout(text, 1)
        self._table_slots[Page.MATCH] = (body, 2)
        return page

    def _map_page(self) -> QWidget:
        page = QWidget()
        self.map_pose = _label('pose')
        # A display preference of the operator, not a robot state: the screen
        # keeps it locally and it changes nothing on the robot.
        self.overlay = _button('', 'toggle')
        self.overlay.setCheckable(True)
        self.overlay.toggled.connect(self._show_overlay)
        self.overlay.setVisible(self.table is not None)
        self._show_overlay(False)
        self.initial_layout = _button('Plan initial', 'toggle')
        self.initial_layout.setCheckable(True)
        self.initial_layout.setVisible(self.table is not None)
        self.initial_layout.setToolTip(
            'Zones et pierres initiales nominales du règlement, '
            'pas des obstacles détectés pendant le match.')
        if self.table is not None:
            self.initial_layout.toggled.connect(self.table.set_initial_layout_visible)
        controls = QHBoxLayout()
        controls.setSpacing(12)
        controls.addWidget(self.overlay)
        controls.addWidget(self.initial_layout)
        controls.addWidget(self.map_pose, 1)
        body = QVBoxLayout(page)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(10)
        body.addLayout(controls)
        self._table_slots[Page.MAP] = (body, 1)
        return page

    def _tools_page(self, recover_navigation: Callable[[], None]) -> QWidget:
        page = QWidget()
        self.tiles: Dict[Page, QPushButton] = {}
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        for tool, what in (
            (Page.MAP, 'Position estimée, LiDAR, tracé'),
            (Page.SEQUENCES, 'Jouer une séquence seule'),
            (Page.ACTUATORS, 'Bouger, trouver les positions'),
        ):
            tile = _button(f'{tool.value}\n{what}', 'tile')
            tile.clicked.connect(lambda _=False, tool=tool: self.go_to(tool))
            self.tiles[tool] = tile
            layout.addWidget(tile)
        layout.addStretch(1)
        # Navigation refuses every route after a dialogue with the HAL it could
        # not reconcile; it rearms only if the HAL confirms it is idle.
        self.recover = _button('Réarmer la navigation')
        self.recover.clicked.connect(recover_navigation)
        layout.addWidget(self.recover)
        return page

    def _sequences_page(self, stop_sequence: Callable[[], None]) -> QWidget:
        page = QWidget()
        self._sequence_choice = ''
        self.sequence_buttons: Dict[str, QPushButton] = {}
        self._sequence_group = QButtonGroup(self)
        self._sequence_group.setExclusive(True)
        self._sequence_list = QVBoxLayout()
        self._sequence_list.setSpacing(8)
        self.sequence_hint = _label('advice')
        column = QVBoxLayout()
        column.addLayout(self._sequence_list)
        column.addWidget(self.sequence_hint)
        column.addStretch(1)
        self.sequence_title = _label('headline')
        self._pickers_form = QVBoxLayout()
        self._pickers_form.setSpacing(8)
        self.place_pickers: Dict[str, QComboBox] = {}
        self._places_offered: Optional[QComboBox] = None
        self.run_status = _label('result')
        card = QFrame()
        card.setObjectName('card')
        details = QVBoxLayout(card)
        details.setContentsMargins(16, 14, 16, 14)
        details.addWidget(self.sequence_title)
        details.addLayout(self._pickers_form)
        details.addStretch(1)
        details.addWidget(self.run_status)
        body = QHBoxLayout()
        body.setSpacing(12)
        body.addWidget(_scrolling(column), 2)
        body.addWidget(card, 3)
        self.play = _button('Jouer', 'primary')
        self.play.clicked.connect(self._play_chosen_sequence)
        self.stop_run = _button('Arrêter', 'danger')
        self.stop_run.clicked.connect(stop_sequence)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        layout.addLayout(body, 1)
        layout.addLayout(self._footer(Page.SEQUENCES, None, self.stop_run, self.play))
        return page

    def _actuators_page(self) -> QWidget:
        page = QWidget()
        self._actuator_choice = ''
        self._jog_target: Dict[str, float] = {}
        self._jog_step = JOG_STEPS[0]
        self.actuator_buttons: Dict[str, QPushButton] = {}
        self._actuator_group = QButtonGroup(self)
        self._actuator_group.setExclusive(True)
        self._actuator_list = QVBoxLayout()
        self._actuator_list.setSpacing(8)
        column = QVBoxLayout()
        column.addLayout(self._actuator_list)
        column.addStretch(1)
        self.actuator_hint = _label('advice')
        self.actuator_title = _label('headline')
        self.actuator_kind = _label('pose')
        self.actuator_value = QLabel()
        self.actuator_value.setObjectName('reading')
        self._positions_grid = QGridLayout()
        self._positions_grid.setSpacing(8)
        self.position_buttons: Dict[str, QPushButton] = {}
        self.jog_down = _button('−', 'jog')
        self.jog_down.clicked.connect(lambda: self._jog(-1.0))
        self.jog_up = _button('+', 'jog')
        self.jog_up.clicked.connect(lambda: self._jog(1.0))
        self.jog_target = QLabel()
        self.jog_target.setObjectName('target')
        self.jog_target.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.jog_steps: Dict[float, QPushButton] = {}
        steps = QButtonGroup(self)
        steps.setExclusive(True)
        jog = QHBoxLayout()
        jog.setSpacing(8)
        jog.addWidget(self.jog_down)
        jog.addWidget(self.jog_target, 1)
        jog.addWidget(self.jog_up)
        step_row = QHBoxLayout()
        step_row.setSpacing(8)
        step_label = QLabel('Pas')
        step_label.setObjectName('target')
        step_row.addWidget(step_label)
        for step in JOG_STEPS:
            button = _button(f'{step:g}', 'toggle')
            button.setCheckable(True)
            button.setChecked(step == self._jog_step)
            button.clicked.connect(lambda _=False, step=step: self._set_jog_step(step))
            steps.addButton(button)
            self.jog_steps[step] = button
            step_row.addWidget(button, 1)
        self.move_status = _label('result')
        heading = QHBoxLayout()
        heading.addWidget(self.actuator_title, 1)
        heading.addWidget(self.actuator_value)
        details = QVBoxLayout()
        details.setSpacing(8)
        details.addWidget(self.actuator_hint)
        details.addLayout(heading)
        details.addWidget(self.actuator_kind)
        details.addLayout(self._positions_grid)
        details.addLayout(jog)
        details.addLayout(step_row)
        details.addWidget(self.move_status)
        details.addStretch(1)
        body = QHBoxLayout(page)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(12)
        body.addWidget(_scrolling(column), 2)
        body.addWidget(_scrolling(details, card=True), 5)
        return page

    # -- navigation ----------------------------------------------------------

    @property
    def side(self) -> Side:
        """Return the colour the operator selected."""
        return Side.BLUE if self.blue.isChecked() else Side.YELLOW

    @property
    def page(self) -> Page:
        """Return the page on screen."""
        return self.navigator.current

    def go_to(self, page: Page) -> None:
        """Show a page."""
        self.navigator.go_to(page)
        self._show_page()

    def _show_overlay(self, visible: bool) -> None:
        self.overlay.setText('✓  Tracé de la stratégie' if visible else 'Tracé de la stratégie')
        if self.table is not None and self.page is not Page.STRATEGY:
            self.table.set_overlay_visible(visible)

    def _show_page(self) -> None:
        page = self.navigator.current
        # One table, drawn on whichever page shows it; the strategy page always
        # draws the route, the others as the operator chose on the map. The
        # match page only shows it once armed: preparing, it is about arming.
        if self.table is not None and page in self._table_slots:
            shown = page is not Page.MATCH or self.navigator.locked
            slot, stretch = self._table_slots[page if shown else Page.MAP]
            slot.addWidget(self.table, stretch)
            self.table.set_overlay_visible(page is Page.STRATEGY or self.overlay.isChecked())
            self.table.set_initial_layout_visible(
                page is Page.MAP and self.initial_layout.isChecked())
        self.pages.setCurrentWidget(self._page_widgets[page])
        self.back.setVisible(section(page) is Page.TOOLS and page is not Page.TOOLS)
        self.title.setText(page.value)
        self.purpose.setText(PURPOSE[page])
        # Armed, the match page speaks for itself: no preparation advice.
        self.purpose.setVisible(not self.navigator.locked)
        self._show_rail()

    def _show_rail(self) -> None:
        view = self._view
        steps = {
            Page.COLOUR: view.colour_step, Page.STRATEGY: view.strategy_step,
            Page.CALIBRATION: view.calibration_step, Page.MATCH: view.match_step,
        } if view is not None else {}
        for page, entry in self.entries.items():
            entry.show_state(steps.get(page), page is section(self.page))
            entry.setEnabled(not self.navigator.locked or page is Page.MATCH)

    # -- display -------------------------------------------------------------

    def render(self, view: ScreenView) -> None:
        """Display one view; nothing here decides what is allowed."""
        self._view = view
        if view.locked != self.navigator.locked:
            self.navigator.set_locked(view.locked)
            self._show_page()
        else:
            self._show_rail()
        self._render_status(view)
        self.notice.setText(view.notice)
        self.notice.setVisible(bool(view.notice))
        if self.table is not None:
            self.table.show_estimate(
                view.estimate, view.estimate_bounds, view.estimate_valid, view.scan,
                view.estimate_footprint,
            )
            self.table.show_strategy(view.overlay_places, view.overlay_route)
        self._render_colour(view)
        self._render_strategy(view)
        self._render_calibration(view)
        self._render_match(view)
        self.map_pose.setText(view.pose)
        self._render_sequences(view)
        self._render_actuators(view)

    def _render_status(self, view: ScreenView) -> None:
        colour = QColor(theme.LEVEL_COLOURS[view.level])
        # One line whatever the detail: the full text stays in the tooltip.
        text = self.status.fontMetrics().elidedText(
            f'●  {view.status}', Qt.TextElideMode.ElideRight, STATUS_WIDTH,
        )
        self.status.setText(text)
        self.status.setToolTip(view.status)
        # A style sheet or a polish pass restyles the widget even when nothing
        # changed, ten times a second for nothing.
        style = (
            f'color: {colour.name()}; background: rgba({colour.red()}, {colour.green()}, '
            f'{colour.blue()}, 38);'
        )
        if self.status.styleSheet() != style:
            self.status.setStyleSheet(style)
        self._estop_active = view.estop_active
        name = 'rearm' if view.estop_active else 'stop'
        if self.stop.objectName() != name:
            self.stop.setObjectName(name)
            self.stop.setText('Réarmer\nl’arrêt' if view.estop_active else 'ARRÊT')
            theme.restyle(self.stop)

    def _render_colour(self, view: ScreenView) -> None:
        if view.side is not None:
            # The match holds the side; setChecked never emits buttonClicked.
            (self.blue if view.side is Side.BLUE else self.yellow).setChecked(True)
        for button in (self.yellow, self.blue):
            button.setEnabled(view.can_choose_side)
        self.side_hint.setText(
            '' if view.can_choose_side else 'La couleur ne change pas pendant un recalage.',
        )

    def _render_strategy(self, view: ScreenView) -> None:
        if tuple(self.strategy_buttons) != view.strategies:
            for button in self.strategy_buttons.values():
                self._strategy_group.removeButton(button)
                button.deleteLater()
            self.strategy_buttons = {}
            for name in view.strategies:
                button = _button(name, 'choice')
                button.setCheckable(True)
                # Only an operator touch asks the engine; render() never emits it.
                button.clicked.connect(lambda _=False, name=name: self._select_strategy(name))
                self._strategy_group.addButton(button)
                self._strategy_list.addWidget(button)
                self.strategy_buttons[name] = button
        for name, button in self.strategy_buttons.items():
            button.setChecked(name == view.strategy)
            button.setText(f'✓  {name}' if name == view.strategy else name)
            button.setEnabled(view.can_choose_strategy)
        self.strategy_hint.setText(
            'Aucune stratégie : le nœud stratégie ne répond pas.' if not view.strategies
            else '',
        )

    def _render_calibration(self, view: ScreenView) -> None:
        self.headline.setText(view.headline)
        self.advice.setText(view.advice)
        self.pose.setText(view.pose)
        # Only what can be done now: cancel while it runs, move on once done.
        self.cancel.setVisible(view.can_cancel)
        self.cancel.setEnabled(view.can_cancel)
        self.calibrate.setVisible(not view.can_cancel and not view.calibrated)
        self.calibrate.setEnabled(view.can_calibrate)
        self.relaunch.setVisible(view.can_relaunch)
        self.relaunch.setEnabled(view.can_relaunch)
        self.reset.setEnabled(view.can_reset)
        self.home_lift.setVisible(self._has_lift and not view.can_cancel)
        self.home_lift.setEnabled(view.can_home_lift)
        _show_result(self.home_status, view.home_status, view.home_level)
        self._next[Page.CALIBRATION].setVisible(view.calibrated and not view.can_cancel)

    def _render_match(self, view: ScreenView) -> None:
        self.match_headline.setText(view.match_headline)
        self.match_advice.setText(view.match_advice)
        cross = f'<span style="color: {theme.ERROR}; font-weight: bold;">✗</span>'
        self.blockers.setText('<br>'.join(
            f'{cross}&nbsp;&nbsp;{html.escape(blocker)}' for blocker in view.blockers
        ))
        self.blockers.setVisible(bool(view.blockers))
        _set_flag(self.match_headline, 'big', view.locked)
        ready = view.match_action is MatchAction.ARM and view.match_enabled
        _set_flag(self.match_headline, 'tone', 'ok' if ready else 'warn' if view.blockers else '')
        self._match_action = view.match_action
        self.match.setText(view.match_text)
        self.match.setEnabled(view.match_enabled)
        # Armed on the robot or running, nothing is left to touch but the stop.
        self.match.setVisible(view.match_enabled or not view.locked)

    # -- tools ---------------------------------------------------------------

    def _render_sequences(self, view: ScreenView) -> None:
        names = tuple(name for name, _ in view.sequences)
        if tuple(self.sequence_buttons) != names:
            self._rebuild_choices(
                self._sequence_group, self._sequence_list, self.sequence_buttons, names,
                self._choose_sequence,
            )
        if self._sequence_choice not in names:
            self._choose_sequence(names[0] if names else '')
        parameters = dict(view.sequences).get(self._sequence_choice, ())
        pickers = tuple(self.place_pickers)
        offered = [
            self._places_offered.itemText(index) for index in range(self._places_offered.count())
        ] if self._places_offered is not None else []
        if pickers != parameters or offered != list(view.places):
            self._rebuild_pickers(parameters, view.places)
        for name, button in self.sequence_buttons.items():
            button.setChecked(name == self._sequence_choice)
            button.setEnabled(not view.can_stop_sequence)
        self.sequence_title.setText(self._sequence_choice or 'Aucune séquence')
        self.sequence_hint.setText(
            '' if view.sequences else 'Le thème choisi n’a pas de séquence.',
        )
        for picker in self.place_pickers.values():
            picker.setEnabled(view.can_play_sequence)
        self.play.setEnabled(view.can_play_sequence and bool(self._sequence_choice))
        self.play.setVisible(not view.can_stop_sequence)
        self.stop_run.setVisible(view.can_stop_sequence)
        _show_result(self.run_status, view.run_status, view.run_level)

    def _choose_sequence(self, name: str) -> None:
        self._sequence_choice = name
        # New parameters, new pickers: rebuilt on the next render.
        self._rebuild_pickers((), ())

    def _rebuild_pickers(self, parameters: Tuple[str, ...], places: Tuple[str, ...]) -> None:
        _clear(self._pickers_form)
        self.place_pickers = {}
        self._places_offered = None
        for parameter in parameters:
            picker = QComboBox()
            picker.setObjectName('picker')
            picker.addItems(list(places))
            row = QHBoxLayout()
            label = QLabel(parameter)
            label.setObjectName('pose')
            row.addWidget(label)
            row.addWidget(picker, 1)
            self._pickers_form.addLayout(row)
            self.place_pickers[parameter] = picker
            self._places_offered = picker

    def _play_chosen_sequence(self) -> None:
        parameters = tuple(self.place_pickers)
        places = tuple(picker.currentText() for picker in self.place_pickers.values())
        self._play_sequence(self._sequence_choice, parameters, places)

    def _render_actuators(self, view: ScreenView) -> None:
        readings = {reading.name: reading for reading in view.actuators}
        names = tuple(self._actuator_configs) or tuple(readings)
        if tuple(self.actuator_buttons) != names:
            self._rebuild_choices(
                self._actuator_group, self._actuator_list, self.actuator_buttons, names,
                self._choose_actuator,
            )
        if self._actuator_choice not in names:
            self._choose_actuator(names[0] if names else '')
        for name, button in self.actuator_buttons.items():
            reading = readings.get(name)
            button.setText(f'{name}\n{reading.value:.3f}' if reading else f'{name}\n—')
            button.setChecked(name == self._actuator_choice)
        name = self._actuator_choice
        reading = readings.get(name)
        config = self._actuator_configs.get(name)
        if name and name not in self._jog_target and reading is not None:
            self._jog_target[name] = reading.value
        self.actuator_hint.setText(view.actuator_hint)
        self.actuator_hint.setVisible(bool(view.actuator_hint))
        self.actuator_title.setText(name or 'Aucun actionneur')
        self.actuator_value.setText('—' if reading is None else f'{reading.value:.3f}')
        if config is None:
            self.actuator_kind.setText('')
        else:
            loop = ('mesuré par la carte' if config.feedback
                    else 'boucle ouverte : valeur commandée, rien n’est mesuré')
            self.actuator_kind.setText(
                f'{loop} · de {config.minimum:g} à {config.maximum:g}',
            )
        target = self._jog_target.get(name)
        self.jog_target.setText('cible —' if target is None else f'cible {target:.3f}')
        movable = view.can_move_actuators and config is not None and target is not None
        for button in (*self.position_buttons.values(), self.jog_down, self.jog_up):
            button.setEnabled(movable)
        _show_result(self.move_status, view.move_status, view.move_level)

    def _choose_actuator(self, name: str) -> None:
        self._actuator_choice = name
        _clear(self._positions_grid)
        self.position_buttons = {}
        config = self._actuator_configs.get(name)
        for index, (position, value) in enumerate(
            config.positions.items() if config is not None else (),
        ):
            button = _button(f'{position}\n{value:g}', 'choice')
            button.clicked.connect(
                lambda _=False, position=position, value=value: self._go_position(
                    position, value),
            )
            self._positions_grid.addWidget(button, index // 2, index % 2)
            self.position_buttons[position] = button

    def _go_position(self, position: str, value: float) -> None:
        self._jog_target[self._actuator_choice] = value
        self._move_actuator(self._actuator_choice, position, value)

    def _set_jog_step(self, step: float) -> None:
        self._jog_step = step

    def _jog(self, direction: float) -> None:
        """Nudge the target by one step, inside robot.yaml's bounds, and send it."""
        name = self._actuator_choice
        config = self._actuator_configs.get(name)
        target = self._jog_target.get(name)
        if config is None or target is None:
            return
        target = min(config.maximum, max(config.minimum, target + direction * self._jog_step))
        self._jog_target[name] = round(target, 6)
        self._move_actuator(name, '', self._jog_target[name])

    def _rebuild_choices(
        self, group: QButtonGroup, column: QVBoxLayout, buttons: Dict[str, QPushButton],
        names: Tuple[str, ...], choose: Callable[[str], None],
    ) -> None:
        for button in buttons.values():
            group.removeButton(button)
            button.deleteLater()
        buttons.clear()
        for name in names:
            button = _button(name, 'choice')
            button.setCheckable(True)
            button.clicked.connect(lambda _=False, name=name: choose(name))
            group.addButton(button)
            column.addWidget(button)
            buttons[name] = button


def _scrolling(content: QBoxLayout, card: bool = False) -> QScrollArea:
    """Put a column in a scroll area a finger drags, as on a phone; a card if asked."""
    inner = QFrame() if card else QWidget()
    if card:
        inner.setObjectName('card')
        content.setContentsMargins(16, 14, 16, 14)
    else:
        content.setContentsMargins(0, 0, 0, 0)
    inner.setLayout(content)
    scroll = QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setWidget(inner)
    scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
    QScroller.grabGesture(scroll.viewport(), QScroller.ScrollerGestureType.LeftMouseButtonGesture)
    return scroll


def _clear(layout: QBoxLayout) -> None:
    """Remove and delete everything a layout holds, nested layouts included."""
    while layout.count():
        item = layout.takeAt(0)
        widget, nested = item.widget(), item.layout()
        if widget is not None:
            # Off the screen now, deleted once Qt is done with it.
            widget.setParent(None)
            widget.deleteLater()
        elif nested is not None:
            _clear(nested)


def _show_result(label: QLabel, text: str, level: Optional[Level]) -> None:
    label.setText(text)
    label.setVisible(bool(text))
    _set_flag(label, 'tone', level.value if level is not None else '')
