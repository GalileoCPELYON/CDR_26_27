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
from typing import Callable, Dict, Optional, Tuple

from galileo_config import ProjectConfig
from galileo_hmi import theme
from galileo_hmi.pages import Navigator, next_step, Page, PURPOSE, STEPS
from galileo_hmi.screen_model import (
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
    QFrame,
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
            Page.MAP: self._map_page(),
        }
        for widget in self._page_widgets.values():
            self.pages.addWidget(widget)
        (self.blue if initial_side is Side.BLUE else self.yellow).setChecked(True)

        self.title = _label('title')
        self.status = QLabel()
        self.status.setObjectName('status')
        self.purpose = _label('purpose')
        self.notice = _label('notice')
        self.notice.setVisible(False)
        header = QHBoxLayout()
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
        self.entries[Page.MAP] = RailEntry(Page.MAP.value)
        self.entries[Page.MAP].summary.setText('Position, LiDAR')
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
        layout.addWidget(self.entries[Page.MAP])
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
        choices = QWidget()
        column = QVBoxLayout(choices)
        column.setContentsMargins(0, 0, 0, 0)
        column.addLayout(self._strategy_list)
        column.addWidget(self.strategy_hint)
        column.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(choices)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        # A finger drags the list, as on a phone.
        QScroller.grabGesture(
            scroll.viewport(), QScroller.ScrollerGestureType.LeftMouseButtonGesture,
        )
        body = QHBoxLayout()
        body.setSpacing(12)
        body.addWidget(scroll, 2)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(body, 1)
        layout.addLayout(self._footer(Page.STRATEGY, None))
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
        text.addWidget(self.pose)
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
            Page.CALIBRATION, self.reset, self.relaunch, None, self.cancel, self.calibrate,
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
        controls = QHBoxLayout()
        controls.setSpacing(12)
        controls.addWidget(self.overlay)
        controls.addWidget(self.map_pose, 1)
        body = QVBoxLayout(page)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(10)
        body.addLayout(controls)
        self._table_slots[Page.MAP] = (body, 1)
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
        self.pages.setCurrentWidget(self._page_widgets[page])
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
            entry.show_state(steps.get(page), page is self.page)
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
            )
            self.table.show_strategy(view.overlay_places, view.overlay_route)
        self._render_colour(view)
        self._render_strategy(view)
        self._render_calibration(view)
        self._render_match(view)
        self.map_pose.setText(view.pose)

    def _render_status(self, view: ScreenView) -> None:
        colour = QColor(theme.LEVEL_COLOURS[view.level])
        # One line whatever the detail: the full text stays in the tooltip.
        text = self.status.fontMetrics().elidedText(
            f'●  {view.status}', Qt.TextElideMode.ElideRight, STATUS_WIDTH,
        )
        self.status.setText(text)
        self.status.setToolTip(view.status)
        self.status.setStyleSheet(
            f'color: {colour.name()}; background: rgba({colour.red()}, {colour.green()}, '
            f'{colour.blue()}, 38);',
        )
        self._estop_active = view.estop_active
        self.stop.setObjectName('rearm' if view.estop_active else 'stop')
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
