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

from typing import Callable, Optional

from galileo_config import ProjectConfig
from galileo_hmi.pages import Navigator, Page
from galileo_hmi.screen_model import Level, MatchAction, Placement, ScreenView, Side
from galileo_hmi.table_view import TableView
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)


# Sized for a ~7 inch 800 x 480 panel: every touch target is at least 64 px,
# the stop and match buttons stay on every page, the rest lives on pages.
MINIMUM_SIZE = (800, 480)
TOUCH_HEIGHT = 64
LEVEL_COLOURS = {Level.OK: '#2e7d32', Level.WARN: '#ef6c00', Level.ERROR: '#c62828'}
STYLE = """
QWidget { font-size: 20px; }
QPushButton { min-height: 64px; border-radius: 8px; border: 2px solid #555;
              background: #eeeeee; }
QPushButton:disabled { color: #999; border-color: #bbb; background: #f5f5f5; }
QPushButton#yellow:checked { background: #fdd835; border-color: #f9a825; }
QPushButton#blue:checked { background: #1e88e5; color: white; border-color: #1565c0; }
QPushButton#stop { background: #c62828; color: white; font-weight: bold; }
QPushButton#rearm { background: #ef6c00; color: white; font-weight: bold; }
QPushButton#match:enabled { background: #1565c0; color: white; font-weight: bold; }
QPushButton#nav { min-width: 64px; max-width: 64px; font-size: 28px; }
QPushButton#tile { min-height: 110px; text-align: left; padding: 12px; }
QComboBox#strategy { min-height: 64px; }
QCheckBox#overlay { min-height: 64px; }
QCheckBox#overlay::indicator { width: 36px; height: 36px; }
QLabel#title { font-size: 24px; font-weight: bold; min-width: 170px; }
QLabel#status { font-size: 16px; padding: 6px; color: white; }
QLabel#headline { font-size: 28px; font-weight: bold; }
"""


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
        self.setMinimumSize(*MINIMUM_SIZE)
        self.setStyleSheet(STYLE)
        self._start = start_sequence
        self._estop_active = False
        self._set_estop = set_emergency_stop
        self.navigator = Navigator()

        # Top bar: the way back, the way home, where we are, how the robot is.
        self.back = _button('←', 'nav')
        self.back.clicked.connect(lambda: self._go(self.navigator.back))
        self.home = _button('⌂', 'nav')
        self.home.clicked.connect(lambda: self._go(self.navigator.home))
        self.title = _label('title')
        self.status = _label('status')

        # Bottom bar, on every page: the match follows its cycle (arm, pull
        # in simulation, time left, new match) and the stop is always there.
        self._match_action = MatchAction.NONE
        self.match = _button('', 'match')
        self.match.clicked.connect(lambda: match_action(self._match_action))
        self.stop = _button('')
        self.stop.clicked.connect(lambda: self._set_estop(not self._estop_active))

        # Without configuration there is no table to draw: the pages without it.
        self.table = TableView(config, table_image) if config is not None else None

        self.pages = QStackedWidget()
        self._page_widgets = {
            Page.HOME: self._home_page(),
            Page.PREPARATION: self._preparation_page(select_side, cancel_sequence, reset),
            Page.STRATEGY: self._strategy_page(select_strategy),
            Page.MAP: self._map_page(),
            Page.MATCH: self._match_page(),
        }
        for widget in self._page_widgets.values():
            self.pages.addWidget(widget)
        (self.blue if initial_side is Side.BLUE else self.yellow).setChecked(True)

        top = QHBoxLayout()
        top.addWidget(self.back)
        top.addWidget(self.home)
        top.addWidget(self.title)
        top.addWidget(self.status, 1)
        bottom = QHBoxLayout()
        bottom.addWidget(self.match, 1)
        bottom.addWidget(self.stop, 1)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.addLayout(top)
        layout.addWidget(self.pages, 1)
        layout.addLayout(bottom)
        self.resize(*MINIMUM_SIZE)
        self._show_page()

    def _home_page(self) -> QWidget:
        page = QWidget()
        self.home_headline = _label('headline', centred=True)
        self.home_advice = _label(centred=True)
        self.tiles = {
            Page.PREPARATION: _button('Préparation\nCouleur, séquence de départ', 'tile'),
            Page.STRATEGY: _button('Stratégie', 'tile'),
            Page.MAP: _button('Carte\nPose et LiDAR', 'tile'),
        }
        tiles = QGridLayout()
        for column, (target, tile) in enumerate(self.tiles.items()):
            tile.clicked.connect(lambda _=False, target=target: self.go_to(target))
            tiles.addWidget(tile, 0, column)
        layout = QVBoxLayout(page)
        layout.addWidget(self.home_headline, 1)
        layout.addWidget(self.home_advice, 1)
        layout.addLayout(tiles)
        return page

    def _preparation_page(
        self, select_side: Callable[[Side], None], cancel_sequence: Callable[[], None],
        reset: Callable[[Side], None],
    ) -> QWidget:
        page = QWidget()
        self.yellow = _button('JAUNE', 'yellow')
        self.blue = _button('BLEU', 'blue')
        self._sides = QButtonGroup(self)
        self._sides.setExclusive(True)
        for button in (self.yellow, self.blue):
            button.setCheckable(True)
            self._sides.addButton(button)
        # Only an operator touch changes team; render() never emits it.
        self._sides.buttonClicked.connect(lambda _: select_side(self.side))
        self.headline = _label('headline', centred=True)
        self.advice = _label(centred=True)
        self.calibrate = _button('Calibrer depuis le coin')
        self.calibrate.clicked.connect(
            lambda: self._start(self.side, Placement.PLACED_AT_CORNER),
        )
        self.relaunch = _button('Relancer sur place')
        self.relaunch.clicked.connect(
            lambda: self._start(self.side, Placement.KEEP_ESTIMATE),
        )
        self.cancel = _button('Annuler')
        self.cancel.clicked.connect(cancel_sequence)
        self.reset = _button('Réinitialiser')
        self.reset.clicked.connect(lambda: reset(self.side))
        sides = QHBoxLayout()
        sides.addWidget(self.yellow)
        sides.addWidget(self.blue)
        actions = QHBoxLayout()
        for button in (self.calibrate, self.relaunch, self.cancel, self.reset):
            actions.addWidget(button)
        layout = QVBoxLayout(page)
        layout.addLayout(sides)
        layout.addWidget(self.headline, 1)
        layout.addWidget(self.advice, 1)
        layout.addLayout(actions)
        return page

    def _strategy_page(self, select_strategy: Callable[[str], None]) -> QWidget:
        page = QWidget()
        self.strategy = QComboBox()
        self.strategy.setObjectName('strategy')
        # Only an operator choice asks the engine; render() never emits it.
        self.strategy.activated.connect(lambda _: select_strategy(self.strategy.currentText()))
        self.show_on_map = _button('Voir sur la carte')
        self.show_on_map.clicked.connect(self._show_strategy_on_map)
        self.show_on_map.setVisible(self.table is not None)
        choice = QHBoxLayout()
        choice.addWidget(QLabel('Thème joué'))
        choice.addWidget(self.strategy, 1)
        layout = QVBoxLayout(page)
        layout.addLayout(choice)
        layout.addWidget(self.show_on_map)
        layout.addStretch(1)
        return page

    def _map_page(self) -> QWidget:
        page = QWidget()
        self.pose = _label()
        # A display preference of the operator, not a robot state: the screen
        # keeps it locally and it changes nothing on the robot.
        self.overlay = QCheckBox('Afficher la stratégie')
        self.overlay.setObjectName('overlay')
        if self.table is not None:
            self.overlay.toggled.connect(self.table.set_overlay_visible)
        else:
            self.overlay.setVisible(False)
        side = QVBoxLayout()
        side.addWidget(self.pose)
        side.addWidget(self.overlay)
        side.addStretch(1)
        self._map_slot = QHBoxLayout(page)
        self._map_slot.addLayout(side, 1)
        return page

    def _match_page(self) -> QWidget:
        page = QWidget()
        self.match_headline = _label('headline', centred=True)
        self.match_advice = _label(centred=True)
        text = QVBoxLayout()
        text.addWidget(self.match_headline, 1)
        text.addWidget(self.match_advice, 1)
        self._match_slot = QHBoxLayout(page)
        self._match_slot.addLayout(text, 1)
        return page

    @property
    def side(self) -> Side:
        """Return the colour the operator selected."""
        return Side.BLUE if self.blue.isChecked() else Side.YELLOW

    @property
    def page(self) -> Page:
        """Return the page on screen."""
        return self.navigator.current

    def go_to(self, page: Page) -> None:
        """Show a page, remembering the way back."""
        self._go(lambda: self.navigator.go_to(page))

    def _go(self, move: Callable[[], None]) -> None:
        move()
        self._show_page()

    def _show_strategy_on_map(self) -> None:
        self.overlay.setChecked(True)
        self.go_to(Page.MAP)

    def _show_page(self) -> None:
        page = self.navigator.current
        # One table, drawn on whichever page shows it: map or match.
        if self.table is not None and page in (Page.MAP, Page.MATCH):
            slot = self._map_slot if page is Page.MAP else self._match_slot
            slot.insertWidget(0, self.table, 2)
        self.pages.setCurrentWidget(self._page_widgets[page])
        self.title.setText(page.value)
        self.back.setEnabled(self.navigator.can_go_back)
        self.home.setEnabled(self.navigator.can_go_home)

    def render(self, view: ScreenView) -> None:
        """Display one view; nothing here decides what is allowed."""
        if view.locked != self.navigator.locked:
            self._go(lambda: self.navigator.set_locked(view.locked))
        self.status.setText(view.status)
        self.status.setStyleSheet(f'background: {LEVEL_COLOURS[view.level]};')
        self.pose.setText(view.pose)
        if self.table is not None:
            self.table.show_estimate(
                view.estimate, view.estimate_bounds, view.estimate_valid, view.scan,
            )
            self.table.show_strategy(view.overlay_places, view.overlay_route)
        for headline, advice in (
            (self.home_headline, self.home_advice), (self.headline, self.advice),
            (self.match_headline, self.match_advice),
        ):
            headline.setText(view.headline)
            advice.setText(view.advice)
        self.tiles[Page.STRATEGY].setText(f'Stratégie\n{view.strategy or "aucune"}')
        if view.side is not None:
            # The match holds the side; setChecked never emits buttonClicked.
            (self.blue if view.side is Side.BLUE else self.yellow).setChecked(True)
        for button in (self.yellow, self.blue):
            button.setEnabled(view.can_choose_side)
        self.reset.setEnabled(view.can_reset)
        offered = [self.strategy.itemText(i) for i in range(self.strategy.count())]
        if offered != list(view.strategies):
            self.strategy.clear()
            self.strategy.addItems(list(view.strategies))
        self.strategy.setCurrentText(view.strategy)
        self.strategy.setEnabled(view.can_choose_strategy)
        self._match_action = view.match_action
        self.match.setText(view.match_text)
        self.match.setEnabled(view.match_enabled)
        self.calibrate.setEnabled(view.can_calibrate)
        self.relaunch.setEnabled(view.can_relaunch)
        self.cancel.setEnabled(view.can_cancel)
        self._estop_active = view.estop_active
        self.stop.setObjectName('rearm' if view.estop_active else 'stop')
        self.stop.setText('Réarmer l’arrêt logiciel' if view.estop_active else 'ARRÊT')
        # A changed object name only restyles after a polish pass.
        self.stop.style().unpolish(self.stop)
        self.stop.style().polish(self.stop)
