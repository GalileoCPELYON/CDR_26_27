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

"""Qt display of the operator screen: shows a ScreenView, forwards touches."""

from __future__ import annotations

from typing import Callable, Optional

from galileo_config import ProjectConfig
from galileo_hmi.screen_model import Level, MatchAction, Placement, ScreenView, Side
from galileo_hmi.table_view import TableView
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


# Sized for a ~6 inch 800 x 480 panel: every touch target is at least 64 px.
MINIMUM_SIZE = (800, 480)
# Windowed size once the table view shares the width with the instructions.
TABLE_WINDOW_SIZE = (1200, 600)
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
QComboBox#strategy { min-height: 64px; }
QCheckBox#overlay { min-height: 64px; }
QCheckBox#overlay::indicator { width: 36px; height: 36px; }
QLabel#headline { font-size: 28px; font-weight: bold; }
"""


class OperatorWindow(QWidget):
    """Touch screen layout; every decision comes from the ScreenView."""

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

        self.status = QLabel()
        self.status.setWordWrap(True)
        self.pose = QLabel()
        self.pose.setWordWrap(True)

        self.yellow = QPushButton('JAUNE')
        self.yellow.setObjectName('yellow')
        self.blue = QPushButton('BLEU')
        self.blue.setObjectName('blue')
        self._sides = QButtonGroup(self)
        self._sides.setExclusive(True)
        for button in (self.yellow, self.blue):
            button.setCheckable(True)
            self._sides.addButton(button)
        (self.blue if initial_side is Side.BLUE else self.yellow).setChecked(True)
        # Only an operator touch changes team; render() never emits it.
        self._sides.buttonClicked.connect(lambda _: select_side(self.side))

        self.strategy = QComboBox()
        self.strategy.setObjectName('strategy')
        # Only an operator choice asks the engine; render() never emits it.
        self.strategy.activated.connect(lambda _: select_strategy(self.strategy.currentText()))

        # A display preference of the operator, not a robot state: the screen
        # keeps it locally and it changes nothing on the robot.
        self.overlay = QCheckBox('Afficher sur la carte')
        self.overlay.setObjectName('overlay')

        self.headline = QLabel()
        self.headline.setObjectName('headline')
        self.headline.setWordWrap(True)
        self.headline.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.advice = QLabel()
        self.advice.setWordWrap(True)
        self.advice.setAlignment(Qt.AlignmentFlag.AlignCenter)

        self.calibrate = QPushButton('Calibrer depuis le coin')
        self.calibrate.clicked.connect(
            lambda: self._start(self.side, Placement.PLACED_AT_CORNER),
        )
        self.relaunch = QPushButton('Relancer sur place')
        self.relaunch.clicked.connect(
            lambda: self._start(self.side, Placement.KEEP_ESTIMATE),
        )
        self.cancel = QPushButton('Annuler')
        self.cancel.clicked.connect(cancel_sequence)
        self.reset = QPushButton('Réinitialiser')
        self.reset.clicked.connect(lambda: reset(self.side))
        self.stop = QPushButton()
        self.stop.clicked.connect(lambda: self._set_estop(not self._estop_active))
        # One contextual button follows the match: arm, pull (simulation),
        # time left, new match. Its action comes from the last view only.
        self._match_action = MatchAction.NONE
        self.match = QPushButton()
        self.match.setObjectName('match')
        self.match.clicked.connect(lambda: match_action(self._match_action))

        sides = QHBoxLayout()
        sides.addWidget(self.yellow)
        sides.addWidget(self.blue)
        actions = QHBoxLayout()
        for button in (self.calibrate, self.relaunch, self.cancel, self.reset):
            actions.addWidget(button)
        information = QVBoxLayout()
        information.addWidget(self.status)
        information.addWidget(self.pose)
        information.addLayout(sides)
        strategy = QHBoxLayout()
        strategy.addWidget(QLabel('Stratégie'))
        strategy.addWidget(self.strategy, 1)
        strategy.addWidget(self.overlay)
        information.addLayout(strategy)
        information.addWidget(self.headline, 1)
        information.addWidget(self.advice, 1)
        # Without configuration there is no table to draw: the controls alone.
        self.table = TableView(config, table_image) if config is not None else None
        if self.table is not None:
            self.overlay.toggled.connect(self.table.set_overlay_visible)
        else:
            self.overlay.setVisible(False)
        top = QHBoxLayout()
        if self.table is not None:
            top.addWidget(self.table, 1)
            self.resize(*TABLE_WINDOW_SIZE)
        top.addLayout(information, 1)
        # Touch targets keep the full width whatever the top shows.
        layout = QVBoxLayout(self)
        layout.addLayout(top, 1)
        layout.addLayout(actions)
        bottom = QHBoxLayout()
        bottom.addWidget(self.match, 1)
        bottom.addWidget(self.stop, 1)
        layout.addLayout(bottom)

    @property
    def side(self) -> Side:
        """Return the colour the operator selected."""
        return Side.BLUE if self.blue.isChecked() else Side.YELLOW

    def render(self, view: ScreenView) -> None:
        """Display one view; nothing here decides what is allowed."""
        self.status.setText(view.status)
        self.status.setStyleSheet(
            f'background: {LEVEL_COLOURS[view.level]}; color: white; padding: 8px;'
        )
        self.pose.setText(view.pose)
        if self.table is not None:
            self.table.show_estimate(
                view.estimate, view.estimate_bounds, view.estimate_valid, view.scan,
            )
            self.table.show_strategy(view.overlay_places, view.overlay_route)
        self.headline.setText(view.headline)
        self.advice.setText(view.advice)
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
