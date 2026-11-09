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

"""Strategy editor window: one theme, its places, its plan, its timing."""

from __future__ import annotations

import copy
from dataclasses import replace
import math
import os
from pathlib import Path
import re
import shutil
import tempfile
from typing import Callable, Dict, List, Optional, Set, Tuple

from galileo_config import Pose, ProjectConfig
from galileo_config.configuration import PUT_ROLES
from galileo_config.geometry import normalize_angle
from galileo_strategy_editor.action_dialog import ActionChoices, ActionDialog, TITLES
from galileo_strategy_editor.canvas import HEADING_STEP, Mode, TableCanvas
from galileo_strategy_editor.cards import card, CardDelegate, CardState
from galileo_strategy_editor.import_dialog import ImportChoice, ImportDialog
from galileo_strategy_editor.sequences import (
    Action,
    bind,
    carried,
    describe,
    file_name,
    groups,
    Kind,
    NEAREST_WALL,
    PARAMETER_NAME,
    PLACED,
    render_sequence,
    RESERVED,
    route,
    Sequence,
    SEQUENCE_NAME,
    sequence_problems,
    STONE_ROLES,
)
from galileo_strategy_editor.sim_panel import Played, SimPanel, Simulation
from galileo_strategy_editor.step_options import StepOptionsDialog
from galileo_strategy_editor.style import BAD, GOOD, MUTED, STYLE, WARN
from galileo_strategy_editor.theme import (
    ActuatorMove,
    dump_points,
    estimate,
    flags_raised,
    HOME_DEFAULT,
    map_steps,
    Motion,
    parse_tree,
    Plan,
    plan_carried,
    plan_route,
    problems,
    render_tree,
    Step,
    step_route,
    Timing,
)
from galileo_strategy_editor.timeline import TimelineBar
from galileo_strategy_editor.transfer import import_parts, read_parts, ThemeParts
from galileo_strategy_editor.validation import validate_theme
from python_qt_binding.QtCore import QPointF, Qt
from python_qt_binding.QtGui import QKeySequence
from python_qt_binding.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMenu,
    QMessageBox,
    QPushButton,
    QSplitter,
    QStyledItemDelegate,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)


# QShortcut lives in QtWidgets with Qt 5 and in QtGui with Qt 6.
try:
    from python_qt_binding.QtWidgets import QShortcut
except ImportError:  # pragma: no cover - depends on the Qt of the image
    from python_qt_binding.QtGui import QShortcut  # type: ignore[no-redef]

NAME = re.compile(r'^[a-z][a-z0-9_]*$')
# Arriving home with less than this left is shown as a risk.
TIGHT_MARGIN = 5.0
GRIDS = (('Grille 1 cm', 0.01), ('Grille 5 cm', 0.05), ('Libre', 0.0))
HINTS = {
    Mode.SELECT: 'Glisser un lieu pour le déplacer, sa poignée ronde pour le tourner '
                 '(Maj : angle libre). Double-clic : ajouter au plan. Clic droit : menu.',
    Mode.ADD: 'Cliquer sur la table pour poser un lieu. Échap pour revenir à la sélection.',
}
UNDO_DEPTH = 100

Snapshot = Tuple[
    Dict[str, Pose], Dict[str, str], Dict[str, str], Optional[Plan], str,
    Dict[str, Sequence], Set[str]]
# The actions a sequence offers, by what they act on.
ACTION_MENU = (
    ('Déplacement', (Kind.GO, Kind.TRANSLATE, Kind.CONTACT, Kind.ROTATE, Kind.RECALIBRATE)),
    ('Mécanisme', (Kind.ACTUATOR,)),
    ('Temps', (Kind.WAIT,)),
    ('Mémoire du match', (Kind.FLAG, Kind.TAKE, Kind.PUT)),
)
# Stripe of a card, by what it acts on: the sections of ACTION_MENU.
SECTION_ACCENTS = {
    'Déplacement': '#1e88e5', 'Mécanisme': '#00897b', 'Temps': '#90a4ae',
    'Mémoire du match': '#8e24aa',
}
KIND_ACCENTS = {
    kind: SECTION_ACCENTS[section] for section, kinds in ACTION_MENU for kind in kinds}
# A plan step that plays a sequence; one that goes or waits takes its action's.
CALL_ACCENT = '#f4511e'
NO_ELEMENT = '(aucun)'
NOTHING_BEFORE_HOME = 'ne rien bouger'


class ElementDelegate(QStyledItemDelegate):
    """Choose the map element a place serves among those the rules' map names."""

    def __init__(self, names: List[str], parent: QWidget) -> None:
        super().__init__(parent)
        self._names = names

    def createEditor(  # noqa: N802 (Qt override)
        self, parent: QWidget, _option: object, _index: object,
    ) -> QWidget:
        box = QComboBox(parent)
        box.addItems([NO_ELEMENT, *self._names])
        return box

    def setEditorData(self, editor: QWidget, index: object) -> None:  # noqa: N802
        if isinstance(editor, QComboBox):
            editor.setCurrentText(index.data() or NO_ELEMENT)  # type: ignore[attr-defined]

    def setModelData(  # noqa: N802 (Qt override)
        self, editor: QWidget, model: object, index: object,
    ) -> None:
        if isinstance(editor, QComboBox):
            text = editor.currentText()
            model.setData(index, '' if text == NO_ELEMENT else text)  # type: ignore[attr-defined]


def _hint(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName('hint')
    label.setWordWrap(True)
    return label


def _row(*widgets: object) -> QHBoxLayout:
    """Lay widgets out left to right; None stands for the stretch."""
    row = QHBoxLayout()
    for widget in widgets:
        if widget is None:
            row.addStretch(1)
        else:
            row.addWidget(widget)  # type: ignore[arg-type]
    return row


class EditorWindow(QWidget):
    """Edit a theme of galileo_strategy in its source folder."""

    def __init__(
        self, config: ProjectConfig, motion: Motion, themes_dir: Path, table_image: str = '',
        simulation: Optional[Simulation] = None,
    ) -> None:
        super().__init__()
        self.resize(1480, 860)
        self.setObjectName('editor')
        self.setStyleSheet(STYLE)
        self._config, self._themes_dir = config, themes_dir
        # Timed along the routes navigation drives, around the stones (ADR-041).
        self._motion = motion.on(config)
        self._points: Dict[str, Pose] = {}
        # Edges some places recalibrate against (ADR-032): kept, not edited here.
        self._walls: Dict[str, str] = {}
        # Map element each place serves (game_map, field.yaml), by its yellow name.
        self._anchors: Dict[str, str] = {}
        self._plan: Optional[Plan] = Plan()
        # Sequences of the theme by name, and editor-made files to delete on save.
        self._sequences: Dict[str, Sequence] = {}
        self._removed_files: Set[str] = set()
        self._sequence = ''
        self._theme = ''
        self._selected = ''
        self._dirty = False
        self._refreshing = False
        self._undo: List[Snapshot] = []
        self._redo: List[Snapshot] = []
        # Asked before losing unsaved work; replaced in tests.
        self.confirm_discard: Callable[[], bool] = self._ask_discard
        # A choice among a few names; replaced in tests.
        self.ask_item: Callable[[str, List[str], str], Optional[str]] = self._ask_item
        # Every value of one sequence action, in one dialog; replaced in tests.
        self.ask_action: Callable[
            [Kind, ActionChoices, Optional[Action]], Optional[Action]] = self._ask_action_dialog
        # A plan step and its decisions (ADR-036), in one dialog; replaced in tests.
        self.ask_options: Callable[[Step], Optional[Step]] = self._ask_options
        # Places and sequences to take from another theme; replaced in tests.
        self.ask_import: Callable[[], Optional[ImportChoice]] = self._ask_import

        self.canvas = TableCanvas(config, table_image)
        # Tries the theme in Gazebo beside the editor; absent without ROS.
        self.sim_panel: Optional[SimPanel] = None if simulation is None else SimPanel(
            simulation, lambda: self._theme, self._saved_for_simulation,
            self.sequence_to_play, self.canvas.set_robot, self.canvas.clear_trail)
        self._build_widgets()
        self._build_layout()
        self._connect()
        self._reload_theme_list()
        self.set_mode(Mode.SELECT)

    # -- construction ---------------------------------------------------------

    def _build_widgets(self) -> None:
        # Header: which theme, undo, and whether it is saved.
        self.theme_box = QComboBox()
        self.theme_box.setMinimumContentsLength(16)
        self.new_button = QPushButton('Nouveau thème…')
        self.import_button = QPushButton('⇩ Importer…')
        self.import_button.setToolTip(
            'Prendre des lieux et des séquences d’un autre thème')
        self.undo_button = QPushButton('↶ Annuler')
        self.undo_button.setToolTip('Annuler (Ctrl+Z)')
        self.redo_button = QPushButton('↷ Rétablir')
        self.redo_button.setToolTip('Rétablir (Ctrl+Maj+Z)')
        self.save_state = QLabel()
        self.save_button = QPushButton('Enregistrer')
        self.save_button.setObjectName('primary')
        self.save_button.setToolTip(
            'Enregistrer (Ctrl+S) : le moteur de stratégie vérifie le thème avant d’écrire')
        # Above the table: what a click does, and what is drawn.
        self.select_button = QPushButton('Sélection (V)')
        self.add_button = QPushButton('+ Ajouter un lieu (A)')
        self._modes = QButtonGroup(self)
        for button in (self.select_button, self.add_button):
            button.setCheckable(True)
            self._modes.addButton(button)
        self.select_button.setChecked(True)
        self.grid_box = QComboBox()
        self.grid_box.addItems([label for label, _ in GRIDS])
        self.grid_box.setToolTip('Pas des déplacements à la souris')
        self.names_box = QCheckBox('Noms')
        self.names_box.setChecked(True)
        self.names_box.setToolTip('Écrire le nom de chaque lieu ; sinon seulement au survol')
        self.mirror_box = QCheckBox('Côté bleu')
        self.mirror_box.setToolTip('Montrer en transparence les lieux miroités côté bleu')
        self.layout_box = QCheckBox('Plan initial')
        self.layout_box.setChecked(True)
        self.layout_box.setToolTip(
            'Zones et pierres nominales — ' + self._config.field.game_map.rules_version
            + '. Contours issus du règlement ; les pierres en pointillés sont des '
            'positions initiales supposées, pas des obstacles détectés.')
        self.status = _hint('')
        # Places tab.
        self.places = QTableWidget(0, 5)
        self.places.setHorizontalHeaderLabels(
            ['Lieu', 'x (m)', 'y (m)', 'cap (°)', 'Élément de la carte'])
        self.places.horizontalHeaderItem(4).setToolTip(
            'Élément du plan réglementaire que sert le lieu (game_map de field.yaml), '
            'désigné par son nom côté jaune ; vide pour un simple point de passage.')
        header = self.places.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for column in (1, 2, 3):
            header.setSectionResizeMode(column, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        self.places.verticalHeader().setVisible(False)
        self.places.setAlternatingRowColors(True)
        self.places.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.places.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.places.setItemDelegateForColumn(4, ElementDelegate(
            list(self._config.element_names), self.places))
        self.go_button = QPushButton('+ Aller ici dans le plan')
        self.go_button.setToolTip('Ajouter au plan une étape qui va à ce lieu (Entrée)')
        self.duplicate_button = QPushButton('Dupliquer')
        self.duplicate_button.setToolTip('Ctrl+D')
        self.turn_left_button = QPushButton('↺ 15°')
        self.turn_left_button.setToolTip('Tourner à gauche (Q)')
        self.turn_right_button = QPushButton('↻ 15°')
        self.turn_right_button.setToolTip('Tourner à droite (E)')
        self.delete_place_button = QPushButton('Supprimer')
        self.delete_place_button.setToolTip('Supprimer le lieu et les étapes qui y vont (Suppr)')
        # Plan tab.
        self.custom_label = QLabel(
            'Arbre écrit à la main : seuls les lieux se modifient ici ; '
            'l’arbre se retouche dans Groot2.')
        self.custom_label.setWordWrap(True)
        self.custom_label.setObjectName('notice')
        self.steps = QListWidget()
        self.steps.setObjectName('cards')
        # Reordering by dragging works with a mouse and a trackpad alike.
        self.steps.setDragDropMode(QAbstractItemView.DragDropMode.InternalMove)
        self.steps.setItemDelegate(CardDelegate(self.steps))
        self.step_menu = QMenu(self)
        self.add_step_button = QPushButton('+ Ajouter une étape')
        self.add_step_button.setMenu(self.step_menu)
        self.options_button = QPushButton('Modifier…')
        self.options_button.setToolTip(
            'Ce que fait l’étape, quand la jouer, que faire si elle échoue, '
            'que retenir si elle réussit (double-clic, Entrée)')
        self.up_button = QPushButton('↑')
        self.up_button.setToolTip('Monter l’étape')
        self.down_button = QPushButton('↓')
        self.down_button.setToolTip('Descendre l’étape')
        self.remove_step_button = QPushButton('Retirer')
        self.remove_step_button.setToolTip('Retirer l’étape du plan (Suppr)')
        self.home_box = QComboBox()
        self.margin_spin = QDoubleSpinBox()
        self.margin_spin.setRange(0.0, self._config.field.match_duration)
        self.margin_spin.setSuffix(' s')
        self.before_home_box = QComboBox()
        self.before_home_box.setToolTip(
            'Joué même si le temps a coupé une étape : l’ascenseur levé rapporte '
            'une pile restée sous les ventouses au lieu d’y ancrer le robot')
        # What each entry of before_home_box puts in place, in its order.
        self._home_moves: List[Optional[ActuatorMove]] = []
        self.timeline_bar = TimelineBar()
        self.timeline = QLabel()
        self.timeline.setWordWrap(True)
        self.timeline.setTextFormat(Qt.TextFormat.RichText)
        # Sequences tab.
        self.sequence_list = QListWidget()
        self.sequence_list.setSpacing(2)
        self.new_sequence_button = QPushButton('+ Nouvelle…')
        self.rename_sequence_button = QPushButton('Renommer…')
        self.delete_sequence_button = QPushButton('Supprimer')
        self.sequence_description = QLineEdit()
        self.sequence_description.setPlaceholderText('À quoi sert cette séquence')
        self.parameters_label = QLabel()
        self.add_parameter_button = QPushButton('+ Paramètre…')
        self.remove_parameter_button = QPushButton('− Paramètre…')
        self.hand_written_label = QLabel(
            'Écrite à la main : elle se joue depuis le plan, et se retouche dans Groot2.')
        self.hand_written_label.setWordWrap(True)
        self.hand_written_label.setObjectName('notice')
        self.actions = QListWidget()
        self.actions.setObjectName('cards')
        self.actions.setDragDropMode(QAbstractItemView.DragDropMode.InternalMove)
        self.actions.setItemDelegate(CardDelegate(self.actions))
        self.action_menu = QMenu(self)
        for section, kinds in ACTION_MENU:
            self.action_menu.addSection(section)
            for kind in kinds:
                self.action_menu.addAction(
                    TITLES[kind], lambda kind=kind: self.add_action(kind))
        self.add_action_button = QPushButton('+ Ajouter une action')
        self.add_action_button.setMenu(self.action_menu)
        self.edit_action_button = QPushButton('Modifier…')
        self.edit_action_button.setToolTip('Modifier l’action (double-clic, Entrée)')
        self.together_button = QPushButton('∥ En même temps')
        self.together_button.setToolTip('Faire cette action en même temps que la précédente')
        self.together_button.setCheckable(True)
        self.action_up_button = QPushButton('↑')
        self.action_up_button.setToolTip('Monter l’action')
        self.action_down_button = QPushButton('↓')
        self.action_down_button.setToolTip('Descendre l’action')
        self.remove_action_button = QPushButton('Retirer')
        self.remove_action_button.setToolTip('Retirer l’action (Suppr)')
        for arrow in (self.up_button, self.down_button, self.action_up_button,
                      self.action_down_button):
            arrow.setFixedWidth(40)
        # Under the tabs: what the engine would refuse, and the last result.
        self.problems_title = QLabel()
        # Whether the engine would take the theme, always in sight.
        self.check_state = QLabel()
        self.problems = QListWidget()
        self.problems.setToolTip('Cliquer sur un problème pour aller à ce qu’il concerne')
        self.messages = QLabel()
        self.messages.setWordWrap(True)

    def _build_layout(self) -> None:
        topbar = QFrame()
        topbar.setObjectName('topbar')
        brand = QLabel('◆ Galileo · Stratégie')
        brand.setObjectName('brand')
        header = _row(brand, self.theme_box, self.new_button, self.import_button)
        header.setContentsMargins(14, 8, 14, 8)
        header.setSpacing(8)
        header.insertSpacing(1, 18)
        header.addSpacing(18)
        for widget in (self.undo_button, self.redo_button):
            header.addWidget(widget)
        header.addStretch(1)
        header.addWidget(self.save_state)
        header.addWidget(self.save_button)
        topbar.setLayout(header)
        tools = _row(self.select_button, self.add_button, _hint('  Grille'), self.grid_box,
                     _hint('   Afficher'), self.names_box, self.mirror_box, self.layout_box, None)
        tools.setSpacing(6)
        left = QVBoxLayout()
        left.setContentsMargins(10, 8, 4, 8)
        left.addLayout(tools)
        left.addWidget(self.canvas, 1)
        if self.sim_panel is not None:
            left.addWidget(self.sim_panel)
        self._places_page = self._places_tab()
        self._sequences_page = self._sequences_tab()
        self._plan_page = self._plan_tab()
        self.tabs = QTabWidget()
        # In the order a theme is written: places, then sequences, then the plan.
        self.tabs.addTab(self._places_page, 'Lieux')
        self.tabs.addTab(self._sequences_page, 'Séquences')
        self.tabs.addTab(self._plan_page, 'Plan de match')
        self.tabs.setCurrentWidget(self._plan_page)
        self.problems_box = QFrame()
        self.problems_box.setObjectName('problems')
        problems = QVBoxLayout(self.problems_box)
        problems.setContentsMargins(8, 6, 8, 6)
        problems.addWidget(self.problems_title)
        problems.addWidget(self.problems)
        side = QVBoxLayout()
        side.setContentsMargins(4, 4, 10, 8)
        side.addWidget(self.tabs, 1)
        side.addWidget(self.problems_box)
        side.addWidget(self.messages)
        # The operator gives the table or the lists more room by dragging.
        self.splitter = QSplitter(Qt.Orientation.Horizontal)
        for part in (left, side):
            holder = QWidget()
            holder.setLayout(part)
            self.splitter.addWidget(holder)
        self.splitter.setStretchFactor(0, 3)
        self.splitter.setStretchFactor(1, 2)
        self.splitter.setSizes([860, 600])
        self.status.setWordWrap(False)
        statusbar = QFrame()
        statusbar.setObjectName('statusbar')
        status = _row(self.status, None, self.check_state)
        status.setContentsMargins(12, 4, 12, 4)
        statusbar.setLayout(status)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        layout.addWidget(topbar)
        layout.addWidget(self.splitter, 1)
        layout.addWidget(statusbar)

    def _places_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.addWidget(self.places, 1)
        layout.addLayout(_row(self.go_button, None, self.duplicate_button,
                              self.turn_left_button, self.turn_right_button,
                              self.delete_place_button))
        layout.addWidget(_hint(
            'Double-cliquer une cellule pour la modifier. Sur la table : flèches pour '
            'déplacer de 1 cm (Maj : 5 cm), Q / E pour tourner, Entrée pour ajouter au plan.'))
        return tab

    def _plan_tab(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.addWidget(self.custom_label)
        layout.addWidget(self.steps, 1)
        layout.addLayout(_row(self.add_step_button, self.options_button, None,
                              self.up_button, self.down_button, self.remove_step_button))
        layout.addWidget(_hint(
            'Double-clic sur une étape : la modifier. Glisser pour réordonner. '
            'Les numéros sont ceux de la table.'))
        home = QGroupBox('Fin de match')
        home_layout = QVBoxLayout(home)
        home_layout.addLayout(_row(
            QLabel('Rentrer à'), self.home_box, QLabel('quand il reste moins de'),
            self.margin_spin, None))
        home_layout.addLayout(_row(QLabel('Avant de rouler :'), self.before_home_box, None))
        layout.addWidget(home)
        timing = QGroupBox('Durée estimée')
        timing_layout = QVBoxLayout(timing)
        timing_layout.addWidget(self.timeline_bar)
        timing_layout.addWidget(self.timeline)
        layout.addWidget(timing)
        return tab

    def _sequences_tab(self) -> QWidget:
        tab = QWidget()
        # The sequences on top, the one chosen below: the tab stays narrow.
        chooser = QVBoxLayout()
        for button in (self.new_sequence_button, self.rename_sequence_button,
                       self.delete_sequence_button):
            chooser.addWidget(button)
        chooser.addStretch(1)
        top = QHBoxLayout()
        top.addWidget(self.sequence_list, 1)
        top.addLayout(chooser)
        self.sequence_list.setMaximumHeight(130)
        layout = QVBoxLayout(tab)
        layout.addLayout(top)
        layout.addWidget(self.sequence_description)
        layout.addLayout(_row(self.parameters_label, None, self.add_parameter_button,
                              self.remove_parameter_button))
        layout.addWidget(self.hand_written_label)
        layout.addWidget(self.actions, 1)
        layout.addLayout(_row(self.add_action_button, self.edit_action_button,
                              self.together_button, None, self.action_up_button,
                              self.action_down_button, self.remove_action_button))
        layout.addWidget(_hint(
            'Une séquence s’appelle depuis le plan avec ses lieux ; la table la montre '
            'jouée au lieu sélectionné. Double-clic sur une action : la modifier.'))
        return tab

    def _connect(self) -> None:
        self.theme_box.activated.connect(
            lambda _: self._switch_theme(self.theme_box.currentText()))
        self.new_button.clicked.connect(self._ask_new_theme)
        self.import_button.clicked.connect(self._ask_and_import)
        self.save_button.clicked.connect(self.save)
        self.select_button.clicked.connect(lambda: self.set_mode(Mode.SELECT))
        self.add_button.clicked.connect(lambda: self.set_mode(Mode.ADD))
        self.grid_box.currentIndexChanged.connect(self._set_grid)
        self.mirror_box.toggled.connect(lambda _: self.refresh())
        self.names_box.toggled.connect(self.canvas.set_names_visible)
        self.layout_box.toggled.connect(self.canvas.set_initial_layout_visible)
        self.undo_button.clicked.connect(self.undo)
        self.redo_button.clicked.connect(self.redo)
        self.go_button.clicked.connect(lambda: self._add_go_to(self._selected))
        self.duplicate_button.clicked.connect(self.duplicate_selected)
        self.turn_left_button.clicked.connect(lambda: self.turn_selected(HEADING_STEP))
        self.turn_right_button.clicked.connect(lambda: self.turn_selected(-HEADING_STEP))
        self.delete_place_button.clicked.connect(lambda: self.delete_place(self._selected))
        self.canvas.placeAdded.connect(self.add_place)
        self.canvas.placeMoved.connect(self._move_place)
        self.canvas.placeTurnedTo.connect(self._turn_place_to)
        self.canvas.placeSelected.connect(self._select)
        self.canvas.placeActivated.connect(self._add_go_to)
        self.canvas.menuRequested.connect(self._show_menu)
        self.canvas.dragStarted.connect(self._checkpoint)
        self.canvas.cursorMoved.connect(self._show_cursor)
        self.places.itemChanged.connect(self._on_place_edited)
        self.places.currentCellChanged.connect(self._on_row_changed)
        self.steps.model().rowsMoved.connect(self._on_steps_dragged)
        self.steps.itemDoubleClicked.connect(
            lambda item: self.edit_step_options(self.steps.row(item)))
        self.steps.currentRowChanged.connect(lambda _: self._show_choice())
        self.step_menu.aboutToShow.connect(self._fill_step_menu)
        self.up_button.clicked.connect(lambda: self._move_step(-1))
        self.down_button.clicked.connect(lambda: self._move_step(1))
        self.remove_step_button.clicked.connect(self._remove_step)
        self.options_button.clicked.connect(
            lambda: self.edit_step_options(self.steps.currentRow()))
        self.home_box.activated.connect(lambda _: self._set_home(self.home_box.currentText()))
        self.margin_spin.valueChanged.connect(self._set_margin)
        self.before_home_box.activated.connect(lambda _: self._set_before_home(
            self._home_moves[self.before_home_box.currentIndex()]))
        self.timeline_bar.stepClicked.connect(self._pick_step)
        self.tabs.currentChanged.connect(lambda _: self.refresh())
        self.sequence_list.currentRowChanged.connect(self._on_sequence_row)
        self.new_sequence_button.clicked.connect(self._ask_new_sequence)
        self.rename_sequence_button.clicked.connect(self._ask_rename_sequence)
        self.delete_sequence_button.clicked.connect(
            lambda: self.delete_sequence(self._sequence))
        self.sequence_description.editingFinished.connect(
            lambda: self.describe_sequence(self.sequence_description.text()))
        self.add_parameter_button.clicked.connect(self._ask_add_parameter)
        self.remove_parameter_button.clicked.connect(self._ask_remove_parameter)
        self.actions.itemDoubleClicked.connect(
            lambda item: self.edit_action(self.actions.row(item)))
        self.actions.currentRowChanged.connect(lambda _: self._show_choice())
        self.actions.model().rowsMoved.connect(self._on_actions_dragged)
        self.edit_action_button.clicked.connect(
            lambda: self.edit_action(self.actions.currentRow()))
        self.together_button.clicked.connect(self.toggle_together)
        self.action_up_button.clicked.connect(lambda: self._move_action(-1))
        self.action_down_button.clicked.connect(lambda: self._move_action(1))
        self.remove_action_button.clicked.connect(self._remove_action)
        self.problems.itemClicked.connect(
            lambda item: self.go_to_problem(item.data(Qt.ItemDataRole.UserRole)))
        shortcuts = (
            (QKeySequence.StandardKey.Undo, self.undo),
            (QKeySequence.StandardKey.Redo, self.redo),
            ('Ctrl+Y', self.redo),
            (QKeySequence.StandardKey.Save, self.save),
            ('Ctrl+D', self.duplicate_selected),
        )
        for keys, action in shortcuts:
            QShortcut(QKeySequence(keys), self).activated.connect(action)
        # Single keys act on one widget only, never while typing in a cell.
        local_keys = (
            (self.canvas, 'Delete', lambda: self.delete_place(self._selected)),
            (self.canvas, 'Backspace', lambda: self.delete_place(self._selected)),
            (self.canvas, 'Escape', self._escape),
            (self.canvas, 'A', lambda: self.set_mode(Mode.ADD)),
            (self.canvas, 'V', lambda: self.set_mode(Mode.SELECT)),
            (self.canvas, 'Q', lambda: self.turn_selected(HEADING_STEP)),
            (self.canvas, 'E', lambda: self.turn_selected(-HEADING_STEP)),
            (self.canvas, 'Return', lambda: self._add_go_to(self._selected)),
            (self.canvas, 'Left', lambda: self.nudge_selected(-1, 0)),
            (self.canvas, 'Right', lambda: self.nudge_selected(1, 0)),
            (self.canvas, 'Up', lambda: self.nudge_selected(0, 1)),
            (self.canvas, 'Down', lambda: self.nudge_selected(0, -1)),
            (self.canvas, 'Shift+Left', lambda: self.nudge_selected(-5, 0)),
            (self.canvas, 'Shift+Right', lambda: self.nudge_selected(5, 0)),
            (self.canvas, 'Shift+Up', lambda: self.nudge_selected(0, 5)),
            (self.canvas, 'Shift+Down', lambda: self.nudge_selected(0, -5)),
            (self.steps, 'Delete', self._remove_step),
            (self.steps, 'Return', lambda: self.edit_step_options(self.steps.currentRow())),
            (self.actions, 'Delete', self._remove_action),
            (self.actions, 'Return', lambda: self.edit_action(self.actions.currentRow())),
        )
        for widget, keys, action in local_keys:
            shortcut = QShortcut(QKeySequence(keys), widget)
            shortcut.setContext(Qt.ShortcutContext.WidgetShortcut)
            shortcut.activated.connect(action)

    # -- themes ---------------------------------------------------------------

    def _reload_theme_list(self, select: str = '') -> None:
        names = sorted(
            path.name for path in self._themes_dir.iterdir()
            if (path / 'points.yaml').is_file()
        ) if self._themes_dir.is_dir() else []
        self.theme_box.clear()
        self.theme_box.addItems(names)
        target = select or (names[0] if names else '')
        if target:
            self.theme_box.setCurrentText(target)
            self.load_theme(target)
        else:
            self.refresh()

    def _switch_theme(self, name: str) -> None:
        if name == self._theme:
            return
        if self._dirty and not self.confirm_discard():
            self.theme_box.setCurrentText(self._theme)
            return
        self.load_theme(name)

    def load_theme(self, name: str) -> None:
        """Read a theme folder; a hand-written tree keeps only its places editable."""
        folder = self._themes_dir / name
        parts = read_parts(folder)
        self._points, self._walls, self._anchors = parts.points, parts.walls, parts.anchors
        tree = folder / 'tree.xml'
        self._plan = parse_tree(tree.read_text(encoding='utf-8')) if tree.is_file() else Plan()
        self._sequences, self._removed_files = parts.sequences, set()
        self._sequence = next(iter(self._sequences), '')
        self._theme, self._selected, self._dirty = name, '', False
        self.theme_box.setCurrentText(name)
        self._undo.clear()
        self._redo.clear()
        self._say('')
        self.refresh()

    def new_theme(self, name: str) -> Optional[str]:
        """Start an empty theme; nothing is written before saving."""
        if not NAME.match(name):
            return 'nom de thème : lettres minuscules, chiffres et _'
        if (self._themes_dir / name).exists() or self.theme_box.findText(name) >= 0:
            return f'le thème « {name} » existe déjà'
        self._theme, self._points, self._plan = name, {}, Plan()
        self._walls, self._anchors = {}, {}
        self._sequences, self._removed_files, self._sequence = {}, set(), ''
        self._selected, self._dirty = '', True
        self._undo.clear()
        self._redo.clear()
        self.theme_box.addItem(name)
        self.theme_box.setCurrentText(name)
        self.set_mode(Mode.ADD)
        self.refresh()
        return None

    def _ask_new_theme(self) -> None:
        if self._dirty and not self.confirm_discard():
            return
        name, accepted = QInputDialog.getText(self, 'Nouveau thème', 'Nom du thème :')
        if accepted:
            problem = self.new_theme(str(name).strip())
            if problem:
                self._say(problem)

    def other_themes(self) -> List[str]:
        """Return the saved themes other than the one edited."""
        return [name for name in (self.theme_box.itemText(index)
                                  for index in range(self.theme_box.count()))
                if name != self._theme and (self._themes_dir / name / 'points.yaml').is_file()]

    def import_from(
        self, theme: str, places: List[str], sequences: List[str], overwrite: bool = False,
    ) -> str:
        """
        Take places and sequences of a saved theme; one undo step.

        A sequence brings the places it names; what differs here is kept
        unless ``overwrite``. Nothing is written before saving.
        """
        if not self._theme or theme == self._theme:
            return 'Choisir un autre thème.'
        before = self._snapshot()
        target = ThemeParts(self._points, self._walls, self._anchors, self._sequences)
        report = import_parts(target, read_parts(self._themes_dir / theme), places,
                              sequences, overwrite)
        if not report.places and not report.sequences:
            self._say(report.text())
            return report.text()
        self._undo.append(before)
        del self._undo[:-UNDO_DEPTH]
        self._redo.clear()
        for name in report.sequences:
            # A replaced sequence may take other parameters: its calls follow.
            self._update_calls(self._sequences[name])
        if report.sequences:
            self._sequence = report.sequences[0]
        self._changed()
        self._say(report.text(), good=True)
        return report.text()

    def _ask_import(self) -> Optional[ImportChoice]:
        target = ThemeParts(self._points, self._walls, self._anchors, self._sequences)
        dialog = ImportDialog(
            self.other_themes(), lambda name: read_parts(self._themes_dir / name), target, self)
        run = getattr(dialog, 'exec', None) or getattr(dialog, 'exec_')
        return dialog.choice() if run() == QDialog.DialogCode.Accepted else None

    def _ask_and_import(self) -> None:
        if not self.other_themes():
            self._say('Aucun autre thème enregistré à importer.')
            return
        chosen = self.ask_import()
        if chosen is not None:
            self.import_from(chosen.theme, chosen.places, chosen.sequences, chosen.overwrite)

    def _ask_discard(self) -> bool:
        answer = QMessageBox.question(
            self, 'Modifications non enregistrées',
            f'Le thème « {self._theme} » a des modifications non enregistrées. '
            'Les abandonner ?',
        )
        return answer == QMessageBox.StandardButton.Yes

    def closeEvent(self, event: object) -> None:  # noqa: N802 (Qt override)
        if self._dirty and not self.confirm_discard():
            event.ignore()  # type: ignore[attr-defined]
            return
        event.accept()  # type: ignore[attr-defined]

    def errors(self) -> List[str]:
        """Fast editor diagnostics; saving also runs the authoritative engine check."""
        roles = self._roles()
        found = problems(
            self._plan, self._points, self._sequences, self._walls, roles,
            self._config.robot.commandable_actuators,
        ) if self._plan is not None else []
        places = {HOME_DEFAULT: self._config.field.start_pose('yellow'), **self._points}
        for sequence in self._sequences.values():
            found.extend(sequence_problems(
                sequence, places, self._walls, self._config.robot.commandable_actuators, roles,
                self._config.robot.paces))
        if not self._points:
            found.append('ajoutez au moins un lieu')
            return found
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'points.yaml'
            path.write_text(
                dump_points(self._points, self._walls, self._anchors), encoding='utf-8')
            try:
                # The same check the bringup runs: schema, names, turning room.
                self._config.strategy_parameters(str(path))
            except ValueError as error:
                found.append(str(error).replace(str(path) + ': ', ''))
        return found

    def save(self) -> bool:
        """Write points.yaml and, for an editor-made tree, tree.xml."""
        found = self.errors()
        if found or not self._theme:
            self._say('Non enregistré : ' + '; '.join(found or ['aucun thème']))
            return False
        folder = self._themes_dir / self._theme
        problem = validate_theme(
            self._config, folder, dump_points(self._points, self._walls, self._anchors),
            render_tree(self._plan) if self._plan is not None else None,
            self._sequences, self._removed_files,
        )
        if problem:
            self._say('Non enregistré : ' + problem)
            return False
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'points.yaml').write_text(
            dump_points(self._points, self._walls, self._anchors), encoding='utf-8',
        )
        if self._plan is not None:
            (folder / 'tree.xml').write_text(render_tree(self._plan), encoding='utf-8')
        self._save_sequences(folder / 'sequences')
        installed = self._publish_installed(folder)
        self._dirty = False
        if self.sim_panel is not None:
            self.sim_panel.saved(self._theme)
        self.refresh()
        self._say(
            f'Enregistré dans {folder}.'
            + (' Relancer le bringup suffit pour le jouer.' if installed
               else ' Reconstruire galileo_strategy pour le jouer.'),
            good=True)
        return True

    def _saved_for_simulation(self) -> bool:
        """Save before trying: the engine plays only what is written."""
        return not self._dirty or self.save()

    def sequence_to_play(self) -> Optional[Played]:
        """
        Return the sequence the table shows, to play alone in the simulation.

        In its tab, at the selected place as the table draws it; in the plan,
        the selected step's call with its places.
        """
        page = self.tabs.currentWidget()
        if page is self._sequences_page:
            sequence = self._current()
            if sequence is None:
                return None
            where = self._selected if self._selected in self._points else HOME_DEFAULT
            return sequence.name, list(sequence.parameters), [where] * len(sequence.parameters)
        row = self.steps.currentRow()
        if page is self._plan_page and self._plan is not None and (
                0 <= row < len(self._plan.steps)) and self._plan.steps[row].is_call:
            step = self._plan.steps[row]
            return step.sequence, [name for name, _ in step.places], [
                place for _, place in step.places]
        return None

    def _save_sequences(self, folder: Path) -> None:
        """Write the editor-made sequences; hand-written files stay as they are."""
        for file in self._removed_files:
            (folder / file).unlink(missing_ok=True)
        self._removed_files.clear()
        for sequence in self._sequences.values():
            if not sequence.editable:
                continue
            folder.mkdir(exist_ok=True)
            sequence.file = sequence.file or file_name(sequence.name)
            path = folder / sequence.file
            text = render_sequence(sequence)
            if not path.is_file() or path.read_text(encoding='utf-8') != text:
                path.write_text(text, encoding='utf-8')

    def installed_themes(self) -> Optional[Path]:
        """Return the installed themes of this workspace, if it was built."""
        # themes/ lives in <workspace>/src/galileo_strategy/themes.
        parents = self._themes_dir.resolve().parents
        if len(parents) < 3:
            return None
        workspace = parents[2]
        installed = workspace / 'install' / 'galileo_strategy' / 'share' / 'galileo_strategy'
        return installed / 'themes' if installed.is_dir() else None

    def _publish_installed(self, folder: Path) -> bool:
        """
        Mirror a saved theme into the installed copy the bringup reads.

        Without it, the next launch would still play what the last build
        installed. The sources stay the truth: a rebuild copies the same files.
        """
        themes = self.installed_themes()
        if themes is None:
            return False
        target = themes / folder.name
        target.mkdir(parents=True, exist_ok=True)
        for source in folder.iterdir():
            copy_to = target / source.name
            # A --symlink-install build already points at the sources.
            if copy_to.exists() and os.path.samefile(source, copy_to):
                continue
            # sequences/ holds the theme's reusable subtrees (ADR-031): mirrored
            # whole, so a deleted or renamed sequence leaves nothing behind.
            if source.is_dir():
                shutil.rmtree(copy_to, ignore_errors=True)
                shutil.copytree(source, copy_to)
            else:
                shutil.copyfile(source, copy_to)
        return True

    # -- undo -----------------------------------------------------------------

    def _snapshot(self) -> Snapshot:
        return (
            dict(self._points), dict(self._walls), dict(self._anchors),
            copy.deepcopy(self._plan), self._selected,
            copy.deepcopy(self._sequences), set(self._removed_files),
        )

    def _checkpoint(self) -> None:
        """Remember the theme before a change; one call per operator gesture."""
        self._undo.append(self._snapshot())
        del self._undo[:-UNDO_DEPTH]
        self._redo.clear()

    def _restore(self, snapshot: Snapshot) -> None:
        points, walls, anchors, plan, self._selected, sequences, removed = snapshot
        self._points, self._plan = dict(points), copy.deepcopy(plan)
        self._walls, self._anchors = dict(walls), dict(anchors)
        self._sequences, self._removed_files = copy.deepcopy(sequences), set(removed)
        if self._sequence not in self._sequences:
            self._sequence = next(iter(self._sequences), '')
        self._dirty = True
        self.refresh()

    def undo(self) -> None:
        """Go back one change."""
        if self._undo:
            self._redo.append(self._snapshot())
            self._restore(self._undo.pop())

    def redo(self) -> None:
        """Replay a change that was undone."""
        if self._redo:
            self._undo.append(self._snapshot())
            self._restore(self._redo.pop())

    # -- places ---------------------------------------------------------------

    def set_mode(self, mode: Mode) -> None:
        """Choose what a click on empty table does."""
        self.canvas.mode = mode
        (self.add_button if mode is Mode.ADD else self.select_button).setChecked(True)
        self.status.setText(HINTS[mode])
        self.canvas.update()

    def _set_grid(self, index: int) -> None:
        self.canvas.grid = GRIDS[index][1]

    def _escape(self) -> None:
        if self.canvas.mode is Mode.ADD:
            self.set_mode(Mode.SELECT)
        else:
            self._select('')

    def _free_name(self, stem: str) -> str:
        index = 1
        while f'{stem}_{index}' in self._points:
            index += 1
        return f'{stem}_{index}'

    def add_place(self, x: float, y: float) -> str:
        """
        Add a place at a table point, facing +x, and select it.

        On an element of the rules' map, the place serves it and takes its
        name: the map stays the one source of element names.
        """
        self._checkpoint()
        element = self._config.field.game_map.element_at((x, y))
        if element is None:
            name = self._free_name('place')
        else:
            name = element if element not in self._points else self._free_name(element)
            self._anchors[name] = element
        self._points[name] = Pose(x, y, 0.0)
        self._changed(select=name)
        return name

    def duplicate_selected(self) -> str:
        """Copy the selected place a little further along +x."""
        if self._selected not in self._points:
            return ''
        self._checkpoint()
        pose = self._points[self._selected]
        name = self._free_name(re.sub(r'_\d+$', '', self._selected))
        self._points[name] = Pose(pose.x + 0.1, pose.y, pose.theta)
        if self._selected in self._anchors:
            self._anchors[name] = self._anchors[self._selected]
        self._changed(select=name)
        return name

    def turn_selected(self, angle: float) -> None:
        """Turn the selected place by an angle, in radians."""
        if self._selected in self._points:
            self._checkpoint()
            pose = self._points[self._selected]
            self._points[self._selected] = Pose(
                pose.x, pose.y, normalize_angle(pose.theta + angle))
            self._changed(select=self._selected)

    def nudge_selected(self, dx_cm: int, dy_cm: int) -> None:
        """Move the selected place by whole centimetres."""
        if self._selected in self._points:
            self._checkpoint()
            pose = self._points[self._selected]
            self._points[self._selected] = Pose(
                round(pose.x + dx_cm / 100.0, 3), round(pose.y + dy_cm / 100.0, 3), pose.theta)
            self._changed(select=self._selected)

    def _move_place(self, name: str, x: float, y: float) -> None:
        # Part of a drag: the checkpoint was taken when it started.
        if name in self._points:
            self._points[name] = Pose(x, y, self._points[name].theta)
            self._changed(select=name)

    def _turn_place_to(self, name: str, theta: float) -> None:
        if name in self._points:
            pose = self._points[name]
            self._points[name] = Pose(pose.x, pose.y, normalize_angle(theta))
            self._changed(select=name)

    def delete_place(self, name: str) -> None:
        """Remove a place and the steps that went there."""
        if name not in self._points:
            return
        self._checkpoint()
        del self._points[name]
        self._walls.pop(name, None)
        self._anchors.pop(name, None)
        if self._plan is not None:
            self._map_steps(
                lambda plain: None if plain.target == name or name in plain.given.values()
                else plain)
            if self._plan.home == name:
                self._plan.home = HOME_DEFAULT
        self._changed(select='')

    def rename_place(self, old: str, new: str) -> Optional[str]:
        """Rename a place everywhere the plan uses it."""
        if new == old:
            return None
        if not NAME.match(new) or new == HOME_DEFAULT or new in self._points:
            return f'nom refusé : « {new} »'
        self._checkpoint()
        self._points = {new if key == old else key: pose for key, pose in self._points.items()}
        if old in self._walls:
            self._walls[new] = self._walls.pop(old)
        if old in self._anchors:
            self._anchors[new] = self._anchors.pop(old)
        if self._plan is not None:
            self._map_steps(lambda plain: _renamed(plain, old, new))
            if self._plan.home == old:
                self._plan.home = new
        for sequence in self._sequences.values():
            if sequence.actions is not None:
                sequence.actions = [
                    replace(action, target=new) if action.target == old else action
                    for action in sequence.actions
                ]
        self._changed(select=new)
        return None

    def _roles(self) -> Dict[str, str]:
        """Return the role of the map element each place serves (ADR-040)."""
        found = {}
        for name, element in self._anchors.items():
            role = self._config.element_role(element)
            if role is not None:
                found[name] = role
        return found

    def set_anchor(self, name: str, element: str) -> None:
        """Link a place to a map element, or unlink it with an empty name."""
        if name not in self._points or element == self._anchors.get(name, ''):
            return
        self._checkpoint()
        if element:
            # The loader refuses an unknown element or a name not after it.
            self._anchors[name] = element
        else:
            self._anchors.pop(name, None)
        self._changed(select=name)

    def _select(self, name: str) -> None:
        self._selected = name
        self.refresh()

    def _show_menu(self, name: str, point: QPointF) -> None:
        menu = QMenu(self)
        if name:
            menu.addAction(f'Plan : aller à {name}', lambda: self._add_go_to(name))
            for sequence in self._sequences.values():
                if sequence.parameters:
                    menu.addAction(f'Plan : {sequence.name} ici',
                                   lambda sequence=sequence.name: self.add_call(sequence, name))
            menu.addSeparator()
            menu.addAction('Dupliquer', self.duplicate_selected)
            menu.addAction('Tourner de 15° à gauche', lambda: self.turn_selected(HEADING_STEP))
            menu.addAction('Tourner de 15° à droite', lambda: self.turn_selected(-HEADING_STEP))
            menu.addSeparator()
            menu.addAction('Supprimer', lambda: self.delete_place(name))
        else:
            x, y = self.canvas.to_table(point)
            menu.addAction('Poser un lieu ici', lambda: self.add_place(
                round(x, 2), round(y, 2)))
        run = getattr(menu, 'exec', None) or getattr(menu, 'exec_')
        run(self.canvas.mapToGlobal(point.toPoint()))

    def _show_cursor(self, x: float, y: float, inside: bool) -> None:
        where = f'x {x:.3f} m   y {y:.3f} m' if inside else 'hors de la table'
        self.status.setText(f'{where}   —   {HINTS[self.canvas.mode]}')

    def _on_row_changed(self, row: int, *_: object) -> None:
        if not self._refreshing and 0 <= row < len(self._points):
            self._select(list(self._points)[row])

    def _on_place_edited(self, item: QTableWidgetItem) -> None:
        if self._refreshing:
            return
        name = list(self._points)[item.row()]
        text = item.text().strip()
        if item.column() == 0:
            problem = self.rename_place(name, text)
            if problem:
                self._say(problem)
                self.refresh()
            return
        if item.column() == 4:
            self.set_anchor(name, text)
            return
        try:
            value = float(text.replace(',', '.'))
        except ValueError:
            self.refresh()
            return
        self._checkpoint()
        pose = self._points[name]
        if item.column() == 1:
            pose = Pose(value, pose.y, pose.theta)
        elif item.column() == 2:
            pose = Pose(pose.x, value, pose.theta)
        else:
            pose = Pose(pose.x, pose.y, normalize_angle(math.radians(value)))
        self._points[name] = pose
        self._changed(select=name)

    # -- plan -----------------------------------------------------------------

    def _add_go_to(self, name: str) -> None:
        if name in self._points or name == HOME_DEFAULT:
            self._add_step(Step(target=name))

    def _add_step(self, step: Step) -> None:
        if self._plan is None:
            return
        self._checkpoint()
        row = self.steps.currentRow()
        at = row + 1 if row >= 0 else len(self._plan.steps)
        self._plan.steps.insert(at, step)
        self._changed(step_row=at)

    def _move_step(self, offset: int) -> None:
        row = self.steps.currentRow()
        if self._plan is None or not 0 <= row < len(self._plan.steps):
            return
        other = row + offset
        if 0 <= other < len(self._plan.steps):
            self._checkpoint()
            steps = self._plan.steps
            steps[row], steps[other] = steps[other], steps[row]
            self._changed(step_row=other)

    def _on_steps_dragged(self, *_: object) -> None:
        if self._plan is None or self._refreshing:
            return
        order = [self.steps.item(row).data(Qt.ItemDataRole.UserRole)
                 for row in range(self.steps.count())]
        self._checkpoint()
        self._plan.steps = [self._plan.steps[index] for index in order]
        self._changed(step_row=self.steps.currentRow())

    def add_call(self, sequence: str, place: str) -> None:
        """Play a sequence in the plan, each parameter at ``place`` (or the start)."""
        found = self._sequences.get(sequence)
        if found is None:
            return
        where = place if place in self._points else HOME_DEFAULT
        self._add_step(Step(sequence=sequence, places=tuple(
            (parameter, where) for parameter in found.parameters)))

    def _fill_step_menu(self) -> None:
        """Offer every step the plan can take, by what it does."""
        menu = self.step_menu
        menu.clear()
        going = menu.addMenu('Aller à un lieu')
        for name in (HOME_DEFAULT, *self._points):
            going.addAction(name, lambda name=name: self._add_go_to(name))
        playing = menu.addMenu('Jouer une séquence')
        playing.setEnabled(bool(self._sequences))
        for name in self._sequences:
            playing.addAction(name, lambda name=name: self._add_call_asking(name))
        menu.addAction('Attendre…', lambda: self._add_asking(Step(seconds=1.0)))

    def _add_call_asking(self, sequence: str) -> None:
        """Play a sequence, asking its places; the selected place comes first."""
        found = self._sequences.get(sequence)
        if found is None:
            return
        where = self._selected if self._selected in self._points else HOME_DEFAULT
        step = Step(sequence=sequence, places=tuple(
            (parameter, where) for parameter in found.parameters))
        if found.parameters:
            self._add_asking(step)
        else:
            self._add_step(step)

    def _add_asking(self, step: Step) -> None:
        """Add a step once the operator has filled it in; nothing on cancel."""
        if self._plan is None:
            return
        filled = self.ask_options(step)
        if filled is not None:
            self._add_step(filled)

    def _pick_step(self, row: int) -> None:
        self.tabs.setCurrentWidget(self._plan_page)
        self.steps.setCurrentRow(row)

    def _remove_step(self) -> None:
        row = self.steps.currentRow()
        if self._plan is not None and 0 <= row < len(self._plan.steps):
            self._checkpoint()
            del self._plan.steps[row]
            self._changed(step_row=min(row, len(self._plan.steps) - 1))

    def edit_step_options(self, row: int) -> None:
        """Ask the decisions of a plan step (ADR-036)."""
        if self._plan is None or not 0 <= row < len(self._plan.steps):
            return
        step = self._plan.steps[row]
        changed = self.ask_options(step)
        if changed is not None and changed != step:
            self._checkpoint()
            self._plan.steps[row] = changed
            self._changed(step_row=row)

    def _ask_options(self, step: Step) -> Optional[Step]:
        dialog = StepOptionsDialog(
            step, [HOME_DEFAULT, *self._points], self._sequences,
            flags_raised(self._plan or Plan(), self._sequences),
            self._config.field.match_duration, self)
        run = getattr(dialog, 'exec', None) or getattr(dialog, 'exec_')
        return dialog.step() if run() == QDialog.DialogCode.Accepted else None

    def _set_home(self, name: str) -> None:
        if self._plan is not None and name and name != self._plan.home:
            self._checkpoint()
            self._plan.home = name
            self._changed()

    def _set_margin(self, value: float) -> None:
        if self._plan is not None and not self._refreshing:
            self._checkpoint()
            self._plan.home_margin = float(value)
            self._changed()

    def _set_before_home(self, move: Optional[ActuatorMove]) -> None:
        if self._plan is not None and move != self._plan.before_home:
            self._checkpoint()
            self._plan.before_home = move
            self._changed()

    # -- sequences --------------------------------------------------------------

    def _current(self) -> Optional[Sequence]:
        return self._sequences.get(self._sequence)

    def _editable(self) -> Optional[Sequence]:
        sequence = self._current()
        return sequence if sequence is not None and sequence.editable else None

    def _name_problem(self, name: str) -> Optional[str]:
        if not SEQUENCE_NAME.match(name) or name in RESERVED:
            return f'nom refusé : « {name} » (une majuscule, puis lettres et chiffres)'
        if name in self._sequences:
            return f'la séquence « {name} » existe déjà'
        return None

    def new_sequence(self, name: str) -> Optional[str]:
        """Start an empty sequence taking one place, and select it."""
        problem = self._name_problem(name)
        if problem:
            return problem
        self._checkpoint()
        self._sequences[name] = Sequence(name, ['place'], [])
        self._sequence = name
        self._changed()
        return None

    def rename_sequence(self, old: str, new: str) -> Optional[str]:
        """Rename an editor-made sequence, and every call of it in the plan."""
        sequence = self._sequences.get(old)
        if sequence is None or not sequence.editable or new == old:
            return None
        problem = self._name_problem(new)
        if problem:
            return problem
        self._checkpoint()
        if sequence.file:
            self._removed_files.add(sequence.file)
        sequence.name, sequence.file = new, ''
        self._sequences = {
            new if name == old else name: value for name, value in self._sequences.items()
        }
        self._map_steps(
            lambda plain: replace(plain, sequence=new) if plain.sequence == old else plain)
        self._sequence = new
        self._changed()
        return None

    def delete_sequence(self, name: str) -> None:
        """Delete an editor-made sequence and the plan steps that played it."""
        sequence = self._sequences.get(name)
        if sequence is None or not sequence.editable:
            return
        self._checkpoint()
        if sequence.file:
            self._removed_files.add(sequence.file)
        del self._sequences[name]
        self._map_steps(lambda plain: None if plain.sequence == name else plain)
        self._sequence = next(iter(self._sequences), '')
        self._changed()

    def describe_sequence(self, text: str) -> None:
        sequence = self._editable()
        if sequence is not None and text.strip() != sequence.description:
            self._checkpoint()
            sequence.description = text.strip()
            self._changed()

    def add_parameter(self, name: str) -> Optional[str]:
        """Declare a place the callers give; calls in the plan start it at the start."""
        sequence = self._editable()
        if sequence is None:
            return None
        if not PARAMETER_NAME.match(name) or name in sequence.parameters:
            return f'paramètre refusé : « {name} »'
        self._checkpoint()
        sequence.parameters.append(name)
        self._update_calls(sequence)
        self._changed()
        return None

    def remove_parameter(self, name: str) -> None:
        sequence = self._editable()
        if sequence is None or name not in sequence.parameters:
            return
        self._checkpoint()
        sequence.parameters.remove(name)
        self._update_calls(sequence)
        self._changed()

    def _update_calls(self, sequence: Sequence) -> None:
        """Give every call of ``sequence`` exactly its parameters."""
        def update(plain: Step) -> Step:
            if plain.sequence != sequence.name:
                return plain
            given = plain.given
            return replace(plain, places=tuple(
                (parameter, given.get(parameter, HOME_DEFAULT))
                for parameter in sequence.parameters))

        self._map_steps(update)

    def _map_steps(self, change: Callable[[Step], Optional[Step]]) -> None:
        """Change every step's action and alternative; None drops it."""
        if self._plan is None:
            return
        kept = [map_steps(step, change) for step in self._plan.steps]
        self._plan.steps = [step for step in kept if step is not None]

    def add_action(self, kind: Kind) -> None:
        """Ask what the action needs and insert it after the current one."""
        sequence = self._editable()
        if sequence is None or sequence.actions is None:
            return
        row = self.actions.currentRow()
        at = row + 1 if row >= 0 else len(sequence.actions)
        action = self._ask_action(kind, sequence, None, at)
        if action is None:
            return
        self._checkpoint()
        sequence.actions.insert(at, action)
        self._changed(action_row=at)

    def edit_action(self, row: int) -> None:
        """Ask the values of an action again."""
        sequence = self._editable()
        if sequence is None or sequence.actions is None or not 0 <= row < len(sequence.actions):
            return
        action = self._ask_action(
            sequence.actions[row].kind, sequence, sequence.actions[row], row)
        if action is not None:
            self._checkpoint()
            sequence.actions[row] = action
            self._changed(action_row=row)

    def toggle_together(self) -> None:
        """Run the current action with the one before it, or no longer."""
        sequence = self._editable()
        row = self.actions.currentRow()
        if sequence is None or sequence.actions is None or not 1 <= row < len(sequence.actions):
            self.refresh()
            return
        self._checkpoint()
        action = sequence.actions[row]
        sequence.actions[row] = replace(action, with_previous=not action.with_previous)
        self._changed(action_row=row)

    def _move_action(self, offset: int) -> None:
        sequence = self._editable()
        row = self.actions.currentRow()
        if sequence is None or sequence.actions is None:
            return
        other = row + offset
        if 0 <= row < len(sequence.actions) and 0 <= other < len(sequence.actions):
            self._checkpoint()
            actions = sequence.actions
            actions[row], actions[other] = actions[other], actions[row]
            self._changed(action_row=other)

    def _remove_action(self) -> None:
        sequence = self._editable()
        row = self.actions.currentRow()
        if sequence is not None and sequence.actions is not None and (
                0 <= row < len(sequence.actions)):
            self._checkpoint()
            del sequence.actions[row]
            self._changed(action_row=min(row, len(sequence.actions) - 1))

    def _on_actions_dragged(self, *_: object) -> None:
        sequence = self._editable()
        if sequence is None or sequence.actions is None or self._refreshing:
            return
        order = [self.actions.item(row).data(Qt.ItemDataRole.UserRole)
                 for row in range(self.actions.count())]
        self._checkpoint()
        sequence.actions = [sequence.actions[index] for index in order]
        self._changed(action_row=self.actions.currentRow())

    def _ask_action(
        self, kind: Kind, sequence: Sequence, current: Optional[Action], row: int,
    ) -> Optional[Action]:
        """Ask an action of ``kind`` at ``row``; None when nothing fits or on cancel."""
        actuators = self._config.robot.commandable_actuators
        choices = ActionChoices(
            actuators={name: list(config.positions) for name, config in actuators.items()},
            flags=flags_raised(self._plan or Plan(), self._sequences),
            paces=list(self._config.robot.paces), can_join=row > 0)
        parameters = [f'{{{name}}}' for name in sequence.parameters]
        if kind is Kind.GO:
            choices.places = parameters + [HOME_DEFAULT, *self._points]
        elif kind is Kind.RECALIBRATE:
            choices.places = [NEAREST_WALL] + parameters + [
                name for name in self._points if name in self._walls]
        elif kind in STONE_ROLES:
            roles = self._roles()
            choices.places = parameters + [
                name for name in self._points if roles.get(name) in STONE_ROLES[kind]]
            if not choices.places:
                self._say('Aucun lieu ne sert ' + (
                    'une carrière.' if kind is Kind.TAKE else 'une tour ni un mur.'))
                return None
        elif kind is Kind.ACTUATOR and not actuators:
            self._say('robot.yaml ne déclare aucun actionneur.')
            return None
        return self.ask_action(kind, choices, current)

    def _ask_action_dialog(
        self, kind: Kind, choices: ActionChoices, current: Optional[Action],
    ) -> Optional[Action]:
        dialog = ActionDialog(kind, choices, current, self)
        run = getattr(dialog, 'exec', None) or getattr(dialog, 'exec_')
        return dialog.action() if run() == QDialog.DialogCode.Accepted else None

    def _ask_item(self, label: str, options: List[str], current: str) -> Optional[str]:
        index = options.index(current) if current in options else 0
        text, accepted = QInputDialog.getItem(self, 'Séquence', label, options, index, False)
        return str(text) if accepted else None

    def _ask_new_sequence(self) -> None:
        name, accepted = QInputDialog.getText(
            self, 'Nouvelle séquence', 'Nom (ex. TakeStone) :')
        if accepted:
            self._say(self.new_sequence(str(name).strip()) or '')

    def _ask_rename_sequence(self) -> None:
        name, accepted = QInputDialog.getText(
            self, 'Renommer la séquence', 'Nouveau nom :', text=self._sequence)
        if accepted:
            self._say(self.rename_sequence(self._sequence, str(name).strip()) or '')

    def _ask_add_parameter(self) -> None:
        name, accepted = QInputDialog.getText(
            self, 'Paramètre', 'Nom du lieu que l’appel donnera (ex. place) :')
        if accepted:
            self._say(self.add_parameter(str(name).strip()) or '')

    def _ask_remove_parameter(self) -> None:
        sequence = self._editable()
        if sequence is not None and sequence.parameters:
            name = self.ask_item('Paramètre à retirer :', sequence.parameters,
                                 sequence.parameters[-1])
            if name is not None:
                self.remove_parameter(name)

    def _on_sequence_row(self, row: int) -> None:
        if not self._refreshing and 0 <= row < len(self._sequences):
            self._sequence = list(self._sequences)[row]
            self.refresh()

    # -- problems ---------------------------------------------------------------

    def go_to_problem(self, text: str) -> None:
        """Show what a problem is about: its step, its sequence, or its place."""
        step = re.match(r'étape (\d+)', text)
        sequence = re.match(r'séquence (\w+)(?:, action (\d+))?', text)
        places = [name for name in re.findall(r'« ([^»]+) »', text) if name in self._points]
        if step:
            self._pick_step(int(step.group(1)) - 1)
        elif sequence and sequence.group(1) in self._sequences:
            self._sequence = sequence.group(1)
            self.tabs.setCurrentWidget(self._sequences_page)
            self.refresh(action_row=int(sequence.group(2) or 1) - 1)
        elif places:
            self.tabs.setCurrentWidget(self._places_page)
            self._select(places[0])
        elif not self._points:
            self.set_mode(Mode.ADD)

    # -- display --------------------------------------------------------------

    def _say(self, text: str, good: bool = False) -> None:
        self.messages.setStyleSheet(f'color: {GOOD if good else BAD}; padding: 2px 4px;')
        self.messages.setText(text)

    def _changed(
        self, select: Optional[str] = None, step_row: Optional[int] = None,
        action_row: Optional[int] = None,
    ) -> None:
        if select is not None:
            self._selected = select
        self._dirty = True
        # The last result no longer holds; the problems list says what does.
        self._say('')
        self.refresh(step_row, action_row)

    def _invalid_places(self) -> Set[str]:
        roles = self._roles()
        # Stones are put where the robot comes carrying them (ADR-047).
        return {name for name, pose in self._points.items()
                if self._config.place_problem(pose, roles.get(name) in PUT_ROLES)}

    def _shown_sequence(self) -> Optional[Sequence]:
        """Return the sequence the table shows: the one edited in its tab."""
        sequence = self._editable()
        if self.tabs.currentWidget() is self._sequences_page and sequence is not None:
            return sequence
        return None

    def _preview(self, sequence: Sequence) -> List[Action]:
        """Its actions as a call at the selected place (or the start) would play them."""
        where = self._selected if self._selected in self._points else HOME_DEFAULT
        return bind(sequence.actions or [], {name: where for name in sequence.parameters})

    def _route(self) -> List[str]:
        """Return what the table draws: the sequence being edited, or the whole plan."""
        sequence = self._shown_sequence()
        if sequence is not None:
            return [HOME_DEFAULT] + route(self._preview(sequence)) if sequence.actions else []
        if self._plan is None:
            return []
        return plan_route(self._plan, self._sequences)

    def _carried(self) -> List[bool]:
        """Return, along ``_route``, whether each place is reached carrying (ADR-047)."""
        actuators = self._config.robot.commandable_actuators
        pumps = {name: actuators[name] for name in self._motion.pumps}
        sequence = self._shown_sequence()
        if sequence is not None:
            return [False] + carried(self._preview(sequence), pumps, set())
        if self._plan is None:
            return []
        return plan_carried(self._plan, self._sequences, pumps)

    def _markers(self) -> List[Tuple[str, str]]:
        """Return each stop on the table, numbered as the list beside it."""
        sequence = self._shown_sequence()
        if sequence is not None:
            return [(action.target, str(index + 1))
                    for index, action in enumerate(self._preview(sequence))
                    if action.target and action.kind in (Kind.GO, Kind.RECALIBRATE)]
        if self._plan is None:
            return []
        return [
            (place, str(index + 1)) for index, step in enumerate(self._plan.steps)
            for place in step_route(step, self._sequences)
        ] + [(self._plan.home, '⌂')]

    def _focus(self) -> Set[str]:
        """Return the places of the step or action selected in its list."""
        sequence = self._shown_sequence()
        if sequence is not None:
            actions, row = self._preview(sequence), self.actions.currentRow()
            if 0 <= row < len(actions) and actions[row].kind in PLACED:
                return {actions[row].target}
            return set()
        row = self.steps.currentRow()
        if (self.tabs.currentWidget() is not self._plan_page or self._plan is None
                or not 0 <= row < len(self._plan.steps)):
            return set()
        step = self._plan.steps[row]
        found: Set[str] = set()
        for part in (step, step.otherwise):
            if part is not None:
                found.update(step_route(part, self._sequences), part.given.values())
                found.add(part.target)
        return found - {''}

    def _show_choice(self) -> None:
        """Follow the row chosen in a list on the table and the timeline."""
        if self._refreshing:
            return
        self.canvas.show_theme(
            self._points, self._route(), self._invalid_places(), self._selected,
            self.mirror_box.isChecked(), self._markers(), self._focus(), self._carried(),
        )
        self.timeline_bar.set_selected(self.steps.currentRow())
        actions = (self._current() or Sequence('')).actions or []
        row = self.actions.currentRow()
        self.together_button.setChecked(0 <= row < len(actions) and actions[row].with_previous)
        self.together_button.setEnabled(
            self._editable() is not None and 1 <= row < len(actions))

    def _timing(self) -> Optional[Timing]:
        if self._plan is None:
            return None
        return estimate(
            self._plan, self._points, self._config.field.start_pose('yellow'), self._motion,
            self._config.field.match_duration, self._sequences,
            self._config.robot.commandable_actuators,
        )

    def refresh(self, step_row: Optional[int] = None, action_row: Optional[int] = None) -> None:
        """Redraw everything from the model."""
        self._refreshing = True
        try:
            found = self.errors() if self._theme else []
            timing = self._timing()
            self._fill_places()
            self._fill_plan(step_row, timing, found)
            self._fill_sequences(action_row, found)
            self._fill_timeline(timing)
            self._fill_problems(found)
            has_place = self._selected in self._points
            for button in (self.duplicate_button, self.turn_left_button,
                           self.turn_right_button, self.delete_place_button):
                button.setEnabled(has_place)
            self.undo_button.setEnabled(bool(self._undo))
            self.redo_button.setEnabled(bool(self._redo))
            self.save_button.setEnabled(self._dirty)
            self._fill_header()
        finally:
            self._refreshing = False
        self._show_choice()

    def _fill_header(self) -> None:
        if not self._theme:
            state, colour = '', ''
        elif self._dirty:
            state, colour = '● Modifications non enregistrées', '#ffb74d'
        else:
            state, colour = '✓ Enregistré', '#81c784'
        self.save_state.setText(state)
        self.save_state.setStyleSheet(f'color: {colour};' if colour else '')
        self.setWindowTitle(
            f'Éditeur de stratégie — {self._theme or "sans thème"}'
            + (' *' if self._dirty else ''))
        steps = len(self._plan.steps) if self._plan is not None else 0
        counts = ((self._places_page, 'Lieux', len(self._points)),
                  (self._sequences_page, 'Séquences', len(self._sequences)),
                  (self._plan_page, 'Plan de match', steps))
        for page, title, count in counts:
            self.tabs.setTabText(self.tabs.indexOf(page), f'{title} ({count})')

    def _fill_problems(self, found: List[str]) -> None:
        self.problems.clear()
        for problem in found:
            item = QListWidgetItem(f'⚠  {problem}')
            item.setData(Qt.ItemDataRole.UserRole, problem)
            self.problems.addItem(item)
        self.problems_title.setText(
            f'<b style="color:{BAD}">{len(found)} problème(s)</b> '
            f'<span style="color:{MUTED}">— le moteur refuserait le thème ; '
            'cliquer pour y aller</span>')
        if found:
            self.check_state.setText(f'<b style="color:{BAD}">⚠ {len(found)} problème(s)</b>')
        else:
            self.check_state.setText(
                f'<span style="color:{GOOD}">✓ Aucun problème</span>' if self._theme else '')
        row = max(self.problems.sizeHintForRow(0), 18)
        self.problems.setFixedHeight(min(len(found), 5) * row + 6)
        self.problems_box.setVisible(bool(found))

    def _fill_places(self) -> None:
        self.places.setRowCount(len(self._points))
        for row, (name, pose) in enumerate(self._points.items()):
            values = [name, f'{pose.x:.3f}', f'{pose.y:.3f}', f'{math.degrees(pose.theta):.1f}',
                      self._anchors.get(name, '')]
            for column, text in enumerate(values):
                self.places.setItem(row, column, QTableWidgetItem(text))
            if name == self._selected:
                self.places.selectRow(row)
        if self._selected not in self._points:
            self.places.clearSelection()
        self.go_button.setEnabled(self._plan is not None and self._selected in self._points)

    def _fill_plan(
        self, step_row: Optional[int], timing: Optional[Timing], found: List[str],
    ) -> None:
        editable = self._plan is not None
        self.custom_label.setVisible(not editable)
        for widget in (self.steps, self.add_step_button, self.up_button, self.down_button,
                       self.remove_step_button, self.options_button, self.home_box,
                       self.margin_spin, self.before_home_box):
            widget.setEnabled(editable)
        current = self.steps.currentRow() if step_row is None else step_row
        self.steps.clear()
        self.home_box.clear()
        self.before_home_box.clear()
        if self._plan is None or timing is None:
            return
        wrong: Dict[int, List[str]] = {}
        for problem in found:
            number = re.match(r'étape (\d+)', problem)
            if number:
                wrong.setdefault(int(number.group(1)) - 1, []).append(problem)
        for index, step in enumerate(self._plan.steps):
            detail = ' · '.join(step.decision_labels())
            state = CardState.PLAYED
            if index in wrong:
                state = CardState.WRONG
            elif index in timing.skipped:
                state, detail = CardState.DIMMED, _joined(
                    detail, 'ne se joue pas dans l’estimation')
            elif timing.cut_at is not None and index > timing.cut_at:
                state, detail = CardState.DIMMED, _joined(
                    detail, 'après l’heure du retour')
            accent = (CALL_ACCENT if step.is_call
                      else KIND_ACCENTS[Kind.WAIT if step.is_wait else Kind.GO])
            item = card(f'{index + 1}.  {step.label()}', step.action_label(), detail,
                        str(index + 1), state, accent=accent)
            # The step index survives a drag, which reorders items only.
            item.setData(Qt.ItemDataRole.UserRole, index)
            called = self._sequences.get(step.sequence)
            tips = wrong.get(index, []) or (
                [called.description] if called is not None and called.description else [])
            item.setToolTip('\n'.join(tips))
            self.steps.addItem(item)
        self.steps.setCurrentRow(current)
        self.home_box.addItems([HOME_DEFAULT, *self._points])
        self.home_box.setCurrentText(self._plan.home)
        self.margin_spin.setValue(self._plan.home_margin)
        # One already in the tree stays shown even if robot.yaml lost it.
        self._home_moves = [None, *dict.fromkeys([
            *((name, position) for name, config in self._config.robot.commandable_actuators.items()
              for position in config.positions),
            *([self._plan.before_home] if self._plan.before_home is not None else [])])]
        self.before_home_box.addItems([
            NOTHING_BEFORE_HOME if move is None
            else describe(Action(Kind.ACTUATOR, actuator=move[0], position=move[1]))
            for move in self._home_moves])
        self.before_home_box.setCurrentIndex(self._home_moves.index(self._plan.before_home))

    def _fill_sequences(self, action_row: Optional[int], found: List[str]) -> None:
        self.sequence_list.clear()
        for name, listed in self._sequences.items():
            label = f'{name}({", ".join(listed.parameters)})'
            item = QListWidgetItem(label if listed.editable else f'{label}  · à la main')
            item.setToolTip(listed.description)
            self.sequence_list.addItem(item)
        names = list(self._sequences)
        if self._sequence in names:
            self.sequence_list.setCurrentRow(names.index(self._sequence))
        sequence = self._current()
        editable = sequence is not None and sequence.editable
        self.hand_written_label.setVisible(sequence is not None and not editable)
        for widget in (self.rename_sequence_button, self.delete_sequence_button,
                       self.sequence_description, self.add_parameter_button,
                       self.remove_parameter_button, self.actions, self.add_action_button,
                       self.edit_action_button, self.together_button,
                       self.action_up_button, self.action_down_button,
                       self.remove_action_button):
            widget.setEnabled(editable)
        self.new_sequence_button.setEnabled(bool(self._theme))
        self.import_button.setEnabled(bool(self._theme))
        self.sequence_description.setText(sequence.description if sequence else '')
        # A long description reads from its start.
        self.sequence_description.setCursorPosition(0)
        self.parameters_label.setText(
            'Paramètres : <b>'
            + (', '.join(sequence.parameters) or 'aucun') + '</b>' if sequence else '')
        current = self.actions.currentRow() if action_row is None else action_row
        self.actions.clear()
        actions = sequence.actions if sequence is not None and sequence.actions else []
        where = f'séquence {sequence.name}, action ' if sequence is not None else ''
        index = 0
        for group in groups(actions):
            for member, action in enumerate(group):
                number = index + member + 1
                problems_here = [problem for problem in found
                                 if problem.startswith(f'{where}{number} ')]
                # Actions done together are drawn under the first, ∥ in the text.
                prefix = f'{index + 1}.' if member == 0 else '   ∥'
                item = card(
                    f'{prefix}  {describe(action)}', describe(action),
                    'en même temps que la précédente' if member else '', str(number),
                    CardState.WRONG if problems_here else CardState.PLAYED, member > 0,
                    KIND_ACCENTS[action.kind])
                item.setToolTip('\n'.join(problems_here))
                item.setData(Qt.ItemDataRole.UserRole, index + member)
                self.actions.addItem(item)
            index += len(group)
        self.actions.setCurrentRow(current)

    def _fill_timeline(self, timing: Optional[Timing]) -> None:
        plan = self._plan
        duration = self._config.field.match_duration
        if plan is None or timing is None:
            self.timeline_bar.show_timing(duration, 0.0, [], None)
            self.timeline.setText('')
            return
        segments, start = [], 0.0
        for index, end in enumerate(timing.step_ends):
            step = plan.steps[index]
            label = f'{index + 1}. {step.label()}'
            if index in timing.skipped:
                label += ' — ne se joue pas'
            segments.append((label, start, end, step.is_wait))
            start = end
        left = duration - timing.home_arrival
        verdict = 'ok' if left >= TIGHT_MARGIN else 'tight' if left >= 0 else 'late'
        self.timeline_bar.show_timing(
            duration, plan.home_margin, segments,
            (f'Retour à {plan.home}', start, timing.home_arrival, verdict),
        )
        colour = {'ok': GOOD, 'tight': WARN, 'late': BAD}[verdict]
        skipped = (len(plan.steps) - timing.cut_at - 1) if timing.cut_at is not None else 0
        cut = (f' — {skipped} étape(s) sautée(s) par la marge' if skipped > 0 else '')
        if timing.skipped:
            numbers = ', '.join(str(index + 1) for index in timing.skipped)
            cut += f' — étape(s) {numbers} non jouée(s) par leurs conditions'
        if timing.untimed:
            numbers = ', '.join(str(index + 1) for index in timing.untimed)
            cut += f' — durée inconnue, étape(s) {numbers} (séquence écrite à la main)'
        self.timeline.setText(
            f'<b style="color:{colour}">Retour à {plan.home} vers '
            f'{timing.home_arrival:.0f} s sur {duration:.0f} s</b>{cut}<br>'
            '<small>Estimation optimiste : limites de vitesse, sans obstacle ni recalage. '
            'Cliquer sur la barre pour choisir une étape ; la survoler pour le détail.'
            '</small>')


def _joined(detail: str, note: str) -> str:
    return f'{detail} — {note}' if detail else note


def _renamed(step: Step, old: str, new: str) -> Step:
    """Return the plain ``step`` with the place ``old`` called ``new``."""
    if step.is_call:
        return replace(step, places=tuple(
            (parameter, new if place == old else place) for parameter, place in step.places
        ))
    return replace(step, target=new) if step.target == old else step
