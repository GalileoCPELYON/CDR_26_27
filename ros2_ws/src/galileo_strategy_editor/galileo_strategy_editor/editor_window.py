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
from galileo_config.geometry import is_pose_within_field, normalize_angle
from galileo_strategy_editor.canvas import HEADING_STEP, Mode, TableCanvas
from galileo_strategy_editor.motion import Roads
from galileo_strategy_editor.sequences import (
    Action,
    bind,
    describe,
    file_name,
    FLAG_NAME,
    groups,
    Kind,
    PARAMETER_NAME,
    parse_sequences,
    render_sequence,
    RESERVED,
    route,
    Sequence,
    SEQUENCE_NAME,
    sequence_problems,
    STONE_ROLES,
)
from galileo_strategy_editor.step_options import StepOptionsDialog
from galileo_strategy_editor.theme import (
    dump_points,
    estimate,
    flags_raised,
    HOME_DEFAULT,
    load_anchors,
    load_points,
    load_walls,
    map_steps,
    Motion,
    parse_tree,
    Plan,
    plan_route,
    problems,
    render_tree,
    Step,
)
from galileo_strategy_editor.timeline import TimelineBar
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
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMenu,
    QMessageBox,
    QPushButton,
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
    Mode.SELECT: 'Sélection : glisser un lieu pour le déplacer, sa poignée ronde pour le '
                 'tourner (Maj : angle libre). Double-clic : ajouter au plan.',
    Mode.ADD: 'Ajout : cliquer sur la table pour poser un lieu. Échap pour revenir.',
}
UNDO_DEPTH = 100

Snapshot = Tuple[
    Dict[str, Pose], Dict[str, str], Dict[str, str], Optional[Plan], str,
    Dict[str, Sequence], Set[str]]
# Where each kind of action is added from, in the sequences tab.
ACTION_BUTTONS = (
    (Kind.GO, '+ Aller'), (Kind.WAIT, '+ Attendre'), (Kind.TRANSLATE, '+ Avancer / reculer'),
    (Kind.CONTACT, '+ Jusqu’au contact'), (Kind.ROTATE, '+ Tourner'),
    (Kind.RECALIBRATE, '+ Se recaler'),
    (Kind.ACTUATOR, '+ Actionneur'), (Kind.FLAG, '+ Drapeau'),
    (Kind.TAKE, '+ Noter une prise'), (Kind.PUT, '+ Noter une pose'),
)


class EditorWindow(QWidget):
    """Edit a theme of galileo_strategy in its source folder."""

    def __init__(
        self, config: ProjectConfig, motion: Motion, themes_dir: Path, table_image: str = '',
    ) -> None:
        super().__init__()
        self.resize(1480, 860)
        self._config, self._themes_dir = config, themes_dir
        # Timed along the routes navigation drives, around the stones (ADR-041).
        self._motion = replace(motion, roads=Roads.of(config))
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
        # Every value an action needs goes through these two; replaced in tests.
        self.ask_item: Callable[[str, List[str], str], Optional[str]] = self._ask_item
        self.ask_number: Callable[[str, float, float, float], Optional[float]] = (
            self._ask_number
        )
        self.ask_text: Callable[[str, str], Optional[str]] = self._ask_text
        # The decisions of a plan step (ADR-036); replaced in tests.
        self.ask_options: Callable[[Step], Optional[Step]] = self._ask_options

        self.canvas = TableCanvas(config, table_image)
        self._build_widgets()
        self._build_layout()
        self._connect()
        self._reload_theme_list()
        self.set_mode(Mode.SELECT)

    # -- construction ---------------------------------------------------------

    def _build_widgets(self) -> None:
        self.theme_box = QComboBox()
        self.new_button = QPushButton('Nouveau thème…')
        self.save_button = QPushButton('Enregistrer')
        self.select_button = QPushButton('Sélection (V)')
        self.add_button = QPushButton('Ajouter un lieu (A)')
        self._modes = QButtonGroup(self)
        for button in (self.select_button, self.add_button):
            button.setCheckable(True)
            self._modes.addButton(button)
        self.select_button.setChecked(True)
        self.grid_box = QComboBox()
        self.grid_box.addItems([label for label, _ in GRIDS])
        self.mirror_box = QCheckBox('Montrer le côté bleu')
        self.layout_box = QCheckBox(
            'Plan initial · zones et pierres nominales — '
            + self._config.field.game_map.rules_version)
        self.layout_box.setChecked(True)
        self.layout_box.setToolTip(
            'Contours issus du règlement. Les pierres en pointillés sont des positions '
            'initiales supposées, pas des obstacles détectés.')
        self.undo_button = QPushButton('Annuler')
        self.redo_button = QPushButton('Rétablir')
        self.duplicate_button = QPushButton('Dupliquer')
        self.turn_left_button = QPushButton('↺ 15°')
        self.turn_right_button = QPushButton('↻ 15°')
        self.delete_place_button = QPushButton('Supprimer')
        self.status = QLabel()
        self.places = QTableWidget(0, 5)
        self.places.setHorizontalHeaderLabels(
            ['Lieu', 'x (m)', 'y (m)', 'cap (°)', 'Élément de la carte'])
        self.places.horizontalHeaderItem(4).setToolTip(
            'Élément du plan réglementaire que sert le lieu (game_map de field.yaml), '
            'désigné par son nom côté jaune ; vide pour un simple point de passage.')
        self.places.horizontalHeader().setStretchLastSection(True)
        self.places.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.steps = QListWidget()
        # Reordering by dragging works with a mouse and a trackpad alike.
        self.steps.setDragDropMode(QAbstractItemView.DragDropMode.InternalMove)
        self.go_button = QPushButton('+ Aller au lieu sélectionné')
        self.wait_seconds = QDoubleSpinBox()
        self.wait_seconds.setRange(0.1, 100.0)
        self.wait_seconds.setValue(1.0)
        self.wait_seconds.setSuffix(' s')
        self.wait_button = QPushButton('+ Attendre')
        self.up_button = QPushButton('Monter')
        self.down_button = QPushButton('Descendre')
        self.remove_step_button = QPushButton('Retirer')
        self.options_button = QPushButton('Décisions…')
        self.options_button.setToolTip(
            'Quand jouer l’étape, que faire si elle échoue, que retenir si elle réussit')
        self.home_box = QComboBox()
        self.margin_spin = QDoubleSpinBox()
        self.margin_spin.setRange(0.0, self._config.field.match_duration)
        self.margin_spin.setSuffix(' s')
        self.custom_label = QLabel(
            'Arbre écrit à la main : seuls les lieux se modifient ici ; '
            'l’arbre se retouche dans Groot2.')
        self.custom_label.setWordWrap(True)
        self.call_box = QComboBox()
        self.call_button = QPushButton('+ Jouer au lieu sélectionné')
        self.sequence_list = QListWidget()
        self.new_sequence_button = QPushButton('Nouvelle…')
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
        self.actions = QListWidget()
        self.actions.setDragDropMode(QAbstractItemView.DragDropMode.InternalMove)
        self.action_buttons = {kind: QPushButton(text) for kind, text in ACTION_BUTTONS}
        self.together_button = QPushButton('En même temps que la précédente')
        self.together_button.setCheckable(True)
        self.action_up_button = QPushButton('Monter')
        self.action_down_button = QPushButton('Descendre')
        self.remove_action_button = QPushButton('Retirer')
        self.timeline_bar = TimelineBar()
        self.timeline = QLabel()
        self.timeline.setWordWrap(True)
        self.timeline.setTextFormat(Qt.TextFormat.RichText)
        self.messages = QLabel()
        self.messages.setWordWrap(True)

    def _build_layout(self) -> None:
        tools = QHBoxLayout()
        for widget in (self.select_button, self.add_button, self.grid_box, self.mirror_box):
            tools.addWidget(widget)
        tools.addStretch(1)
        for widget in (self.undo_button, self.redo_button, self.duplicate_button,
                       self.turn_left_button, self.turn_right_button,
                       self.delete_place_button):
            tools.addWidget(widget)
        left = QVBoxLayout()
        left.addLayout(tools)
        left.addWidget(self.canvas, 1)
        left.addWidget(self.layout_box)
        left.addWidget(self.status)
        top = QHBoxLayout()
        top.addWidget(self.theme_box, 1)
        top.addWidget(self.new_button)
        top.addWidget(self.save_button)
        places = QGroupBox('Lieux (côté jaune)')
        QVBoxLayout(places).addWidget(self.places)
        plan = QGroupBox('Plan de match (glisser les étapes pour les réordonner)')
        plan_layout = QVBoxLayout(plan)
        plan_layout.addWidget(self.custom_label)
        plan_layout.addWidget(self.steps)
        adding = QHBoxLayout()
        adding.addWidget(self.go_button)
        adding.addWidget(self.wait_seconds)
        adding.addWidget(self.wait_button)
        plan_layout.addLayout(adding)
        ordering = QHBoxLayout()
        for button in (self.up_button, self.down_button, self.remove_step_button,
                       self.options_button):
            ordering.addWidget(button)
        plan_layout.addLayout(ordering)
        calling = QHBoxLayout()
        calling.addWidget(self.call_box, 1)
        calling.addWidget(self.call_button)
        plan_layout.addLayout(calling)
        home = QHBoxLayout()
        home.addWidget(QLabel('Retour à'))
        home.addWidget(self.home_box, 1)
        home.addWidget(QLabel('quand il reste moins de'))
        home.addWidget(self.margin_spin)
        plan_layout.addLayout(home)
        timing = QGroupBox('Durée estimée')
        timing_layout = QVBoxLayout(timing)
        timing_layout.addWidget(self.timeline_bar)
        timing_layout.addWidget(self.timeline)
        match = QWidget()
        match_layout = QVBoxLayout(match)
        match_layout.setContentsMargins(0, 0, 0, 0)
        match_layout.addWidget(plan, 3)
        match_layout.addWidget(timing)
        self.tabs = QTabWidget()
        self.tabs.addTab(match, 'Plan de match')
        self.tabs.addTab(self._sequences_tab(), 'Séquences')
        side = QVBoxLayout()
        side.addLayout(top)
        side.addWidget(places, 2)
        side.addWidget(self.tabs, 4)
        side.addWidget(self.messages)
        layout = QHBoxLayout(self)
        layout.addLayout(left, 3)
        layout.addLayout(side, 2)

    def _sequences_tab(self) -> QWidget:
        tab = QWidget()
        chooser = QVBoxLayout()
        chooser.addWidget(self.sequence_list, 1)
        for button in (self.new_sequence_button, self.rename_sequence_button,
                       self.delete_sequence_button):
            chooser.addWidget(button)
        parameters = QHBoxLayout()
        parameters.addWidget(self.parameters_label, 1)
        parameters.addWidget(self.add_parameter_button)
        parameters.addWidget(self.remove_parameter_button)
        # Two rows: every kind of action one click away.
        moving, other = QHBoxLayout(), QHBoxLayout()
        for index, (kind, _) in enumerate(ACTION_BUTTONS):
            (moving if index < 3 else other).addWidget(self.action_buttons[kind])
        ordering = QHBoxLayout()
        for button in (self.together_button, self.action_up_button, self.action_down_button,
                       self.remove_action_button):
            ordering.addWidget(button)
        detail = QVBoxLayout()
        detail.addWidget(self.sequence_description)
        detail.addLayout(parameters)
        detail.addWidget(self.hand_written_label)
        detail.addWidget(self.actions, 1)
        detail.addLayout(moving)
        detail.addLayout(other)
        detail.addLayout(ordering)
        self.sequence_list.setMinimumWidth(170)
        layout = QHBoxLayout(tab)
        layout.addLayout(chooser, 1)
        layout.addLayout(detail, 2)
        return tab

    def _connect(self) -> None:
        self.theme_box.activated.connect(
            lambda _: self._switch_theme(self.theme_box.currentText()))
        self.new_button.clicked.connect(self._ask_new_theme)
        self.save_button.clicked.connect(self.save)
        self.select_button.clicked.connect(lambda: self.set_mode(Mode.SELECT))
        self.add_button.clicked.connect(lambda: self.set_mode(Mode.ADD))
        self.grid_box.currentIndexChanged.connect(self._set_grid)
        self.mirror_box.toggled.connect(lambda _: self.refresh())
        self.layout_box.toggled.connect(self.canvas.set_initial_layout_visible)
        self.undo_button.clicked.connect(self.undo)
        self.redo_button.clicked.connect(self.redo)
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
        self.steps.itemDoubleClicked.connect(self._on_step_activated)
        self.go_button.clicked.connect(lambda: self._add_go_to(self._selected))
        self.wait_button.clicked.connect(
            lambda: self._add_step(Step(seconds=self.wait_seconds.value())))
        self.up_button.clicked.connect(lambda: self._move_step(-1))
        self.down_button.clicked.connect(lambda: self._move_step(1))
        self.remove_step_button.clicked.connect(self._remove_step)
        self.options_button.clicked.connect(
            lambda: self.edit_step_options(self.steps.currentRow()))
        self.home_box.activated.connect(lambda _: self._set_home(self.home_box.currentText()))
        self.margin_spin.valueChanged.connect(self._set_margin)
        self.call_button.clicked.connect(
            lambda: self.add_call(self.call_box.currentText(), self._selected))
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
        for kind, button in self.action_buttons.items():
            button.clicked.connect(lambda _=False, kind=kind: self.add_action(kind))
        self.actions.itemDoubleClicked.connect(
            lambda item: self.edit_action(self.actions.row(item)))
        self.actions.model().rowsMoved.connect(self._on_actions_dragged)
        self.together_button.clicked.connect(self.toggle_together)
        self.action_up_button.clicked.connect(lambda: self._move_action(-1))
        self.action_down_button.clicked.connect(lambda: self._move_action(1))
        self.remove_action_button.clicked.connect(self._remove_action)
        shortcuts = (
            (QKeySequence.StandardKey.Undo, self.undo),
            (QKeySequence.StandardKey.Redo, self.redo),
            ('Ctrl+Y', self.redo),
            (QKeySequence.StandardKey.Save, self.save),
            ('Ctrl+D', self.duplicate_selected),
        )
        for keys, action in shortcuts:
            QShortcut(QKeySequence(keys), self).activated.connect(action)
        # Single keys act on the table only, never while typing in a cell.
        canvas_keys = (
            ('Delete', lambda: self.delete_place(self._selected)),
            ('Backspace', lambda: self.delete_place(self._selected)),
            ('Escape', self._escape),
            ('A', lambda: self.set_mode(Mode.ADD)),
            ('V', lambda: self.set_mode(Mode.SELECT)),
            ('Q', lambda: self.turn_selected(HEADING_STEP)),
            ('E', lambda: self.turn_selected(-HEADING_STEP)),
            ('Return', lambda: self._add_go_to(self._selected)),
            ('Left', lambda: self.nudge_selected(-1, 0)),
            ('Right', lambda: self.nudge_selected(1, 0)),
            ('Up', lambda: self.nudge_selected(0, 1)),
            ('Down', lambda: self.nudge_selected(0, -1)),
            ('Shift+Left', lambda: self.nudge_selected(-5, 0)),
            ('Shift+Right', lambda: self.nudge_selected(5, 0)),
            ('Shift+Up', lambda: self.nudge_selected(0, 5)),
            ('Shift+Down', lambda: self.nudge_selected(0, -5)),
        )
        for keys, action in canvas_keys:
            shortcut = QShortcut(QKeySequence(keys), self.canvas)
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
        text = (folder / 'points.yaml').read_text(encoding='utf-8')
        self._points, self._walls = load_points(text), load_walls(text)
        self._anchors = load_anchors(text)
        tree = folder / 'tree.xml'
        self._plan = parse_tree(tree.read_text(encoding='utf-8')) if tree.is_file() else Plan()
        self._sequences, self._removed_files = {}, set()
        for path in sorted((folder / 'sequences').glob('*.xml')):
            for sequence in parse_sequences(path.read_text(encoding='utf-8'), path.name):
                # A name defined twice stops the engine: the first one is shown.
                self._sequences.setdefault(sequence.name, sequence)
        self._sequence = next(iter(self._sequences), '')
        self._theme, self._selected, self._dirty = name, '', False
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
        ) if self._plan is not None else []
        places = {HOME_DEFAULT: self._config.field.start_pose('yellow'), **self._points}
        for sequence in self._sequences.values():
            found.extend(sequence_problems(
                sequence, places, self._walls, self._config.robot.actuators, roles))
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
        self.refresh()
        self._say(
            f'Enregistré dans {folder}.'
            + (' Relancer le bringup suffit pour le jouer.' if installed
               else ' Reconstruire galileo_strategy pour le jouer.'),
            good=True)
        return True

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
            zone = self._config.field.game_map.element(element, 'yellow')
            if zone is not None:
                found[name] = zone.role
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
            menu.addAction('Ajouter au plan', lambda: self._add_go_to(name))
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

    def _on_step_activated(self, item: QListWidgetItem) -> None:
        if self._plan is None:
            return
        row = self.steps.row(item)
        step = self._plan.steps[row]
        if step.is_call:
            self._ask_call_places(row, step)
            return
        if not step.is_wait:
            self._select(step.target)
            return
        seconds, accepted = QInputDialog.getDouble(
            self, 'Attente', 'Durée (s) :', step.seconds, 0.1, 100.0, 1)
        if accepted:
            self._checkpoint()
            self._plan.steps[row] = replace(step, seconds=float(seconds))
            self._changed(step_row=row)

    def _ask_call_places(self, row: int, step: Step) -> None:
        places = [HOME_DEFAULT, *self._points]
        given = []
        for parameter, place in step.places:
            chosen = self.ask_item(f'{step.sequence} — lieu de « {parameter} » :', places, place)
            if chosen is None:
                return
            given.append((parameter, chosen))
        if self._plan is not None:
            self._checkpoint()
            self._plan.steps[row] = replace(step, places=tuple(given))
            self._changed(step_row=row)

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
        action = self._ask_action(kind, sequence, None)
        if action is None:
            return
        self._checkpoint()
        row = self.actions.currentRow()
        at = row + 1 if row >= 0 else len(sequence.actions)
        sequence.actions.insert(at, action)
        self._changed(action_row=at)

    def edit_action(self, row: int) -> None:
        sequence = self._editable()
        if sequence is None or sequence.actions is None or not 0 <= row < len(sequence.actions):
            return
        action = self._ask_action(sequence.actions[row].kind, sequence, sequence.actions[row])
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
        self, kind: Kind, sequence: Sequence, current: Optional[Action],
    ) -> Optional[Action]:
        """Ask the values of an action of ``kind``; None when the operator gives up."""
        together = current.with_previous if current is not None else False
        parameters = [f'{{{name}}}' for name in sequence.parameters]
        if kind in (Kind.GO, Kind.RECALIBRATE):
            if kind is Kind.GO:
                label, places = 'Aller à :', [HOME_DEFAULT, *self._points]
            else:
                label = 'Se recaler depuis (un lieu qui nomme son mur) :'
                places = [name for name in self._points if name in self._walls]
            options = parameters + places
            if not options:
                self._say('Aucun lieu ne nomme de mur : poser d’abord un lieu de recalage.')
                return None
            target = self.ask_item(label, options, current.target if current else options[0])
            return None if target is None else Action(kind, target=target, with_previous=together)
        if kind in STONE_ROLES:
            roles = self._roles()
            fitting = [name for name in self._points if roles.get(name) in STONE_ROLES[kind]]
            options = parameters + fitting
            if not options:
                self._say('Aucun lieu ne sert ' + (
                    'une carrière.' if kind is Kind.TAKE else 'une tour ni un mur.'))
                return None
            label = ('Pierres prises à (carrière) :' if kind is Kind.TAKE
                     else 'Pierres posées sur (tour ou mur) :')
            target = self.ask_item(label, options, current.target if current else options[0])
            if target is None:
                return None
            count = self.ask_number(
                'Combien de pierres :', current.value if current else 1.0, 1.0, 3.0)
            return None if count is None else Action(
                kind, target=target, value=float(round(count)), with_previous=together)
        if kind is Kind.ACTUATOR:
            actuators = self._config.robot.actuators
            if not actuators:
                self._say('robot.yaml ne déclare aucun actionneur.')
                return None
            names = list(actuators)
            actuator = self.ask_item(
                'Actionneur :', names, current.actuator if current else names[0])
            if actuator is None:
                return None
            positions = list(actuators[actuator].positions)
            position = self.ask_item(
                f'Position de {actuator} :', positions,
                current.position if current and current.actuator == actuator else positions[0])
            return None if position is None else Action(
                kind, actuator=actuator, position=position, with_previous=together)
        if kind is Kind.FLAG:
            flag = self.ask_text(
                'Drapeau (minuscules, ex. holding) :', current.flag if current else '')
            if flag is None:
                return None
            if not FLAG_NAME.match(flag):
                self._say(f'drapeau refusé : « {flag} »')
                return None
            state = self.ask_item(
                f'{flag} :', ['Lever', 'Baisser'],
                'Baisser' if current is not None and not current.raised else 'Lever')
            return None if state is None else Action(
                kind, flag=flag, raised=state == 'Lever', with_previous=together)
        value = current.value if current is not None else 0.0
        if kind is Kind.WAIT:
            asked = self.ask_number('Attendre (s) :', value or 1.0, 0.1, 100.0)
            scale = 1.0
        elif kind is Kind.TRANSLATE:
            asked = self.ask_number(
                'Avancer (+) ou reculer (−), en cm :', value * 100.0 or 10.0, -300.0, 300.0)
            scale = 0.01
        elif kind is Kind.CONTACT:
            # Bounded by navigation's route.contact_reach (ADR-044).
            asked = self.ask_number(
                'Avancer jusqu’au contact, au plus (cm) :', value * 100.0 or 11.0, 1.0, 15.0)
            scale = 0.01
        else:
            asked = self.ask_number(
                'Tourner, en degrés (sens trigonométrique côté jaune) :',
                math.degrees(value) or 90.0, -360.0, 360.0)
            scale = math.pi / 180.0
        return None if asked is None else Action(
            kind, value=asked * scale, with_previous=together)

    def _ask_item(self, label: str, options: List[str], current: str) -> Optional[str]:
        index = options.index(current) if current in options else 0
        text, accepted = QInputDialog.getItem(self, 'Séquence', label, options, index, False)
        return str(text) if accepted else None

    def _ask_text(self, label: str, current: str) -> Optional[str]:
        text, accepted = QInputDialog.getText(self, 'Séquence', label, text=current)
        return str(text).strip() if accepted else None

    def _ask_number(self, label: str, value: float, low: float, high: float) -> Optional[float]:
        number, accepted = QInputDialog.getDouble(self, 'Séquence', label, value, low, high, 2)
        return float(number) if accepted else None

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

    # -- display --------------------------------------------------------------

    def _say(self, text: str, good: bool = False) -> None:
        self.messages.setStyleSheet(f"color: {'#2e7d32' if good else '#c62828'};")
        self.messages.setText(text)

    def _changed(
        self, select: Optional[str] = None, step_row: Optional[int] = None,
        action_row: Optional[int] = None,
    ) -> None:
        if select is not None:
            self._selected = select
        self._dirty = True
        self.refresh(step_row, action_row)

    def _invalid_places(self) -> Set[str]:
        field = self._config.field
        radius = self._config.robot.footprint_radius
        return {
            name for name, pose in self._points.items()
            if not is_pose_within_field(pose, field.length_x, field.width_y, radius)
            or self._config.stone_clearance(pose) < radius
        }

    def _route(self) -> List[str]:
        """Return what the table draws: the sequence being edited, or the whole plan."""
        sequence = self._editable()
        if self.tabs.currentIndex() == 1 and sequence is not None and sequence.actions:
            # Its parameters shown at the selected place, as a call would give it.
            where = self._selected if self._selected in self._points else HOME_DEFAULT
            given = {parameter: where for parameter in sequence.parameters}
            return [HOME_DEFAULT] + route(bind(sequence.actions, given))
        if self._plan is None:
            return []
        return plan_route(self._plan, self._sequences)

    def refresh(self, step_row: Optional[int] = None, action_row: Optional[int] = None) -> None:
        """Redraw everything from the model."""
        self._refreshing = True
        try:
            self.canvas.show_theme(
                self._points, self._route(), self._invalid_places(), self._selected,
                self.mirror_box.isChecked(),
            )
            self._fill_places()
            self._fill_plan(step_row)
            self._fill_sequences(action_row)
            self._fill_timeline()
            has_place = self._selected in self._points
            for button in (self.duplicate_button, self.turn_left_button,
                           self.turn_right_button, self.delete_place_button):
                button.setEnabled(has_place)
            self.undo_button.setEnabled(bool(self._undo))
            self.redo_button.setEnabled(bool(self._redo))
            self.save_button.setEnabled(self._dirty)
            if self._dirty:
                self._say('\n'.join(self.errors()))
            self.setWindowTitle(
                f'Éditeur de stratégie — {self._theme or "sans thème"}'
                + (' *' if self._dirty else ''))
        finally:
            self._refreshing = False

    def _fill_places(self) -> None:
        self.places.setRowCount(len(self._points))
        for row, (name, pose) in enumerate(self._points.items()):
            values = [name, f'{pose.x:.3f}', f'{pose.y:.3f}', f'{math.degrees(pose.theta):.1f}',
                      self._anchors.get(name, '')]
            for column, text in enumerate(values):
                self.places.setItem(row, column, QTableWidgetItem(text))
            if name == self._selected:
                self.places.selectRow(row)

    def _fill_plan(self, step_row: Optional[int]) -> None:
        editable = self._plan is not None
        self.custom_label.setVisible(not editable)
        for widget in (self.steps, self.wait_button, self.wait_seconds,
                       self.up_button, self.down_button, self.remove_step_button,
                       self.options_button, self.home_box, self.margin_spin):
            widget.setEnabled(editable)
        self.go_button.setEnabled(editable and self._selected in self._points)
        names = list(self._sequences)
        if [self.call_box.itemText(i) for i in range(self.call_box.count())] != names:
            chosen = self.call_box.currentText()
            self.call_box.clear()
            self.call_box.addItems(names)
            self.call_box.setCurrentText(chosen)
        self.call_box.setEnabled(editable and bool(names))
        self.call_button.setEnabled(editable and bool(names))
        current = self.steps.currentRow() if step_row is None else step_row
        self.steps.clear()
        self.home_box.clear()
        if self._plan is None:
            return
        for index, step in enumerate(self._plan.steps):
            item = QListWidgetItem(f'{index + 1}.  {step.label()}')
            # The step index survives a drag, which reorders items only.
            item.setData(Qt.ItemDataRole.UserRole, index)
            self.steps.addItem(item)
        self.steps.setCurrentRow(current)
        self.home_box.addItems([HOME_DEFAULT, *self._points])
        self.home_box.setCurrentText(self._plan.home)
        self.margin_spin.setValue(self._plan.home_margin)

    def _fill_sequences(self, action_row: Optional[int]) -> None:
        self.sequence_list.clear()
        for name, listed in self._sequences.items():
            self.sequence_list.addItem(name if listed.editable else f'{name}  (à la main)')
        names = list(self._sequences)
        if self._sequence in names:
            self.sequence_list.setCurrentRow(names.index(self._sequence))
        sequence = self._current()
        editable = sequence is not None and sequence.editable
        self.hand_written_label.setVisible(sequence is not None and not editable)
        for widget in (self.rename_sequence_button, self.delete_sequence_button,
                       self.sequence_description, self.add_parameter_button,
                       self.remove_parameter_button, self.actions, self.together_button,
                       self.action_up_button, self.action_down_button,
                       self.remove_action_button, *self.action_buttons.values()):
            widget.setEnabled(editable)
        self.new_sequence_button.setEnabled(bool(self._theme))
        self.sequence_description.setText(sequence.description if sequence else '')
        # A long description reads from its start.
        self.sequence_description.setCursorPosition(0)
        self.parameters_label.setText(
            'Lieux donnés par l’appel : '
            + (', '.join(sequence.parameters) or 'aucun') if sequence else '')
        current = self.actions.currentRow() if action_row is None else action_row
        self.actions.clear()
        actions = sequence.actions if sequence is not None and sequence.actions else []
        index = 0
        for group in groups(actions):
            for member, action in enumerate(group):
                # Actions done together share the number of the first.
                prefix = f'{index + 1}.' if member == 0 else '   ∥'
                item = QListWidgetItem(f'{prefix}  {describe(action)}')
                item.setData(Qt.ItemDataRole.UserRole, index + member)
                self.actions.addItem(item)
            index += len(group)
        self.actions.setCurrentRow(current)
        row = self.actions.currentRow()
        self.together_button.setChecked(0 <= row < len(actions) and actions[row].with_previous)
        self.together_button.setEnabled(editable and 1 <= row < len(actions))

    def _fill_timeline(self) -> None:
        plan = self._plan
        duration = self._config.field.match_duration
        if plan is None:
            self.timeline_bar.show_timing(duration, 0.0, [], None)
            self.timeline.setText('')
            return
        timing = estimate(
            plan, self._points, self._config.field.start_pose('yellow'), self._motion,
            duration, self._sequences, self._config.robot.actuators,
        )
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
        colour = {'ok': '#2e7d32', 'tight': '#ef6c00', 'late': '#c62828'}[verdict]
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
            'Survoler la barre pour le détail.</small>')


def _renamed(step: Step, old: str, new: str) -> Step:
    """Return the plain ``step`` with the place ``old`` called ``new``."""
    if step.is_call:
        return replace(step, places=tuple(
            (parameter, new if place == old else place) for parameter, place in step.places
        ))
    return replace(step, target=new) if step.target == old else step
