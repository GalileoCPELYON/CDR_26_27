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
from galileo_strategy_editor.theme import (
    dump_points,
    estimate,
    HOME_DEFAULT,
    load_points,
    load_walls,
    Motion,
    parse_tree,
    Plan,
    problems,
    render_tree,
    Step,
)
from galileo_strategy_editor.timeline import TimelineBar
from python_qt_binding.QtCore import QPointF, Qt
from python_qt_binding.QtGui import QKeySequence
from python_qt_binding.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QMenu,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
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

Snapshot = Tuple[Dict[str, Pose], Optional[Plan], str]


class EditorWindow(QWidget):
    """Edit a theme of galileo_strategy in its source folder."""

    def __init__(
        self, config: ProjectConfig, motion: Motion, themes_dir: Path, table_image: str = '',
    ) -> None:
        super().__init__()
        self.resize(1480, 860)
        self._config, self._motion, self._themes_dir = config, motion, themes_dir
        self._points: Dict[str, Pose] = {}
        # Edges some places recalibrate against (ADR-032): kept, not edited here.
        self._walls: Dict[str, str] = {}
        self._plan: Optional[Plan] = Plan()
        self._theme = ''
        self._selected = ''
        self._dirty = False
        self._refreshing = False
        self._undo: List[Snapshot] = []
        self._redo: List[Snapshot] = []
        # Asked before losing unsaved work; replaced in tests.
        self.confirm_discard: Callable[[], bool] = self._ask_discard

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
        self.undo_button = QPushButton('Annuler')
        self.redo_button = QPushButton('Rétablir')
        self.duplicate_button = QPushButton('Dupliquer')
        self.turn_left_button = QPushButton('↺ 15°')
        self.turn_right_button = QPushButton('↻ 15°')
        self.delete_place_button = QPushButton('Supprimer')
        self.status = QLabel()
        self.places = QTableWidget(0, 4)
        self.places.setHorizontalHeaderLabels(['Lieu', 'x (m)', 'y (m)', 'cap (°)'])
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
        self.home_box = QComboBox()
        self.margin_spin = QDoubleSpinBox()
        self.margin_spin.setRange(0.0, self._config.field.match_duration)
        self.margin_spin.setSuffix(' s')
        self.custom_label = QLabel(
            'Arbre écrit à la main : seuls les lieux se modifient ici ; '
            'l’arbre se retouche dans Groot2.')
        self.custom_label.setWordWrap(True)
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
        for button in (self.up_button, self.down_button, self.remove_step_button):
            ordering.addWidget(button)
        plan_layout.addLayout(ordering)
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
        side = QVBoxLayout()
        side.addLayout(top)
        side.addWidget(places, 2)
        side.addWidget(plan, 3)
        side.addWidget(timing)
        side.addWidget(self.messages)
        layout = QHBoxLayout(self)
        layout.addLayout(left, 3)
        layout.addLayout(side, 2)

    def _connect(self) -> None:
        self.theme_box.activated.connect(
            lambda _: self._switch_theme(self.theme_box.currentText()))
        self.new_button.clicked.connect(self._ask_new_theme)
        self.save_button.clicked.connect(self.save)
        self.select_button.clicked.connect(lambda: self.set_mode(Mode.SELECT))
        self.add_button.clicked.connect(lambda: self.set_mode(Mode.ADD))
        self.grid_box.currentIndexChanged.connect(self._set_grid)
        self.mirror_box.toggled.connect(lambda _: self.refresh())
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
        self.home_box.activated.connect(lambda _: self._set_home(self.home_box.currentText()))
        self.margin_spin.valueChanged.connect(self._set_margin)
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
        tree = folder / 'tree.xml'
        self._plan = parse_tree(tree.read_text(encoding='utf-8')) if tree.is_file() else Plan()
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
        self._walls = {}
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
        """Everything that would make the engine or the bringup refuse the theme."""
        found = problems(self._plan, self._points) if self._plan is not None else []
        if not self._points:
            found.append('ajoutez au moins un lieu')
            return found
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'points.yaml'
            path.write_text(dump_points(self._points, self._walls), encoding='utf-8')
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
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'points.yaml').write_text(
            dump_points(self._points, self._walls), encoding='utf-8',
        )
        if self._plan is not None:
            (folder / 'tree.xml').write_text(render_tree(self._plan), encoding='utf-8')
        installed = self._publish_installed(folder)
        self._dirty = False
        self.refresh()
        self._say(
            f'Enregistré dans {folder}.'
            + (' Relancer le bringup suffit pour le jouer.' if installed
               else ' Reconstruire galileo_strategy pour le jouer.'),
            good=True)
        return True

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
            # sequences/ holds the theme's reusable subtrees (ADR-031).
            if source.is_dir():
                shutil.copytree(source, copy_to, dirs_exist_ok=True)
            else:
                shutil.copyfile(source, copy_to)
        return True

    # -- undo -----------------------------------------------------------------

    def _snapshot(self) -> Snapshot:
        return dict(self._points), copy.deepcopy(self._plan), self._selected

    def _checkpoint(self) -> None:
        """Remember the theme before a change; one call per operator gesture."""
        self._undo.append(self._snapshot())
        del self._undo[:-UNDO_DEPTH]
        self._redo.clear()

    def _restore(self, snapshot: Snapshot) -> None:
        self._points, self._plan, self._selected = snapshot
        self._points = dict(self._points)
        self._plan = copy.deepcopy(self._plan)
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
        """Add a place at a table point, facing +x, and select it."""
        self._checkpoint()
        name = self._free_name('place')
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
        if self._plan is not None:
            self._plan.steps = [step for step in self._plan.steps if step.target != name]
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
        if self._plan is not None:
            self._plan.steps = [
                Step(target=new) if step.target == old else step for step in self._plan.steps
            ]
            if self._plan.home == old:
                self._plan.home = new
        self._changed(select=new)
        return None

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

    def _on_step_activated(self, item: QListWidgetItem) -> None:
        if self._plan is None:
            return
        row = self.steps.row(item)
        step = self._plan.steps[row]
        if not step.is_wait:
            self._select(step.target)
            return
        seconds, accepted = QInputDialog.getDouble(
            self, 'Attente', 'Durée (s) :', step.seconds, 0.1, 100.0, 1)
        if accepted:
            self._checkpoint()
            self._plan.steps[row] = Step(seconds=float(seconds))
            self._changed(step_row=row)

    def _remove_step(self) -> None:
        row = self.steps.currentRow()
        if self._plan is not None and 0 <= row < len(self._plan.steps):
            self._checkpoint()
            del self._plan.steps[row]
            self._changed(step_row=min(row, len(self._plan.steps) - 1))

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

    # -- display --------------------------------------------------------------

    def _say(self, text: str, good: bool = False) -> None:
        self.messages.setStyleSheet(f"color: {'#2e7d32' if good else '#c62828'};")
        self.messages.setText(text)

    def _changed(self, select: Optional[str] = None, step_row: Optional[int] = None) -> None:
        if select is not None:
            self._selected = select
        self._dirty = True
        self.refresh(step_row)

    def _invalid_places(self) -> Set[str]:
        field = self._config.field
        radius = self._config.robot.footprint_radius
        return {
            name for name, pose in self._points.items()
            if not is_pose_within_field(pose, field.length_x, field.width_y, radius)
        }

    def refresh(self, step_row: Optional[int] = None) -> None:
        """Redraw everything from the model."""
        self._refreshing = True
        try:
            plan = self._plan
            route = ([HOME_DEFAULT] + [s.target for s in plan.steps if not s.is_wait]
                     + [plan.home]) if plan is not None else []
            self.canvas.show_theme(
                self._points, route, self._invalid_places(), self._selected,
                self.mirror_box.isChecked(),
            )
            self._fill_places()
            self._fill_plan(step_row)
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
            values = [name, f'{pose.x:.3f}', f'{pose.y:.3f}', f'{math.degrees(pose.theta):.1f}']
            for column, text in enumerate(values):
                self.places.setItem(row, column, QTableWidgetItem(text))
            if name == self._selected:
                self.places.selectRow(row)

    def _fill_plan(self, step_row: Optional[int]) -> None:
        editable = self._plan is not None
        self.custom_label.setVisible(not editable)
        for widget in (self.steps, self.wait_button, self.wait_seconds,
                       self.up_button, self.down_button, self.remove_step_button,
                       self.home_box, self.margin_spin):
            widget.setEnabled(editable)
        self.go_button.setEnabled(editable and self._selected in self._points)
        current = self.steps.currentRow() if step_row is None else step_row
        self.steps.clear()
        self.home_box.clear()
        if self._plan is None:
            return
        for index, step in enumerate(self._plan.steps):
            text = (f'{index + 1}.  Attendre {step.seconds:g} s' if step.is_wait
                    else f'{index + 1}.  Aller à {step.target}')
            item = QListWidgetItem(text)
            # The step index survives a drag, which reorders items only.
            item.setData(Qt.ItemDataRole.UserRole, index)
            self.steps.addItem(item)
        self.steps.setCurrentRow(current)
        self.home_box.addItems([HOME_DEFAULT, *self._points])
        self.home_box.setCurrentText(self._plan.home)
        self.margin_spin.setValue(self._plan.home_margin)

    def _fill_timeline(self) -> None:
        plan = self._plan
        duration = self._config.field.match_duration
        if plan is None:
            self.timeline_bar.show_timing(duration, 0.0, [], None)
            self.timeline.setText('')
            return
        timing = estimate(
            plan, self._points, self._config.field.start_pose('yellow'), self._motion,
            duration,
        )
        segments, start = [], 0.0
        for index, end in enumerate(timing.step_ends):
            step = plan.steps[index]
            label = f'Attendre {step.seconds:g} s' if step.is_wait else f'Aller à {step.target}'
            segments.append((f'{index + 1}. {label}', start, end, step.is_wait))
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
        self.timeline.setText(
            f'<b style="color:{colour}">Retour à {plan.home} vers '
            f'{timing.home_arrival:.0f} s sur {duration:.0f} s</b>{cut}<br>'
            '<small>Estimation optimiste : limites de vitesse, sans obstacle ni recalage. '
            'Survoler la barre pour le détail.</small>')
