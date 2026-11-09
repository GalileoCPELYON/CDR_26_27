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

"""Choose the places and sequences to take from another theme."""

from __future__ import annotations

import copy
from dataclasses import dataclass
import math
from typing import Callable, List, Optional

from galileo_strategy_editor.transfer import (
    import_parts,
    Match,
    place_match,
    places_used,
    sequence_match,
    ThemeParts,
)
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtGui import QBrush, QColor
from python_qt_binding.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


@dataclass(frozen=True)
class ImportChoice:
    """What the operator chose to take, and from which theme."""

    theme: str
    places: List[str]
    sequences: List[str]
    overwrite: bool = False


MATCH_COLOURS = {
    Match.NEW: '#2e7d32', Match.SAME: '#757575', Match.DIFFERENT: '#ef6c00',
    Match.HAND_WRITTEN: '#9e9e9e',
}


def _checked(listing: QListWidget) -> List[str]:
    return [
        str(listing.item(row).data(Qt.ItemDataRole.UserRole))
        for row in range(listing.count())
        if listing.item(row).checkState() == Qt.CheckState.Checked
    ]


class ImportDialog(QDialog):
    """Lists another theme's places and sequences, each against this theme's."""

    def __init__(
        self, themes: List[str], read: Callable[[str], ThemeParts], target: ThemeParts,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle('Importer depuis un autre thème')
        self.resize(760, 520)
        self._read, self._target = read, target
        self._source = ThemeParts()
        self.theme_box = QComboBox()
        self.theme_box.addItems(themes)
        self.places = QListWidget()
        self.sequences = QListWidget()
        self.overwrite = QCheckBox('Remplacer ce qui existe ici sous le même nom')
        self.overwrite.setToolTip(
            'Sinon un lieu ou une séquence qui diffère ici est gardé tel quel')
        self.preview = QLabel()
        self.preview.setWordWrap(True)
        self.preview.setObjectName('hint')
        self.buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setText('Importer')
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)

        grid = QGridLayout()
        for column, (title, listing) in enumerate(
                (('Lieux', self.places), ('Séquences', self.sequences))):
            everything = QPushButton('Tout')
            nothing = QPushButton('Rien')
            everything.clicked.connect(lambda _=False, shown=listing: self._check_all(shown, True))
            nothing.clicked.connect(lambda _=False, shown=listing: self._check_all(shown, False))
            header = QHBoxLayout()
            header.addWidget(QLabel(f'<b>{title}</b>'))
            header.addStretch(1)
            header.addWidget(everything)
            header.addWidget(nothing)
            grid.addLayout(header, 0, column)
            grid.addWidget(listing, 1, column)
        layout = QVBoxLayout(self)
        source = QHBoxLayout()
        source.addWidget(QLabel('Thème source :'))
        source.addWidget(self.theme_box, 1)
        layout.addLayout(source)
        layout.addLayout(grid, 1)
        note = QLabel('Une séquence apporte les lieux qu’elle nomme elle-même ; '
                      'ses paramètres restent à donner dans le plan.')
        note.setObjectName('hint')
        note.setWordWrap(True)
        layout.addWidget(note)
        layout.addWidget(self.overwrite)
        layout.addWidget(self.preview)
        layout.addWidget(self.buttons)

        self.theme_box.currentTextChanged.connect(self._load)
        self.places.itemChanged.connect(lambda _: self._update_preview())
        self.sequences.itemChanged.connect(lambda _: self._update_preview())
        self.overwrite.toggled.connect(lambda _: self._update_preview())
        self._load(self.theme_box.currentText())

    def _check_all(self, listing: QListWidget, checked: bool) -> None:
        for row in range(listing.count()):
            item = listing.item(row)
            if item.flags() & Qt.ItemFlag.ItemIsEnabled:
                item.setCheckState(Qt.CheckState.Checked if checked else Qt.CheckState.Unchecked)

    def _entry(self, listing: QListWidget, name: str, detail: str, match: Match,
               tip: str) -> None:
        item = QListWidgetItem(f'{name}   {detail}   — {match.value}')
        item.setData(Qt.ItemDataRole.UserRole, name)
        item.setToolTip(tip)
        item.setForeground(QBrush(QColor(MATCH_COLOURS[match])))
        flags = Qt.ItemFlag.ItemIsUserCheckable
        if match is not Match.HAND_WRITTEN:
            flags |= Qt.ItemFlag.ItemIsEnabled
        item.setFlags(flags)
        item.setCheckState(Qt.CheckState.Unchecked)
        listing.addItem(item)

    def _load(self, theme: str) -> None:
        self.places.blockSignals(True)
        self.sequences.blockSignals(True)
        self.places.clear()
        self.sequences.clear()
        self._source = self._read(theme) if theme else ThemeParts()
        for name, pose in self._source.points.items():
            extra = [f'mur {self._source.walls[name]}'] if name in self._source.walls else []
            extra += [f'sur {self._source.anchors[name]}'] if name in self._source.anchors else []
            detail = f'({pose.x:.2f} ; {pose.y:.2f} ; {math.degrees(pose.theta):.0f}°)'
            self._entry(self.places, name, detail, place_match(
                self._source, self._target, name), ', '.join(extra))
        for name, sequence in self._source.sequences.items():
            used = places_used(sequence)
            tip = '\n'.join(filter(None, [
                sequence.description, f'Apporte : {", ".join(used)}' if used else '']))
            self._entry(self.sequences, name, f'({", ".join(sequence.parameters)})',
                        sequence_match(self._source, self._target, name), tip)
        self.places.blockSignals(False)
        self.sequences.blockSignals(False)
        self._update_preview()

    def choice(self) -> ImportChoice:
        """Return what is checked."""
        return ImportChoice(self.theme_box.currentText(), _checked(self.places),
                            _checked(self.sequences), self.overwrite.isChecked())

    def _update_preview(self) -> None:
        """Say what importing would do, by doing it on a copy."""
        chosen = self.choice()
        report = import_parts(copy.deepcopy(self._target), self._source, chosen.places,
                              chosen.sequences, chosen.overwrite)
        nothing = not chosen.places and not chosen.sequences
        self.preview.setText(
            'Cocher ce qu’il faut importer.' if nothing else report.text(planned=True))
        self.buttons.button(QDialogButtonBox.StandardButton.Ok).setEnabled(
            bool(report.places or report.sequences))
