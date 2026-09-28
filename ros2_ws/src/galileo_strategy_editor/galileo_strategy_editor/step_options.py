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

"""One plan step in a dialog: what it does, and its decisions (ADR-036)."""

from __future__ import annotations

import re
from typing import List, Mapping, Optional, Sequence as Listing, Tuple

from galileo_strategy_editor.sequences import Sequence
from galileo_strategy_editor.theme import FlagState, MAX_RETRIES, Step
from python_qt_binding.QtCore import QModelIndex
from python_qt_binding.QtWidgets import (
    QComboBox,
    QCompleter,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)


def flag_list(text: str) -> List[str]:
    """Read flags written one after the other, separated by commas or spaces."""
    return [flag for flag in re.split(r'[\s,]+', text.strip()) if flag]


def flag_states(raised: str, lowered: str) -> Tuple[FlagState, ...]:
    """Pair each flag with the state it must have, raised ones first."""
    return (*((flag, True) for flag in flag_list(raised)),
            *((flag, False) for flag in flag_list(lowered)))


def alternatives(
    step: Step, places: Listing[str], sequences: Mapping[str, Sequence],
) -> List[Tuple[str, Optional[Step]]]:
    """Return what may replace ``step`` when it still fails, in the operator's words."""
    found: List[Tuple[str, Optional[Step]]] = [('rien : l’étape est sautée', None)]
    found += [(f'Aller à {place}', Step(target=place)) for place in places]
    called = sequences.get(step.sequence) if step.is_call else None
    if called is not None and called.parameters:
        # The same sequence somewhere else: another stock when this one is taken.
        found += [
            (f'{called.name} à {place}',
             Step(sequence=called.name, places=tuple(
                 (parameter, place) for parameter in called.parameters)))
            for place in places
        ]
    found += [(f'Jouer {name}', Step(sequence=name))
              for name, sequence in sequences.items() if not sequence.parameters]
    if step.otherwise is not None and all(
            option != step.otherwise for _, option in found):
        found.append((step.otherwise.action_label(), step.otherwise))
    return found


class FlagCompleter(QCompleter):
    """Complete the flag being typed, after those already written."""

    def splitPath(self, path: str) -> List[str]:  # noqa: N802 (Qt override)
        return [re.split(r'[\s,]+', path)[-1]]

    def pathFromIndex(self, index: QModelIndex) -> str:  # noqa: N802 (Qt override)
        widget = self.widget()
        written = widget.text() if isinstance(widget, QLineEdit) else ''
        return re.sub(r'[^\s,]*$', '', written) + super().pathFromIndex(index)


class StepOptionsDialog(QDialog):
    """Ask what a step does, when it plays, what on failure, what it remembers."""

    def __init__(
        self, step: Step, places: Listing[str], sequences: Mapping[str, Sequence],
        flags: Listing[str], match_duration: float, parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(f'Étape — {step.action_label()}')
        self.setMinimumWidth(480)
        self._step = step
        # What the step does: its place, its duration, or its sequence's places.
        self.target = self._places_box(places, step.target)
        self.seconds = QDoubleSpinBox()
        self.seconds.setRange(0.1, match_duration)
        self.seconds.setSuffix(' s')
        self.seconds.setValue(step.seconds or 1.0)
        self.given = {parameter: self._places_box(places, place)
                      for parameter, place in step.places}
        self.time_above = QDoubleSpinBox()
        self.time_above.setRange(0.0, match_duration)
        self.time_above.setSuffix(' s')
        self.time_above.setSpecialValueText('toujours')
        self.time_above.setValue(step.time_above)
        self.when_raised = self._flags_edit(flags, [f for f, up in step.when if up])
        self.when_lowered = self._flags_edit(flags, [f for f, up in step.when if not up])
        self.retries = QSpinBox()
        self.retries.setRange(0, MAX_RETRIES)
        self.retries.setSuffix(' fois')
        self.retries.setSpecialValueText('non')
        self.retries.setValue(step.retries)
        self.retries.setEnabled(not step.is_wait)
        self.retry_wait = QDoubleSpinBox()
        self.retry_wait.setRange(0.0, 20.0)
        self.retry_wait.setSuffix(' s')
        self.retry_wait.setValue(step.retry_wait)
        self.retry_wait.setEnabled(not step.is_wait)
        self.otherwise = QComboBox()
        self._alternatives = alternatives(step, places, sequences)
        for label, _ in self._alternatives:
            self.otherwise.addItem(label)
        self.otherwise.setCurrentIndex(next(
            index for index, (_, option) in enumerate(self._alternatives)
            if option == step.otherwise))
        self.then_raised = self._flags_edit(flags, [f for f, up in step.then if up])
        self.then_lowered = self._flags_edit(flags, [f for f, up in step.then if not up])
        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)

        self._boxes: List[QGroupBox] = []
        action = self._section('Ce que fait l’étape')
        if step.is_call:
            called = sequences.get(step.sequence)
            action.addRow(QLabel(f'Joue la séquence <b>{step.sequence}</b>'))
            if called is not None and called.description:
                # Its first sentence; the whole of it on hover.
                description = QLabel(f'<i>{called.description.split(". ")[0]}</i>')
                description.setWordWrap(True)
                description.setToolTip(called.description)
                action.addRow(description)
            for parameter, box in self.given.items():
                action.addRow(f'lieu « {parameter} »', box)
        elif step.is_wait:
            action.addRow('attendre', self.seconds)
        else:
            action.addRow('aller à', self.target)
        condition = self._section('Jouer l’étape seulement…')
        condition.addRow('s’il reste plus de', self.time_above)
        condition.addRow('si ces drapeaux sont levés', self.when_raised)
        condition.addRow('si ces drapeaux sont baissés', self.when_lowered)
        retry = QHBoxLayout()
        retry.addWidget(self.retries)
        retry.addWidget(QLabel('après'))
        retry.addWidget(self.retry_wait)
        failure = self._section('Si elle échoue…')
        failure.addRow('bloquée : réessayer', retry)
        failure.addRow('sinon, à la place', self.otherwise)
        success = self._section('Si elle réussit…')
        success.addRow('lever', self.then_raised)
        success.addRow('baisser', self.then_lowered)
        known = ', '.join(flags) or 'aucun pour l’instant'
        note = QLabel(
            f'Drapeaux connus : {known}. Plusieurs drapeaux se séparent par des '
            'virgules ; un drapeau jamais levé est baissé. Une étape qui ne se '
            'joue pas, ou échoue quand même, est sautée.')
        note.setWordWrap(True)
        note.setStyleSheet('color: #616161;')
        layout = QVBoxLayout(self)
        for box in self._boxes:
            layout.addWidget(box)
        layout.addWidget(note)
        layout.addWidget(buttons)

    def _section(self, title: str) -> QFormLayout:
        box = QGroupBox(title)
        self._boxes.append(box)
        return QFormLayout(box)

    @staticmethod
    def _places_box(places: Listing[str], current: str) -> QComboBox:
        box = QComboBox()
        box.addItems(list(places))
        if current and current not in places:
            # An unknown place stays shown: the problems list names it.
            box.addItem(current)
        box.setCurrentText(current)
        return box

    @staticmethod
    def _flags_edit(known: Listing[str], flags: List[str]) -> QLineEdit:
        edit = QLineEdit(', '.join(flags))
        edit.setPlaceholderText('aucun')
        edit.setCompleter(FlagCompleter(list(known), edit))
        return edit

    def step(self) -> Step:
        """Return the step with what the dialog shows."""
        _, otherwise = self._alternatives[self.otherwise.currentIndex()]
        step = self._step
        return Step(
            target=self.target.currentText() if step.target else '',
            seconds=float(self.seconds.value()) if step.is_wait else step.seconds,
            sequence=step.sequence,
            places=tuple((parameter, box.currentText()) for parameter, box in self.given.items()),
            time_above=float(self.time_above.value()),
            when=flag_states(self.when_raised.text(), self.when_lowered.text()),
            retries=int(self.retries.value()) if not step.is_wait else 0,
            retry_wait=float(self.retry_wait.value()),
            otherwise=otherwise,
            then=flag_states(self.then_raised.text(), self.then_lowered.text()),
        )
