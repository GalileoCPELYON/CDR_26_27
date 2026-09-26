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

"""The decisions of one plan step, in a dialog (ADR-036)."""

from __future__ import annotations

import re
from typing import List, Mapping, Optional, Sequence as Listing, Tuple

from galileo_strategy_editor.sequences import Sequence
from galileo_strategy_editor.theme import FlagState, MAX_RETRIES, Step
from python_qt_binding.QtWidgets import (
    QComboBox,
    QCompleter,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QSpinBox,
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


class StepOptionsDialog(QDialog):
    """Ask when a step plays, what it does on failure, and what it remembers."""

    def __init__(
        self, step: Step, places: Listing[str], sequences: Mapping[str, Sequence],
        flags: Listing[str], match_duration: float, parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(f'Décisions — {step.action_label()}')
        self._step = step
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
        self.retries.setValue(step.retries)
        self.retries.setEnabled(not step.is_wait)
        self.retry_wait = QDoubleSpinBox()
        self.retry_wait.setRange(0.0, 20.0)
        self.retry_wait.setSuffix(' s')
        self.retry_wait.setValue(step.retry_wait)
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

        retry = QHBoxLayout()
        retry.addWidget(self.retries)
        retry.addWidget(QLabel('après'))
        retry.addWidget(self.retry_wait)
        form = QFormLayout(self)
        form.addRow(QLabel('<b>Jouer l’étape seulement…</b>'))
        form.addRow('s’il reste plus de', self.time_above)
        form.addRow('si ces drapeaux sont levés', self.when_raised)
        form.addRow('si ces drapeaux sont baissés', self.when_lowered)
        form.addRow(QLabel('<b>Si elle échoue…</b>'))
        form.addRow('bloquée : réessayer', retry)
        form.addRow('sinon', self.otherwise)
        form.addRow(QLabel('<b>Si elle réussit…</b>'))
        form.addRow('lever', self.then_raised)
        form.addRow('baisser', self.then_lowered)
        note = QLabel(
            'Drapeaux : noms en minuscules, séparés par des virgules. Un drapeau '
            'jamais levé est baissé. Une étape qui ne se joue pas, ou échoue '
            'quand même, est sautée.')
        note.setWordWrap(True)
        form.addRow(note)
        form.addRow(buttons)

    @staticmethod
    def _flags_edit(known: Listing[str], flags: List[str]) -> QLineEdit:
        edit = QLineEdit(', '.join(flags))
        edit.setPlaceholderText('aucun')
        edit.setCompleter(QCompleter(list(known)))
        return edit

    def step(self) -> Step:
        """Return the step with the decisions the dialog shows."""
        _, otherwise = self._alternatives[self.otherwise.currentIndex()]
        return Step(
            target=self._step.target, seconds=self._step.seconds,
            sequence=self._step.sequence, places=self._step.places,
            time_above=float(self.time_above.value()),
            when=flag_states(self.when_raised.text(), self.when_lowered.text()),
            retries=int(self.retries.value()) if not self._step.is_wait else 0,
            retry_wait=float(self.retry_wait.value()),
            otherwise=otherwise,
            then=flag_states(self.then_raised.text(), self.then_lowered.text()),
        )
