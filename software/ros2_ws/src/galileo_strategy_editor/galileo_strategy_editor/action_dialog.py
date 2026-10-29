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

"""Every value of one sequence action, in one dialog."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional

from galileo_strategy_editor.sequences import (
    Action, FLAG_NAME, Kind, NEAREST_WALL, PACED, STONE_ROLES,
)
from python_qt_binding.QtWidgets import (
    QCheckBox,
    QComboBox,
    QCompleter,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QLabel,
    QLineEdit,
    QSpinBox,
    QWidget,
)


TITLES = {
    Kind.GO: 'Aller à un lieu', Kind.WAIT: 'Attendre',
    Kind.TRANSLATE: 'Avancer ou reculer', Kind.CONTACT: 'Jusqu’au contact',
    Kind.ROTATE: 'Tourner sur place', Kind.RECALIBRATE: 'Se recaler contre un mur',
    Kind.ACTUATOR: 'Commander un actionneur', Kind.FLAG: 'Drapeau de la mémoire du match',
    Kind.TAKE: 'Noter des pierres prises', Kind.PUT: 'Noter des pierres posées',
}
EXPLAINED = {
    Kind.GO: 'Le robot roule jusqu’au lieu, en contournant les pierres.',
    Kind.TRANSLATE: 'Ligne droite, sans changer de cap.',
    # Bounded by navigation's route.contact_reach (ADR-044), backwards by
    # route.back_contact_reach (ADR-060).
    Kind.CONTACT: 'Avance jusqu’à toucher ce qui est devant (une pile de carrière), '
                  'ou recule jusqu’à ce que la palette du Graal soit dans la baie, '
                  'sans aller plus loin que la distance donnée.',
    Kind.ROTATE: 'Angles vus du côté jaune ; le côté bleu est miroité.',
    Kind.RECALIBRATE: 'Le robot choisit le mur le plus proche qu’il peut accoster, '
                      'ou se recale depuis un lieu qui nomme son mur.',
    Kind.FLAG: 'Un drapeau se relit dans les décisions des étapes du plan.',
    Kind.TAKE: 'Ne commande rien : dit à la table crue ce que le robot vient de prendre.',
    Kind.PUT: 'Ne commande rien : dit à la table crue ce que le robot vient de poser.',
}
# The longer of the two reaches; navigation refuses what exceeds its own.
CONTACT_REACH_CM = (1.0, 25.0)


@dataclass
class ActionChoices:
    """What the theme offers an action: places, actuator positions, known flags."""

    # Parameters first, written "{name}", then the theme's places that fit;
    # NEAREST_WALL, for a recalibration, lets the robot choose.
    places: List[str] = field(default_factory=list)
    actuators: Dict[str, List[str]] = field(default_factory=dict)
    flags: List[str] = field(default_factory=list)
    # The paces of robot.yaml a motion may name (ADR-062).
    paces: List[str] = field(default_factory=list)
    # False for the first action: nothing before it to run with.
    can_join: bool = True


class ActionDialog(QDialog):
    """Ask what one action of ``kind`` needs; OK stays off until it is valid."""

    def __init__(
        self, kind: Kind, choices: ActionChoices, current: Optional[Action] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle(TITLES[kind])
        self.setMinimumWidth(420)
        self._kind = kind
        current = current or Action(kind)
        form = QFormLayout(self)
        if kind in EXPLAINED:
            note = QLabel(EXPLAINED[kind])
            note.setWordWrap(True)
            form.addRow(note)
        self.place = QComboBox()
        for place in choices.places:
            self.place.addItem(
                'Le mur le plus proche (choisi en match)' if place == NEAREST_WALL else place,
                place)
        if current.target in choices.places:
            self.place.setCurrentIndex(choices.places.index(current.target))
        self.number = QDoubleSpinBox()
        self.count = QSpinBox()
        self.direction = QComboBox()
        self.actuator = QComboBox()
        self.position = QComboBox()
        self.flag = QLineEdit(current.flag)
        self.raised = QComboBox()
        self.problem = QLabel()
        self.problem.setStyleSheet('color: #c62828;')
        self._positions = choices.actuators
        if kind in (Kind.GO, Kind.RECALIBRATE):
            form.addRow('Lieu', self.place)
        elif kind in STONE_ROLES:
            form.addRow('Carrière' if kind is Kind.TAKE else 'Tour ou mur', self.place)
            self.count.setRange(1, 3)
            self.count.setSuffix(' pierre(s)')
            self.count.setValue(max(1, int(current.value or 1)))
            form.addRow('Combien', self.count)
        elif kind is Kind.WAIT:
            self._number(0.1, 100.0, ' s', current.value or 1.0)
            form.addRow('Durée', self.number)
        elif kind is Kind.TRANSLATE:
            self.direction.addItems(['Avancer', 'Reculer'])
            self.direction.setCurrentIndex(1 if current.value < 0.0 else 0)
            self._number(0.5, 300.0, ' cm', abs(current.value) * 100.0 or 10.0)
            form.addRow('Sens', self.direction)
            form.addRow('Distance', self.number)
        elif kind is Kind.CONTACT:
            self.direction.addItems(['Avancer', 'Reculer'])
            self.direction.setCurrentIndex(1 if current.value < 0.0 else 0)
            self._number(*CONTACT_REACH_CM, ' cm', abs(current.value) * 100.0 or 11.0)
            form.addRow('Sens', self.direction)
            form.addRow('Au plus', self.number)
        elif kind is Kind.ROTATE:
            self.direction.addItems(['À gauche (sens trigonométrique)', 'À droite'])
            self.direction.setCurrentIndex(1 if current.value < 0.0 else 0)
            self._number(1.0, 360.0, ' °', abs(math.degrees(current.value)) or 90.0)
            form.addRow('Sens', self.direction)
            form.addRow('Angle', self.number)
        elif kind is Kind.ACTUATOR:
            self.actuator.addItems(list(choices.actuators))
            if current.actuator in choices.actuators:
                self.actuator.setCurrentText(current.actuator)
            self._fill_positions(current.position)
            self.actuator.currentTextChanged.connect(lambda _: self._fill_positions(''))
            form.addRow('Actionneur', self.actuator)
            form.addRow('Position', self.position)
        elif kind is Kind.FLAG:
            self.flag.setPlaceholderText('ex. stack_held')
            self.flag.setCompleter(QCompleter(choices.flags))
            self.raised.addItems(['Lever', 'Baisser'])
            self.raised.setCurrentIndex(0 if current.raised else 1)
            form.addRow('Drapeau', self.flag)
            form.addRow('', self.problem)
            form.addRow('Le', self.raised)
        # A motion at the full profile unless a pace of robot.yaml slows it;
        # a pace the file no longer has stays shown, for the checks to name.
        self.pace = QComboBox()
        self.pace.addItem('Profil entier (rapide)', '')
        for pace in [*choices.paces, *([current.pace] if current.pace and current.pace
                                       not in choices.paces else [])]:
            self.pace.addItem(pace, pace)
        self.pace.setCurrentIndex(max(0, self.pace.findData(current.pace)))
        if kind in PACED:
            form.addRow('Allure', self.pace)
        self.together = QCheckBox('En même temps que l’action précédente')
        self.together.setChecked(current.with_previous and choices.can_join)
        self.together.setEnabled(choices.can_join)
        form.addRow(self.together)
        self._buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self._buttons.accepted.connect(self.accept)
        self._buttons.rejected.connect(self.reject)
        form.addRow(self._buttons)
        self.flag.textChanged.connect(lambda _: self._check())
        self._check()

    def _number(self, low: float, high: float, suffix: str, value: float) -> None:
        self.number.setRange(low, high)
        self.number.setDecimals(1)
        self.number.setSuffix(suffix)
        self.number.setValue(value)

    def _fill_positions(self, keep: str) -> None:
        self.position.clear()
        self.position.addItems(self._positions.get(self.actuator.currentText(), []))
        if keep:
            self.position.setCurrentText(keep)

    def _check(self) -> None:
        problem = ''
        if self._kind is Kind.FLAG and not FLAG_NAME.match(self.flag.text().strip()):
            problem = 'minuscules, chiffres et _, en commençant par une lettre'
        self.problem.setText(problem)
        self._buttons.button(QDialogButtonBox.StandardButton.Ok).setEnabled(not problem)

    def action(self) -> Action:
        """Return the action the dialog shows."""
        kind, together = self._kind, self.together.isChecked()
        place = str(self.place.currentData() or '')
        pace = str(self.pace.currentData() or '') if kind in PACED else ''
        if kind is Kind.GO:
            return Action(kind, target=place, pace=pace, with_previous=together)
        if kind is Kind.RECALIBRATE:
            return Action(kind, target=place, with_previous=together)
        if kind in STONE_ROLES:
            return Action(kind, target=place,
                          value=float(self.count.value()), with_previous=together)
        if kind is Kind.ACTUATOR:
            return Action(kind, actuator=self.actuator.currentText(),
                          position=self.position.currentText(), with_previous=together)
        if kind is Kind.FLAG:
            return Action(kind, flag=self.flag.text().strip(),
                          raised=self.raised.currentIndex() == 0, with_previous=together)
        value = float(self.number.value())
        if (kind in (Kind.TRANSLATE, Kind.ROTATE, Kind.CONTACT)
                and self.direction.currentIndex() == 1):
            value = -value
        if kind in (Kind.TRANSLATE, Kind.CONTACT):
            value /= 100.0
        elif kind is Kind.ROTATE:
            value = math.radians(value)
        return Action(kind, value=value, pace=pace, with_previous=together)
