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

"""The bar under the table that tries the theme in Gazebo."""

from __future__ import annotations

from typing import Callable, List, Optional, Protocol, Tuple

from galileo_config import Pose
from galileo_strategy_editor.live import ARMED, FINISHED, LiveState, MATCH_STATES, PREPARING
from galileo_strategy_editor.live import RUNNING
from galileo_strategy_editor.style import BAD, GOOD, MUTED, WARN
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout

POLL_MS = 150
# (sequence, parameters, places): what the editor offers to play.
Played = Tuple[str, List[str], List[str]]


class Simulation(Protocol):
    """What the panel asks of the simulation; galileo_strategy_editor.live.Live."""

    def state(self) -> LiveState: ...

    def follow(self, theme: str) -> None: ...

    def reload(self, theme: str) -> bool: ...

    def launch_gazebo(self, theme: str) -> None: ...

    def play_sequence(self, theme: str, sequence: str, parameters: List[str],
                      places: List[str]) -> bool: ...

    def play_match(self, theme: str) -> bool: ...

    def stop(self) -> bool: ...

    def reset(self) -> bool: ...


class SimPanel(QFrame):
    """Says what the simulation does and plays the theme edited in it."""

    def __init__(
        self, simulation: Simulation, theme: Callable[[], str], saved: Callable[[], bool],
        played: Callable[[], Optional[Played]], show_robot: Callable[[Optional[Pose]], None],
        new_try: Callable[[], None],
    ) -> None:
        super().__init__()
        self.setObjectName('simulation')
        self.simulation = simulation
        self._theme, self._saved, self._played = theme, saved, played
        self._show_robot, self._new_try = show_robot, new_try
        self.status = QLabel()
        self.notice = QLabel()
        self.notice.setWordWrap(True)
        self.gazebo_button = QPushButton('Lancer Gazebo')
        self.gazebo_button.setToolTip(
            'Lancer la simulation à côté de l’éditeur ; le moteur de stratégie y joue '
            'les thèmes enregistrés ici, relancé à chaque enregistrement')
        self.reset_button = QPushButton('⟲ Au départ')
        self.reset_button.setToolTip(
            'Finir le match s’il le faut, reposer le robot au coin, puis la séquence de départ')
        self.sequence_button = QPushButton('▶ Séquence')
        self.sequence_button.setObjectName('play')
        self.match_button = QPushButton('▶ Match')
        self.match_button.setObjectName('play')
        self.stop_button = QPushButton('■ Arrêter')
        self.stop_button.setObjectName('stop')
        self.stop_button.setToolTip(
            'Annuler la séquence ; un match se finit par l’arrêt d’urgence, aussitôt relâché')
        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(self.status, 1)
        for button in (self.gazebo_button, self.reset_button, self.sequence_button,
                       self.match_button, self.stop_button):
            row.addWidget(button)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(2)
        layout.addLayout(row)
        layout.addWidget(self.notice)
        self.gazebo_button.clicked.connect(
            lambda: self.simulation.launch_gazebo(self._theme()))
        self.reset_button.clicked.connect(self._reset)
        self.sequence_button.clicked.connect(self.play_sequence)
        self.match_button.clicked.connect(self.play_match)
        self.stop_button.clicked.connect(lambda: self.simulation.stop())
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll)
        # The first poll comes once the editor around it is built.
        self._timer.start(POLL_MS)

    def saved(self, theme: str) -> None:
        """Play the theme just saved: the engine starts again on it."""
        self.simulation.reload(theme)

    def _reset(self) -> None:
        if self.simulation.reset():
            self._new_try()

    def play_sequence(self) -> bool:
        """Save, then play the sequence the editor shows, at its places."""
        played = self._played()
        if played is None or not self._saved():
            return False
        self._new_try()
        sequence, parameters, places = played
        return self.simulation.play_sequence(self._theme(), sequence, parameters, places)

    def play_match(self) -> bool:
        """Save, then play the whole plan from the start cord."""
        if not self._saved():
            return False
        self._new_try()
        return self.simulation.play_match(self._theme())

    def poll(self) -> None:
        """Show the simulation as it is now."""
        self.simulation.follow(self._theme())
        state = self.simulation.state()
        self._show_robot(state.robot if state.connected else None)
        self.status.setText(_status(state))
        self.notice.setText(state.notice)
        self.notice.setStyleSheet(f'color: {GOOD if state.good else BAD};')
        self.notice.setVisible(bool(state.notice))
        idle = state.connected and not state.busy
        self.gazebo_button.setVisible(not state.connected and not state.gazebo)
        self.reset_button.setEnabled(idle)
        played = self._played()
        self.sequence_button.setEnabled(
            idle and state.match == PREPARING and played is not None)
        self.sequence_button.setToolTip(
            f'Enregistrer puis jouer {played[0]} ({", ".join(played[2]) or "sans lieu"})'
            if played is not None else
            'Choisir une séquence (onglet Séquences : au lieu sélectionné) '
            'ou une étape qui en joue une (Plan de match)')
        self.match_button.setEnabled(idle and state.match != RUNNING)
        self.match_button.setToolTip(
            'Enregistrer, armer sur ce thème et tirer la tirette'
            + (' ; d’abord au départ : ' + ', '.join(state.blockers) if state.blockers
               else ' ; d’abord au départ' if state.match != PREPARING else ''))
        self.stop_button.setEnabled(state.connected and (
            bool(state.busy) or state.match == RUNNING))


def _status(state: LiveState) -> str:
    """Say in one line whether the simulation answers, and where the match stands."""
    if not state.connected:
        text = 'Gazebo démarre…' if state.gazebo else 'pas de simulation'
        return f'<b style="color:{MUTED}">○ Simulation</b> — {text}'
    colour = {PREPARING: GOOD, ARMED: WARN, RUNNING: '#1565c0', FINISHED: MUTED}.get(
        state.match, MUTED)
    parts = [f'<b style="color:{colour}">● Simulation</b>', MATCH_STATES.get(state.match, '?')]
    if state.match == RUNNING:
        parts.append(f'{state.remaining:.0f} s restantes')
    engine = {'editor': 'moteur : éditeur', 'bringup': 'moteur : bringup (pas de rechargement)'}
    if state.theme:
        parts.append(f'joue « {state.theme} »')
    if state.engine:
        parts.append(engine[state.engine])
    elif not state.themes:
        parts.append('moteur de stratégie absent')
    if state.busy:
        parts.append(f'<i>{state.busy}…</i>')
    return ' · '.join(parts)
