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

"""Which page the operator screen shows, and in which order: no Qt here."""

from __future__ import annotations

from enum import Enum
from typing import Dict, Optional, Tuple


class Page(Enum):
    """Pages of the operator screen, with their title."""

    COLOUR = 'Couleur'
    STRATEGY = 'Stratégie'
    CALIBRATION = 'Recalage'
    # Also forced once armed: nothing else is reachable until the next match.
    MATCH = 'Match'
    # Tools, not steps: used whenever useful, reached through the tools page.
    TOOLS = 'Outils'
    MAP = 'Carte'
    SEQUENCES = 'Séquences'
    ACTUATORS = 'Actionneurs'


# The preparation, in the order it is done. The calibration comes last before
# arming because any motion afterwards widens the envelope again (ADR-028).
STEPS: Tuple[Page, ...] = (Page.COLOUR, Page.STRATEGY, Page.CALIBRATION, Page.MATCH)
TOOLS: Tuple[Page, ...] = (Page.MAP, Page.SEQUENCES, Page.ACTUATORS)

# What each page is for, in the operator's words, under its title.
PURPOSE: Dict[Page, str] = {
    Page.COLOUR: 'Le côté de la table où l’on joue. Tout le reste s’adapte par symétrie.',
    Page.STRATEGY: 'Ce que le robot fera pendant le match. Le tracé montre son parcours.',
    Page.CALIBRATION: 'Le robot touche les murs de son coin pour savoir où il est. '
                      'À faire juste avant d’armer : tout déplacement l’annule.',
    Page.MATCH: 'Armer fige le robot ; le match part quand on tire la tirette.',
    Page.TOOLS: 'Pour regarder, mettre au point et régler, à tout moment de la préparation.',
    Page.MAP: 'Où le robot croit être, avec sa marge d’erreur et ce que voit le LiDAR.',
    Page.SEQUENCES: 'Jouer une séquence seule pour la mettre au point. Le robot bouge : '
                    'refaire le recalage ensuite.',
    Page.ACTUATORS: 'Bouger un actionneur pour trouver ses positions, puis les recopier '
                    'dans robot.yaml.',
}


def section(page: Page) -> Page:
    """Return the entry of the side rail ``page`` belongs to: itself or the tools."""
    return Page.TOOLS if page in TOOLS else page


def next_step(page: Page) -> Optional[Page]:
    """Return the step after ``page``, None after the last one or for a tool."""
    if page not in STEPS:
        return None
    index = STEPS.index(page) + 1
    return STEPS[index] if index < len(STEPS) else None


class Navigator:
    """
    Page on screen.

    Every step, and the tools page, is one touch away in the side rail; a tool
    leads back to the tools page. There is no other history to walk back.
    Once the match is armed the screen is locked on the match page (rules
    H.1: nobody touches the robot any more); unlocking starts the
    preparation again from its first step.
    """

    def __init__(self) -> None:
        self._page = STEPS[0]
        self._locked = False

    @property
    def current(self) -> Page:
        return Page.MATCH if self._locked else self._page

    @property
    def locked(self) -> bool:
        return self._locked

    def go_to(self, page: Page) -> None:
        """Show ``page``, unless the match holds the screen."""
        if not self._locked:
            self._page = page

    def set_locked(self, locked: bool) -> None:
        """Follow the match: locked from armed until a new match is prepared."""
        if self._locked and not locked:
            self._page = STEPS[0]
        self._locked = locked
