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

"""Which page the operator screen shows, and the way back: no Qt here."""

from __future__ import annotations

from enum import Enum
from typing import List


class Page(Enum):
    """Pages of the operator screen, with their title."""

    HOME = 'Accueil'
    PREPARATION = 'Préparation'
    STRATEGY = 'Stratégie'
    MAP = 'Carte'
    # Forced once armed: nothing else is reachable until the next match.
    MATCH = 'Match'


class Navigator:
    """
    Page history of the screen.

    Opening a page pushes it, back pops it, home clears the history. Once the
    match is armed the screen is locked on the match page (rules H.1: nobody
    touches the robot any more); unlocking starts again from home.
    """

    def __init__(self) -> None:
        self._history: List[Page] = [Page.HOME]
        self._locked = False

    @property
    def current(self) -> Page:
        return Page.MATCH if self._locked else self._history[-1]

    @property
    def locked(self) -> bool:
        return self._locked

    @property
    def can_go_back(self) -> bool:
        return not self._locked and len(self._history) > 1

    @property
    def can_go_home(self) -> bool:
        return not self._locked and self.current is not Page.HOME

    def go_to(self, page: Page) -> None:
        """Show ``page``; the match page is only ever shown by the lock."""
        if self._locked or page is Page.MATCH or page is self.current:
            return
        if page is Page.HOME:
            self.home()
            return
        self._history.append(page)

    def back(self) -> None:
        if self.can_go_back:
            self._history.pop()

    def home(self) -> None:
        if not self._locked:
            self._history = [Page.HOME]

    def set_locked(self, locked: bool) -> None:
        """Follow the match: locked from armed until a new match is prepared."""
        if self._locked and not locked:
            self._history = [Page.HOME]
        self._locked = locked
