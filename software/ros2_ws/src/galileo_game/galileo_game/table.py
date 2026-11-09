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

"""
The table the robot believes: stones per element, and in its own hands.

Pure model of galileo_game. Nothing here is measured: counts change only when
the strategy declares an action done (ADR-042). A stone an opponent takes, or
one that falls, stays where the robot last believed it. The Graal counts as
one piece on its pallet, believed standing only once the operator has placed
it, for the colour played, and taken onto the roof, not into the hands
(ADR-060).
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Dict, Optional, Sequence, Tuple, Union

from galileo_config.field_map import Circle, Rectangle

# Where stones may be taken from, and where they may be put.
GRAIL = 'grail'
TAKEN_FROM = frozenset({'quarry', GRAIL})
PUT_ON = frozenset({'tower', 'wall'})


@dataclass(frozen=True)
class Element:
    """An element of game_map that can hold stones, and how many it holds."""

    name: str
    role: str
    shape: Union[Rectangle, Circle]
    stones: int
    # yellow, blue or neutral: a Graal stands only for its own colour.
    team: str = 'neutral'


class Table:
    """Counts stones on every element and in the robot's hands."""

    def __init__(self, elements: Sequence[Element], grail_placed: bool = False) -> None:
        names = [element.name for element in elements]
        if len(set(names)) != len(names):
            raise ValueError('element names must be unique')
        if any(element.stones < 0 for element in elements):
            raise ValueError('an element cannot hold a negative number of stones')
        self._initial: Tuple[Element, ...] = tuple(elements)
        self._elements: Dict[str, Element] = {}
        self._side: Optional[str] = None
        # Placed by the operator after the start sequence, which drives where
        # it stands; a match may be played without it.
        self._grail_placed = grail_placed
        self.held = 0
        self.revision = 0
        self.reset()

    @property
    def elements(self) -> Tuple[Element, ...]:
        """Return every element, in the order of the map."""
        return tuple(self._elements.values())

    def reset(self) -> None:
        """Set the table as play starts: nothing taken, nothing built, nothing held."""
        self._elements = {element.name: self._standing(element) for element in self._initial}
        self.held = 0
        self.revision += 1

    def set_side(self, side: Optional[str]) -> bool:
        """
        Stand the Graal of the colour played, none before one is chosen.

        Return whether the table changed. Each team brings its own Graal: the
        opponent's size and place are unknown, so it is never believed there.
        """
        if side == self._side:
            return False
        self._side = side
        changed = False
        for initial in self._initial:
            if initial.role == GRAIL:
                standing = self._standing(initial)
                changed |= self._elements[initial.name] != standing
                self._elements[initial.name] = standing
        if changed:
            self.revision += 1
        return changed

    def _standing(self, element: Element) -> Element:
        if element.role != GRAIL or self._grail_placed and element.team == self._side:
            return element
        return replace(element, stones=0)

    def take(self, name: str, count: int) -> Optional[str]:
        """Record stones taken from an element; return why not, or None."""
        problem = self._check(name, count, TAKEN_FROM, 'taken from')
        if problem is None and self._elements[name].stones < count:
            problem = f'{name} holds {self._elements[name].stones} stone(s), not {count}'
        if problem is None:
            # The Graal goes onto the roof, not into the hands.
            self._move(name, -count, held=self._elements[name].role != GRAIL)
        return problem

    def put(self, name: str, count: int) -> Optional[str]:
        """Record stones put on an element; return why not, or None."""
        problem = self._check(name, count, PUT_ON, 'put on')
        if problem is None and self.held < count:
            problem = f'the robot holds {self.held} stone(s), not {count}'
        if problem is None:
            self._move(name, count)
        return problem

    def _check(self, name: str, count: int, roles: frozenset, verb: str) -> Optional[str]:
        if count <= 0:
            return 'the count must be positive'
        element = self._elements.get(name)
        if element is None:
            return f'no element {name!r} can hold stones'
        if element.role not in roles:
            return f'stones are not {verb} a {element.role}'
        return None

    def _move(self, name: str, count: int, held: bool = True) -> None:
        element = self._elements[name]
        self._elements[name] = replace(element, stones=element.stones + count)
        if held:
            self.held -= count
        self.revision += 1
