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
one that falls, stays where the robot last believed it.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Dict, Optional, Sequence, Tuple, Union

from galileo_config.field_map import Circle, Rectangle

# Where stones may be taken from, and where they may be put.
TAKEN_FROM = frozenset({'quarry'})
PUT_ON = frozenset({'tower', 'wall'})


@dataclass(frozen=True)
class Element:
    """An element of game_map that can hold stones, and how many it holds."""

    name: str
    role: str
    shape: Union[Rectangle, Circle]
    stones: int


class Table:
    """Counts stones on every element and in the robot's hands."""

    def __init__(self, elements: Sequence[Element]) -> None:
        names = [element.name for element in elements]
        if len(set(names)) != len(names):
            raise ValueError('element names must be unique')
        if any(element.stones < 0 for element in elements):
            raise ValueError('an element cannot hold a negative number of stones')
        self._initial: Tuple[Element, ...] = tuple(elements)
        self._elements: Dict[str, Element] = {}
        self.held = 0
        self.revision = 0
        self.reset()

    @property
    def elements(self) -> Tuple[Element, ...]:
        """Return every element, in the order of the map."""
        return tuple(self._elements.values())

    def reset(self) -> None:
        """Set the table as play starts: nothing taken, nothing built, nothing held."""
        self._elements = {element.name: element for element in self._initial}
        self.held = 0
        self.revision += 1

    def take(self, name: str, count: int) -> Optional[str]:
        """Record stones taken from an element; return why not, or None."""
        problem = self._check(name, count, TAKEN_FROM, 'taken from')
        if problem is None and self._elements[name].stones < count:
            problem = f'{name} holds {self._elements[name].stones} stone(s), not {count}'
        if problem is None:
            self._move(name, -count)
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

    def _move(self, name: str, count: int) -> None:
        element = self._elements[name]
        self._elements[name] = replace(element, stones=element.stones + count)
        self.held -= count
        self.revision += 1
