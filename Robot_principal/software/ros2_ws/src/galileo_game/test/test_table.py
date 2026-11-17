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

"""The believed table: counts move only by declared actions, and reset when armed."""

from typing import Any

from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import Circle
from galileo_game import Element, Table
from galileo_game.game_node import load_elements, to_message
from galileo_interfaces.msg import GameElement
import pytest


def _table() -> Table:
    values = load_project_config(*installed_config_paths()).game_parameters()
    return Table(load_elements(lambda key: values[f'elements.{key}']))


def _stones(table: Table, name: str) -> int:
    return next(element.stones for element in table.elements if element.name == name)


def test_play_starts_with_full_quarries_and_nothing_built() -> None:
    table = _table()
    roles = [element.role for element in table.elements]
    assert roles.count('quarry') == 10 and roles.count('tower') == 8
    assert roles.count('wall') == 10
    assert all(element.stones == (3 if element.role == 'quarry' else 0)
               for element in table.elements)
    assert table.held == 0


def test_a_stone_moves_from_a_quarry_through_the_hands_to_a_tower() -> None:
    table = _table()
    before = table.revision
    assert table.take('quarry_center_south', 1) is None
    assert (_stones(table, 'quarry_center_south'), table.held) == (2, 1)
    assert table.put('yellow_tower_south_front', 1) is None
    assert (_stones(table, 'yellow_tower_south_front'), table.held) == (1, 0)
    assert table.revision == before + 2


@pytest.mark.parametrize('move,problem', [
    (lambda t: t.take('quarry_center_south', 4), 'holds 3'),
    (lambda t: t.put('yellow_tower_south', 1), 'holds 0'),
    (lambda t: t.take('yellow_tower_south', 1), 'not taken from a tower'),
    (lambda t: t.put('quarry_center_south', 1), 'not put on a quarry'),
    (lambda t: t.take('yellow_start', 1), 'no element'),
    (lambda t: t.take('quarry_center_south', 0), 'positive'),
])
def test_an_impossible_move_changes_nothing(move: Any, problem: str) -> None:
    table = _table()
    before = (table.revision, table.held, table.elements)
    assert problem in move(table)
    assert (table.revision, table.held, table.elements) == before


def test_only_the_graal_of_the_colour_played_stands_and_it_is_never_held() -> None:
    values = load_project_config(*installed_config_paths()).game_parameters()
    table = Table(load_elements(lambda key: values[f'elements.{key}']), grail_placed=True)
    # No colour chosen yet: neither Graal is believed in its throne room.
    assert _stones(table, 'yellow_grail') == 0 == _stones(table, 'blue_grail')
    revision = table.revision
    assert table.set_side('blue')
    assert (_stones(table, 'yellow_grail'), _stones(table, 'blue_grail')) == (0, 1)
    assert table.revision == revision + 1 and not table.set_side('blue')
    assert 'holds 0' in str(table.take('yellow_grail', 1))
    # Onto the roof, not into the hands; armed again, it stands once more.
    assert table.take('blue_grail', 1) is None
    assert (_stones(table, 'blue_grail'), table.held) == (0, 0)
    table.reset()
    assert _stones(table, 'blue_grail') == 1


def test_a_graal_the_operator_did_not_place_never_stands() -> None:
    table = _table()
    table.set_side('yellow')
    assert _stones(table, 'yellow_grail') == 0
    assert 'holds 0' in str(table.take('yellow_grail', 1))


def test_reset_forgets_every_move_and_counts_as_a_change() -> None:
    table = _table()
    table.take('quarry_south_outer', 3)
    revision = table.revision
    table.reset()
    assert _stones(table, 'quarry_south_outer') == 3 and table.held == 0
    assert table.revision == revision + 1


def test_messages_carry_the_map_shapes() -> None:
    tower = to_message(Element('yellow_tower_south', 'tower', Circle((0.5, 0.4), 0.1), 1))
    assert (tower.shape, tower.role, tower.stones) == (GameElement.CIRCLE, GameElement.TOWER, 1)
    assert (tower.x, tower.y, tower.radius) == (0.5, 0.4, 0.1)
    quarry = next(to_message(e) for e in _table().elements if e.name == 'quarry_center_south')
    assert quarry.shape == GameElement.RECTANGLE
    assert (quarry.length, quarry.width) == pytest.approx((0.32, 0.11))


def test_inconsistent_elements_are_refused() -> None:
    with pytest.raises(ValueError, match='unique'):
        Table([Element('a', 'tower', Circle((1, 1), 0.1), 0)] * 2)
    with pytest.raises(ValueError, match='same number'):
        load_elements(lambda key: ['a', 'b'] if key == 'names' else [])
    with pytest.raises(ValueError, match='no element'):
        load_elements(lambda key: [])
