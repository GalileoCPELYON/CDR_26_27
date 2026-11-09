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

"""ROS side of the believed table: game/state, game/move_stones, reset when armed."""

from __future__ import annotations

from typing import Any, List, Optional

from galileo_config.field_map import Circle, Rectangle
from galileo_game.table import Element, Table
from galileo_interfaces.action import CalibrateStart
from galileo_interfaces.msg import GameElement, GameState, MatchState
from galileo_interfaces.srv import MoveStones
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ROLES = {'quarry': GameElement.QUARRY, 'tower': GameElement.TOWER, 'wall': GameElement.WALL,
         'grail': GameElement.GRAIL}
TEAMS = ('yellow', 'blue', 'neutral')
# MatchState.side, as CalibrateStart numbers it.
SIDES = {CalibrateStart.Goal.SIDE_YELLOW: 'yellow', CalibrateStart.Goal.SIDE_BLUE: 'blue'}
NUMBERS = ('x', 'y', 'yaw', 'length', 'width', 'radius')


def load_elements(values: Any) -> List[Element]:
    """Build the elements from the parallel arrays of galileo_config.game_parameters."""
    names = list(values('names'))
    # No element would mean no stone to keep off (ADR-041): a missing map.
    if not names:
        raise ValueError('elements.names lists no element')
    columns = {key: list(values(key))
               for key in ('roles', 'teams', 'stones', 'shapes', *NUMBERS)}
    if any(len(column) != len(names) for column in columns.values()):
        raise ValueError('elements.* must all list the same number of elements')
    elements = []
    for index, name in enumerate(names):
        role, kind = columns['roles'][index], columns['shapes'][index]
        if role not in ROLES:
            raise ValueError(f'{name}: unknown role {role!r}')
        team = columns['teams'][index]
        if team not in TEAMS:
            raise ValueError(f'{name}: unknown team {team!r}')
        number = {key: float(columns[key][index]) for key in NUMBERS}
        if kind == 'circle':
            shape: Any = Circle((number['x'], number['y']), number['radius'])
        elif kind == 'rectangle':
            shape = Rectangle((number['x'], number['y']),
                              (number['length'], number['width']), number['yaw'])
        else:
            raise ValueError(f'{name}: unknown shape {kind!r}')
        elements.append(Element(name, role, shape, int(columns['stones'][index]), team))
    return elements


def to_message(element: Element) -> GameElement:
    """Describe one element as game/state publishes it."""
    message = GameElement()
    message.name, message.role, message.stones = element.name, ROLES[element.role], element.stones
    shape = element.shape
    message.x, message.y = shape.center
    if isinstance(shape, Circle):
        message.shape, message.radius = GameElement.CIRCLE, shape.radius
    else:
        message.shape, message.yaw = GameElement.RECTANGLE, shape.yaw
        message.length, message.width = shape.size
    return message


class Game(Node):
    """Sole authority of the believed table (ADR-042)."""

    def __init__(self) -> None:
        super().__init__('game')
        read_only = ParameterDescriptor(read_only=True)
        for key, kind in (('names', Parameter.Type.STRING_ARRAY),
                          ('roles', Parameter.Type.STRING_ARRAY),
                          ('teams', Parameter.Type.STRING_ARRAY),
                          ('shapes', Parameter.Type.STRING_ARRAY),
                          ('stones', Parameter.Type.INTEGER_ARRAY),
                          *((key, Parameter.Type.DOUBLE_ARRAY) for key in NUMBERS)):
            self.declare_parameter(f'elements.{key}', kind, read_only)
        # Whether the operator stands the Graal in the throne room (ADR-060).
        self.declare_parameter('grail_placed', False, read_only)
        self._table = Table(
            load_elements(lambda key: self.get_parameter(f'elements.{key}').value or []),
            bool(self.get_parameter('grail_placed').value))
        self._match: Optional[int] = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state = self.create_publisher(GameState, 'game/state', latched)
        self.create_subscription(MatchState, 'match/state', self._on_match, latched)
        self.create_service(MoveStones, 'game/move_stones', self._on_move)
        self._publish()
        self.get_logger().info(f'Game table ready: {len(self._table.elements)} elements')

    def _on_match(self, message: MatchState) -> None:
        # The Graal stands in the throne room of the colour played (ADR-060).
        changed = self._table.set_side(
            SIDES.get(message.side) if message.state != MatchState.UNKNOWN else None)
        # Armed, nobody touches the table any more: it is as play starts. What
        # sequences did while preparing is forgotten (ADR-042). A new match is
        # prepared on a table set up again: what the last one built is gone,
        # and the start sequence, run again, must not drive around it.
        armed = message.state == MatchState.ARMED and self._match != MatchState.ARMED
        new_match = (message.state == MatchState.PREPARING
                     and self._match == MatchState.FINISHED)
        if armed or new_match:
            self._table.reset()
            changed = True
        if changed:
            self._publish()
        self._match = int(message.state)

    def _on_move(self, request: MoveStones.Request, response: Any) -> Any:
        if self._match == MatchState.FINISHED:
            problem: Optional[str] = 'the match is over'
        elif request.kind == MoveStones.Request.TAKE:
            problem = self._table.take(request.element, int(request.count))
        elif request.kind == MoveStones.Request.PUT:
            problem = self._table.put(request.element, int(request.count))
        else:
            problem = f'unknown kind {request.kind}'
        response.accepted = problem is None
        response.detail = problem or 'recorded'
        response.revision = self._table.revision
        if problem is None:
            self._publish()
        else:
            self.get_logger().warning(f'Stones not recorded: {problem}')
        return response

    def _publish(self) -> None:
        message = GameState()
        message.stamp = self.get_clock().now().to_msg()
        message.revision = self._table.revision
        message.held = self._table.held
        message.elements = [to_message(element) for element in self._table.elements]
        self._state.publish(message)


def main() -> None:
    """Serve the believed table until shutdown."""
    rclpy.init()
    node = Game()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
