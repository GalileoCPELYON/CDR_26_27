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

"""A blind or lost robot does not drive; what is off the table is not an obstacle."""

import math
import time
from types import SimpleNamespace
from typing import Any, List, Tuple

from galileo_config.geometry import Pose
from galileo_interfaces.msg import LoadState, LocalizationState
from galileo_perception.guard import Body, Guard
from galileo_perception.perception_node import Perception
from geometry_msgs.msg import Point32
from sensor_msgs.msg import LaserScan

BODY = Body(front=0.125, rear=0.125, half_width=0.11, radius=0.17)
GUARD = Guard(
    base_distance=0.10, reaction_time=0.30, deceleration=1.5, lateral_margin=0.05,
    moving_speed=0.02, turning_speed=0.2, turning_margin=0.03,
)


def _node(**state: Any) -> Any:
    now = time.monotonic()
    node: Any = SimpleNamespace(
        _odom=(Pose(1.0, 1.0, 0.0), 0.0, 0.0), _odom_received=now, _odom_max_age=0.25,
        _points=[], _scan_received=now, _scan_max_age=0.35, _allowed=None,
        _body=BODY, _guard=GUARD, _nominal_guard=GUARD, _mount=Pose(0.0, 0.0, 0.0),
        _length=3.0, _width=2.0, _margin=0.03, _max_bound=0.10, _gap=0.10,
        _localization=None,
    )
    for name, value in state.items():
        setattr(node, name, value)
    return node


def test_without_a_fresh_scan_or_odometry_the_robot_does_not_drive() -> None:
    assert 'blind' in Perception._hazard(_node(_scan_received=-math.inf))
    assert 'odometry' in Perception._hazard(_node(_odom=None))
    assert Perception._hazard(_node()) == ''


def test_a_withheld_robot_is_granted_again_only_once_at_rest() -> None:
    rolling = _node(_allowed=False, _odom=(Pose(1.0, 1.0, 0.0), 0.3, 0.0))
    assert Perception._hazard(rolling) == 'still stopping'
    assert Perception._hazard(_node(_allowed=False)) == ''


def test_points_stay_where_they_are_while_the_robot_moves() -> None:
    # Seen 0.6 m ahead from x = 1.0; the robot has since driven 0.3 m on.
    node = _node(_points=[(1.6, 1.0)], _odom=(Pose(1.3, 1.0, 0.0), 0.4, 0.0))
    assert 'ahead' in Perception._hazard(node)


def _scan_through(node: Any, bound: float, ranges: List[float]) -> Tuple[bool, List]:
    published: List[Tuple[bool, List]] = []
    node._publish = lambda _stamp, filtered, table: published.append((filtered, table))
    node._evaluate = lambda: None
    node._localization = LocalizationState(
        valid=True, error_bound_x=bound, error_bound_y=bound,
    )
    scan = LaserScan(
        angle_min=0.0, angle_increment=math.pi / 2.0, range_min=0.05, range_max=12.0,
        ranges=ranges,
    )
    Perception._on_scan(node, scan)
    return published[0]


def test_a_known_pose_leaves_the_public_beyond_the_border_out() -> None:
    # From (1, 1): ahead on the table, and 1.5 m to the left, past the edge.
    node = _node()
    filtered, table = _scan_through(node, 0.02, [0.5, 1.5, math.inf, math.inf])
    assert filtered
    assert len(table) == 1 and table[0][0] == 1.5
    assert len(node._points) == 1


def test_an_uncertain_pose_keeps_everything_it_sees() -> None:
    node = _node()
    filtered, table = _scan_through(node, 0.5, [0.5, 1.5, math.inf, math.inf])
    assert not filtered
    assert len(table) == 2 and len(node._points) == 2


def _load(front: float, deceleration: float) -> LoadState:
    message = LoadState(state=LoadState.CARRYING)
    message.footprint.points = [
        Point32(x=x, y=y) for x, y in ((front, 0.16), (-0.125, 0.15), (-0.125, -0.15),
                                       (front, -0.16))]
    message.limits.linear_speed, message.limits.angular_speed = 0.2, 1.0
    message.limits.linear_acceleration, message.limits.angular_acceleration = deceleration, 2.0
    return message


def test_nothing_is_granted_before_the_robot_knows_what_it_occupies() -> None:
    assert 'robot/load' in Perception._hazard(_node(_body=None))


def test_a_held_stack_stops_the_robot_further_from_an_opponent() -> None:
    """ADR-047: the stack is the front, and the drive brakes gently with it."""
    node = _node(_evaluate=lambda: None)
    # An opponent 0.40 m ahead of the wheel axis, the robot at 0.2 m/s.
    node._points, node._odom = [(1.40, 1.0)], (Pose(1.0, 1.0, 0.0), 0.2, 0.0)
    assert Perception._hazard(node) == ''
    Perception._on_load(node, _load(0.245, 0.4))
    assert node._body.front == 0.245 and node._body.half_width == 0.16
    assert node._guard.deceleration == 0.4
    assert 'ahead' in Perception._hazard(node)
    # An unset load is never read as a body.
    Perception._on_load(node, LoadState())
    assert node._body.front == 0.245
