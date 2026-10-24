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
Gazebo acceptance of the castle theme (ADR-059): three towers, a door, a match.

The sequences of the theme are played alone, while preparing, as the screen
would play them, and judged on Gazebo's truth, the poses of the stones and of
the head, never on the believed table. One launch each:

- towers: a stack of the north outer quarry is set down on the front wall
  zone, made into three stones standing side by side, and each is set down as
  a tower, in three different tower zones;
- door: a stack of the south outer quarry is made into two posts and a lintel,
  and the door built from them, whole, in the front wall zone;
- match: the match tree of the theme plays a whole match, on the cord; it ends
  by the clock with the robot stopped inside the throne room (E.3), and the
  castle points of the rules (E.1) are counted on the truth and written to
  the output of the test.

Rolling a stone upright is the one move that raises it past the rules'
height: a stone may do so inside the castle limits (courtyard, wall and tower
zones), the head and the plate never. The roll is made there; outside them,
every stone and the head are checked against the limit on every pose Gazebo
publishes.
"""

import math
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Tuple
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import contains
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import NavigateTo, NavigateTranslate, RunSequence
from galileo_interfaces.msg import GameElement, GameState, MatchState
from galileo_interfaces.srv import SimSetStartCord
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import gazebo_poses, SimulationProbe, true_pose  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from test_head import PoseRecorder, Stone  # noqa: E402

# A stone "stands" with its long axis this close to the vertical, or lies.
ATTITUDE_DEGREES = 5.0
# A stone on the table, to the millimetres the physics resolves.
TABLE = (-0.006, 0.012)
# A lintel set on posts of 320 mm: its bottom, within what the posts and the
# contact resolve.
LINTEL = (0.315, 0.335)
# What each scenario plays, from which quarry: sequence and place, in order.
SCENARIOS: Dict[str, Tuple[str, List[Tuple[str, str]]]] = {
    'towers': ('quarry_north_outer', [
        ('TakeStack', 'quarry_north_outer'), ('SetStackDown', 'castle_kit'), ('TowerKit', ''),
        ('PutHeadTower', 'tower_north_front'), ('PutRightTower', 'tower_south_front_right'),
        ('PutLeftTower', 'tower_north_left'),
    ]),
    'door': ('quarry_south_outer', [
        ('TakeStack', 'quarry_south_outer'), ('SetStackDown', 'castle_kit'), ('DoorKit', ''),
        ('BuildDoor', 'wall_front'),
    ]),
}


@launch_testing.parametrize('scenario', [*SCENARIOS, 'match'])
def generate_test_description(scenario: str) -> LaunchDescription:
    """Launch the supported entry point with the castle theme, robot at its start."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'castle',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _play(probe: SimulationProbe, client: ActionClient, name: str, place: str) -> Any:
    goal = RunSequence.Goal()
    goal.sequence = name
    if place:
        goal.parameters, goal.places = ['place'], [place]
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted
    return wait_goal(probe, handle.get_result_async(), timeout=120.0).result


def _inside(zone: Any, x: float, y: float) -> bool:
    return contains(zone.shape, (x, y))


class Watch:
    """What Gazebo's poses say, once every pose of a scenario is recorded."""

    def __init__(self, recording: PoseRecorder, names: Dict[str, int], config: Any) -> None:
        self.frames = list(recording.frames())
        self.names = names
        self.config = config
        gripper = config.robot.gripper
        self.head_top = gripper.head.top_above_cups
        self.limit = config.robot.rules['max_height']
        castle = [zone for zone in config.field.game_map.zones
                  if zone.role in ('courtyard', 'wall', 'tower')]
        self.castle = castle

    def in_castle(self, x: float, y: float) -> bool:
        return any(_inside(zone, x, y) for zone in self.castle)

    def check_heights(self, half: Tuple[float, float, float]) -> Dict[str, float]:
        """Return the highest each stone went, once nothing passed the limit unlawfully."""
        highest = dict.fromkeys(self.names, 0.0)
        head_highest = 0.0
        for frame in self.frames:
            if 'head' in frame:
                head_highest = max(head_highest, frame['head'][0][2] + self.head_top)
            for name in self.names:
                if name not in frame:
                    continue
                stone = Stone(frame[name], half)
                highest[name] = max(highest[name], stone.top)
                assert stone.top <= self.limit or self.in_castle(stone.x, stone.y), (
                    f'{name} reached {stone.top:.3f} m outside the castle limits: {stone}')
        assert head_highest <= self.limit + 0.001, (
            f'the head reached {head_highest:.3f} m, over {self.limit} m')
        highest['head'] = head_highest
        return highest


def _standing(stone: Stone, label: str) -> None:
    assert stone.tilt <= ATTITUDE_DEGREES, f'{label} not standing: {stone}'
    assert TABLE[0] <= stone.bottom <= TABLE[1], f'{label} not on the table: {stone}'


def _judge_towers(stones: Dict[str, Stone], believed: GameState, config: Any) -> None:
    towers = [zone for zone in config.field.game_map.zones if zone.role == 'tower']
    taken = set()
    for name, stone in stones.items():
        _standing(stone, name)
        zone = next((zone for zone in towers if _inside(zone, stone.x, stone.y)), None)
        assert zone is not None, f'{name} is in no tower zone: {stone}'
        taken.add(zone.name)
    assert len(taken) == 3, f'three towers wanted, in {sorted(taken)}'
    # The robot believes what it declared: a stone on each of three towers.
    built = sorted(element.name for element in believed.elements
                   if element.role == GameElement.TOWER and element.stones == 1)
    assert built == sorted(taken), (built, taken)
    assert believed.held == 0, believed.held


def _judge_door(stones: Dict[str, Stone], believed: GameState, config: Any) -> None:
    zone = config.field.game_map.element('wall_front', 'yellow')
    assert zone is not None
    for name, stone in stones.items():
        assert _inside(zone, stone.x, stone.y), f'{name} is not in the front wall zone: {stone}'
    posts = sorted((s for s in stones.values() if s.tilt <= ATTITUDE_DEGREES),
                   key=lambda s: s.y)
    lintels = [s for s in stones.values() if abs(s.tilt - 90.0) <= ATTITUDE_DEGREES]
    assert len(posts) == 2 and len(lintels) == 1, f'two posts and a lintel wanted: {stones}'
    for post in posts:
        _standing(post, 'a post')
    lintel = lintels[0]
    assert LINTEL[0] <= lintel.bottom <= LINTEL[1], f'the lintel is not on the posts: {lintel}'
    # Resting on both: its length spans the gap between them.
    assert posts[0].y < lintel.y < posts[1].y, f'the lintel is not between the posts: {stones}'
    wall = next(element for element in believed.elements if element.name == zone.name)
    assert wall.stones == 3 and believed.held == 0, (wall.stones, believed.held)


LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _latest(probe: SimulationProbe, kind: Any, topic: str) -> List[Any]:
    messages: List[Any] = []
    probe.create_subscription(kind, topic, messages.append, LATCHED)
    return messages


def _await_robot(
    probe: SimulationProbe, match: List[MatchState], believed: List[GameState],
) -> None:
    """Wait for a robot that may move, whose match could be armed, and its table."""
    sequences = ActionClient(probe, RunSequence, 'strategy/run_sequence')
    assert sequences.wait_for_server(timeout_sec=40.0)
    for kind, name in ((NavigateTo, 'navigation/navigate_to'),
                       (NavigateTranslate, 'navigation/translate')):
        assert ActionClient(probe, kind, name).wait_for_server(timeout_sec=30.0), name
    probe.wait_for(
        lambda: probe.status is not None and probe.status.motion_permitted
        and probe.true_pose is not None and bool(believed) and bool(match)
        and match[-1].state == MatchState.PREPARING and not match[-1].arm_blockers,
        40.0, 'a robot that may move')


def _call(probe: SimulationProbe, kind: Any, name: str, request: Any) -> Any:
    client = probe.create_client(kind, name)
    assert client.wait_for_service(timeout_sec=10.0), name
    return wait_goal(probe, client.call_async(request), timeout=5.0)


def _lying(stone: Stone) -> bool:
    return abs(stone.tilt - 90.0) <= ATTITUDE_DEGREES


def castle_points(stones: Dict[str, Stone], config: Any) -> Dict[str, int]:
    """
    Count, from Gazebo's poses, what the rules (E.1) pay in the zones of the yellow castle.

    A stone is in a zone when its centre is; a stone in a construction zone
    is worth 1, a tower (5) is one standing stone, a wall (5) three lying
    stones stacked, a door (20) two standing posts and a stone lying on both.
    """
    points: Dict[str, int] = {}
    for zone in config.field.game_map.zones:
        if zone.team != 'yellow' or zone.role not in ('wall', 'tower'):
            continue
        inside = [stone for stone in stones.values() if _inside(zone, stone.x, stone.y)]
        if not inside:
            continue
        score = len(inside)
        posts = [stone for stone in inside if stone.tilt <= ATTITUDE_DEGREES]
        lying = sorted((stone for stone in inside if _lying(stone)), key=lambda s: s.bottom)
        if zone.role == 'tower' and posts:
            score += 5
        elif zone.role == 'wall' and len(posts) == 2 and len(lying) == 1 \
                and LINTEL[0] <= lying[0].bottom <= LINTEL[1]:
            score += 20
        elif zone.role == 'wall' and len(lying) == 3 and all(
                abs(stone.bottom - level * 0.11) <= 0.02 for level, stone in enumerate(lying)):
            score += 5
        points[zone.name] = score
    return points


def run_castle(scenario: str) -> None:
    config = load_project_config(*installed_config_paths())
    field = config.field
    group, plan = SCENARIOS[scenario]
    objects = [stone for stone in field.game_map.initial_objects if stone.group == group]
    assert len(objects) == 3
    size = objects[0].size
    half = (size[0] / 2.0, size[1] / 2.0, size[2] / 2.0)
    names = {stone.name: stone.level for stone in objects}
    rclpy.init()
    probe = SimulationProbe(field.start_pose('yellow'))
    match = _latest(probe, MatchState, 'match/state')
    believed = _latest(probe, GameState, 'game/state')
    try:
        sequences = ActionClient(probe, RunSequence, 'strategy/run_sequence')
        _await_robot(probe, match, believed)
        durations = []
        with PoseRecorder(half) as recording:
            for name, place in plan:
                started = time.monotonic()
                result = _play(probe, sequences, name, place)
                durations.append((name, time.monotonic() - started))
                if result.code != RunSequence.Result.SUCCEEDED:
                    here = probe.true_pose
                    print(f'FAILED {name}: robot at {here.x:.3f} {here.y:.3f} '
                          f'{math.degrees(here.theta):.1f}')
                    for link, pose in gazebo_poses(['lift', 'head']).items():
                        print(f'  {link} {pose[0]}')
                    for stone_name, pose in gazebo_poses(list(names)).items():
                        print(f'  {stone_name} {Stone(pose, half)}')
                assert result.code == RunSequence.Result.SUCCEEDED, (
                    f'{name}({place}) ended {result.code}: {result.detail}')
                # The base at rest before the next sequence asks for it.
                probe.wait_for(lambda: probe.true_speed < 0.01, 5.0, 'the robot at rest')
                time.sleep(0.3)
                here = probe.true_pose
                print(f'{name}: robot at {here.x:.3f} {here.y:.3f} '
                      f'{math.degrees(here.theta):.1f} deg')
            time.sleep(2.0)
        total = sum(seconds for _, seconds in durations)
        print(f'{scenario}: ' + ', '.join(f'{name} {seconds:.1f} s' for name, seconds in durations)
              + f', {total:.1f} s in all')
        watch = Watch(recording, names, config)
        highest = watch.check_heights(half)
        print(f'{scenario}: highest points ' + ', '.join(
            f'{name.rsplit("_", 1)[-1]} {top:.3f} m' for name, top in highest.items()))
        truth = gazebo_poses(list(names))
        stones = {name: Stone(pose, half) for name, pose in truth.items()}
        # The latest the table has said, after a moment for the last record.
        time.sleep(0.5)
        if scenario == 'towers':
            _judge_towers(stones, believed[-1], config)
        else:
            _judge_door(stones, believed[-1], config)
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_match() -> None:
    config = load_project_config(*installed_config_paths())
    field = config.field
    objects = field.game_map.initial_objects
    assert len({stone.size for stone in objects}) == 1
    size = objects[0].size
    half = (size[0] / 2.0, size[1] / 2.0, size[2] / 2.0)
    names = {stone.name: stone.level for stone in objects}
    zone = field.start_zone('yellow')
    rclpy.init()
    probe = SimulationProbe(field.start_pose('yellow'))
    match = _latest(probe, MatchState, 'match/state')
    believed = _latest(probe, GameState, 'game/state')
    try:
        _await_robot(probe, match, believed)
        assert _call(probe, Trigger, 'match/arm', Trigger.Request()).success
        probe.wait_for(lambda: match[-1].state == MatchState.ARMED, 2.0, 'armed')
        with PoseRecorder(half) as recording:
            pull = SimSetStartCord.Request()
            pull.inserted = False
            assert _call(probe, SimSetStartCord, 'sim/start_cord', pull).accepted
            probe.wait_for(lambda: match[-1].state == MatchState.RUNNING, 2.0, 'the start')
            started = time.monotonic()
            probe.wait_for(lambda: match[-1].state == MatchState.FINISHED,
                           4.0 * float(match[-1].duration), 'the end of the match')
            elapsed = time.monotonic() - started
            time.sleep(1.0)
        assert match[-1].end_reason == MatchState.END_TIMEOUT
        reached = true_pose(probe)
        highest = Watch(recording, names, config).check_heights(half)
        stones = {name: Stone(pose, half) for name, pose in gazebo_poses(list(names)).items()}
        points = castle_points(stones, config)
        outside = [corner for corner in config.robot.footprint_corners(reached)
                   if not zone.contains(*corner)]
        print(f'match: {elapsed:.1f} s from the cord to the end; robot ended at '
              f'{reached.x:.3f} {reached.y:.3f} {math.degrees(reached.theta):.1f} deg')
        head = highest.pop('head')
        print(f'match: highest points, stones {max(highest.values()):.3f} m, head {head:.3f} m')
        print(f'match: castle points on the truth {sum(points.values())}: {points}'
              f' ({"returned" if not outside else "not returned"} to the throne room)')
        built = {element.name: element.stones for element in believed[-1].elements
                 if element.role in (GameElement.WALL, GameElement.TOWER) and element.stones}
        print(f'match: the believed table, built {built}, held {believed[-1].held}')
        # Rules E.3: stopped entirely inside the throne room, judged on truth.
        assert not outside, f'footprint leaves the throne room at {outside} ({reached})'
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestCastle(unittest.TestCase):
    """Make three towers, then a door, from the stacks of two quarries, then play a match."""

    def test_the_castle_is_built(self, scenario: str) -> None:
        if scenario == 'match':
            run_match()
        else:
            run_castle(scenario)
