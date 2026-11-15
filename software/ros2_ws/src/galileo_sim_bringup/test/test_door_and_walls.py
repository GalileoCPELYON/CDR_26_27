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


"""Gazebo acceptance of the door_and_walls theme: the door stand-in, three walls, then home."""

import os
from pathlib import Path
import sys
from typing import List, Optional
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import Rectangle
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.msg import MatchState
from galileo_interfaces.srv import SelectStrategy, SimSetStartCord
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import (  # noqa: E402
    gazebo_positions, home_actuators, SimulationProbe, true_pose, within,
)
from std_srvs.srv import Trigger  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
THEME = 'door_and_walls'
# The door, built from one quarry's stack on its zone (BuildDoor, ADR-076).
DOOR = ('quarry_north_outer', 'wall_front')
# Each wall: the quarry its stack comes from, the zone it is laid on; two
# walls fit the match after the door.
WALLS = (('quarry_south_inner', 'wall_south'), ('quarry_center_north', 'wall_north'))
# Centre heights of a stone standing, and of a lintel lying on two of them;
# how far a lintel reaches either side of its middle, and a pillar.
STANDING_Z = 0.16
LINTEL_Z = 0.32 + 0.055
LINTEL_HALF = 0.16
PILLAR_HALF = 0.055
# The wall the tree lays last, only while time remains: after the door it
# does not fit, and its stack must then stay in its quarry.
OPTIONAL = ('quarry_south_outer', 'wall_south_diagonal')


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the door_and_walls theme."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': THEME,
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _call(probe: SimulationProbe, client: object, request: object) -> object:
    assert client.wait_for_service(timeout_sec=10.0), client.srv_name  # type: ignore[attr-defined]
    return wait_goal(probe, client.call_async(request), timeout=5.0)  # type: ignore[attr-defined]


def _stack(field: object, quarry: str) -> List[object]:
    """Return the stones of a quarry's stack, bottom first."""
    stones = [stone for stone in field.game_map.initial_objects  # type: ignore[attr-defined]
              if stone.group == quarry]
    return sorted(stones, key=lambda stone: stone.level)


def run_door_and_walls() -> None:
    config = load_project_config(*installed_config_paths())
    field = config.field
    rclpy.init()
    probe = SimulationProbe(field.start_pose('yellow'))
    match: List[Optional[MatchState]] = [None]
    probe.create_subscription(
        MatchState, 'match/state', lambda message: match.__setitem__(0, message), LATCHED)

    def state() -> int:
        return match[0].state if match[0] is not None else MatchState.UNKNOWN

    try:
        # The lift homed, as the screen does before a match (ADR-069).
        home_actuators(probe, config)
        probe.wait_for(
            lambda: state() == MatchState.PREPARING and not match[0].arm_blockers
            and probe.true_pose is not None,
            40.0, 'an armable match')
        choice = SelectStrategy.Request()
        choice.theme = THEME
        assert _call(probe, probe.create_client(SelectStrategy, 'strategy/select'),
                     choice).accepted  # type: ignore[attr-defined]
        assert _call(probe, probe.create_client(Trigger, 'match/arm'),
                     Trigger.Request()).success  # type: ignore[attr-defined]
        probe.wait_for(lambda: state() == MatchState.ARMED, 2.0, 'armed')
        pull = SimSetStartCord.Request()
        pull.inserted = False
        assert _call(probe, probe.create_client(SimSetStartCord, 'sim/start_cord'),
                     pull).accepted  # type: ignore[attr-defined]
        probe.wait_for(lambda: state() == MatchState.RUNNING, 2.0, 'the start')
        probe.wait_for(lambda: state() == MatchState.FINISHED,
                       4.0 * float(match[0].duration), 'the end of the match')

        truth = gazebo_positions(
            [stone.name for quarry, _ in (DOOR, *WALLS, OPTIONAL)
             for stone in _stack(field, quarry)])
        report = {name: tuple(round(value, 3) for value in where)
                  for name, where in truth.items()}
        # The door: two stones standing on its zone, the third lying across both.
        quarry, zone_name = DOOR
        zone = field.game_map.element(zone_name, 'yellow')
        assert zone is not None and isinstance(zone.shape, Rectangle)
        *pillars, lintel = [stone.name for stone in _stack(field, quarry)]
        for name in pillars:
            x, y, z = truth[name]
            assert within(zone.shape, x, y) and abs(z - STANDING_Z) <= 0.02, (name, report)
        x, y, z = truth[lintel]
        assert within(zone.shape, x, y) and abs(z - LINTEL_Z) <= 0.02, (lintel, report)
        for name in pillars:
            assert abs(truth[name][1] - y) <= LINTEL_HALF - PILLAR_HALF / 2.0, report
        # Each wall: its three stones lying on one another, on its zone.
        for quarry, zone_name in WALLS:
            zone = field.game_map.element(zone_name, 'yellow')
            assert zone is not None and isinstance(zone.shape, Rectangle)
            heights = []
            for stone in _stack(field, quarry):
                x, y, z = truth[stone.name]
                assert within(zone.shape, x, y), (zone_name, stone.name, report)
                heights.append(z)
            assert [round(z / 0.11 - 0.5) for z in sorted(heights)] == [0, 1, 2], (
                zone_name, report)
        # The optional wall: either laid on its zone or left in its quarry.
        quarry, zone_name = OPTIONAL
        zone = field.game_map.element(zone_name, 'yellow')
        assert zone is not None and isinstance(zone.shape, Rectangle)
        for stone in _stack(field, quarry):
            x, y, _ = truth[stone.name]
            left = abs(x - stone.pose.x) <= 0.01 and abs(y - stone.pose.y) <= 0.01
            assert left or within(zone.shape, x, y), (zone_name, stone.name, report)
        # Home: stopped in the throne room (rules E.3).
        home = true_pose(probe)
        start = field.start_pose('yellow')
        assert abs(home.x - start.x) <= 0.25 and abs(home.y - start.y) <= 0.25, home
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestDoorAndWalls(unittest.TestCase):
    """Play the door_and_walls tree through a whole match."""

    def test_door_and_walls(self) -> None:
        run_door_and_walls()
