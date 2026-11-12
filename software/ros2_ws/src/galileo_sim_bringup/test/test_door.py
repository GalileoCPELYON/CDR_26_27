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


"""Gazebo acceptance of the door theme: two pillars stood up, a lintel laid across (ADR-072)."""

import os
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple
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
    gazebo_positions, home_actuators, SimulationProbe, within,
)
from std_srvs.srv import Trigger  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Stone centres: lying, half a stone up; standing, half its length.
LYING_Z = 0.055
STANDING_Z = 0.16
# The pillars' top, where the lintel lies: its centre half a stone higher.
LINTEL_Z = 0.32 + LYING_Z
# Half a stone's length, the lintel's, and half its width, a pillar's.
LINTEL_HALF = 0.16
PILLAR_HALF = 0.055


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the door theme."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'door',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _call(probe: SimulationProbe, client: object, request: object) -> object:
    assert client.wait_for_service(timeout_sec=10.0), client.srv_name  # type: ignore[attr-defined]
    return wait_goal(probe, client.call_async(request), timeout=5.0)  # type: ignore[attr-defined]


def _stack(field: object, quarry: str) -> List[str]:
    """Return the stones of a quarry's stack, bottom first."""
    stones = [stone for stone in field.game_map.initial_objects  # type: ignore[attr-defined]
              if stone.group == quarry]
    return [stone.name for stone in sorted(stones, key=lambda stone: stone.level)]


def run_door() -> None:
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
        choice.theme = 'door'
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

        left, *pillars = _stack(field, 'quarry_north_outer')
        lintel = _stack(field, 'quarry_south_outer')[-1]
        truth: Dict[str, Tuple[float, float, float]] = gazebo_positions(
            [left, *pillars, lintel])
        report = {name: tuple(round(value, 3) for value in where)
                  for name, where in truth.items()}
        door = field.game_map.element('wall_front', 'yellow')
        quarry = field.game_map.element('quarry_north_outer', 'yellow')
        assert door is not None and isinstance(door.shape, Rectangle)
        assert quarry is not None and isinstance(quarry.shape, Rectangle)
        # The bottom stone, which the door does not need, left in its quarry.
        x, y, z = truth[left]
        assert within(quarry.shape, x, y) and abs(z - LYING_Z) <= 0.02, report
        # Two stones standing side by side on the door's zone...
        for name in pillars:
            x, y, z = truth[name]
            assert within(door.shape, x, y) and abs(z - STANDING_Z) <= 0.02, report
        # ... and the lintel lying across both: each pillar at least half
        # under it. Nothing measures the robot across the door: odometry
        # alone places the lintel along it (ADR-072).
        x, y, z = truth[lintel]
        assert within(door.shape, x, y) and abs(z - LINTEL_Z) <= 0.02, report
        for name in pillars:
            assert abs(truth[name][1] - y) <= LINTEL_HALF - PILLAR_HALF / 2.0, report
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestDoor(unittest.TestCase):
    """Play the door tree through a whole match."""

    def test_door(self) -> None:
        run_door()
