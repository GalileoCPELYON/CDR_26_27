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
"""Gazebo acceptance of the walls match with the Graal: walls, then home by the roof."""

import os
from pathlib import Path
import sys
from typing import Optional
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.msg import GameElement, GameState, MatchState
from galileo_interfaces.srv import SelectStrategy, SimSetStartCord
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import SimulationProbe  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from test_grail import assert_grail_on_the_roof  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the walls theme and the Graal."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'walls', 'grail': 'true',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _call(probe: SimulationProbe, client: object, request: object) -> object:
    assert client.wait_for_service(timeout_sec=10.0), client.srv_name  # type: ignore[attr-defined]
    return wait_goal(probe, client.call_async(request), timeout=5.0)  # type: ignore[attr-defined]


def run_walls_grail() -> None:
    config = load_project_config(*installed_config_paths())
    rclpy.init()
    probe = SimulationProbe(config.field.start_pose('yellow'))
    match: list[Optional[MatchState]] = [None]
    probe.create_subscription(
        MatchState, 'match/state', lambda message: match.__setitem__(0, message), LATCHED)
    game: list[Optional[GameState]] = [None]
    probe.create_subscription(
        GameState, 'game/state', lambda message: game.__setitem__(0, message), LATCHED)

    def state() -> int:
        return match[0].state if match[0] is not None else MatchState.UNKNOWN

    def grail_standing() -> Optional[int]:
        believed = game[0]
        element = None if believed is None else next(
            (e for e in believed.elements if e.name == 'yellow_grail'), None)
        return None if element is None else element.stones

    try:
        probe.wait_for(
            lambda: state() == MatchState.PREPARING and not match[0].arm_blockers
            and probe.true_pose is not None,
            40.0, 'an armable match')
        choice = SelectStrategy.Request()
        choice.theme = 'walls'
        assert _call(probe, probe.create_client(SelectStrategy, 'strategy/select'),
                     choice).accepted  # type: ignore[attr-defined]
        assert _call(probe, probe.create_client(Trigger, 'match/arm'),
                     Trigger.Request()).success  # type: ignore[attr-defined]
        probe.wait_for(lambda: state() == MatchState.ARMED, 2.0, 'armed')
        # ADR-060: the Graal of the colour played stands in the believed
        # table, an element navigation drives around; the other is not there.
        probe.wait_for(lambda: grail_standing() == 1, 2.0, 'the Graal believed standing')
        assert game[0] is not None and all(
            element.stones == 0 for element in game[0].elements
            if element.role == GameElement.GRAIL and element.name != 'yellow_grail')
        pull = SimSetStartCord.Request()
        pull.inserted = False
        assert _call(probe, probe.create_client(SimSetStartCord, 'sim/start_cord'),
                     pull).accepted  # type: ignore[attr-defined]
        probe.wait_for(lambda: state() == MatchState.RUNNING, 2.0, 'the start')
        probe.wait_for(
            lambda: state() == MatchState.FINISHED, 4.0 * float(match[0].duration),
            'the end of the match')
        assert match[0].end_reason == MatchState.END_TIMEOUT
        # A wall at least, then home by the Graal: declared taken, and on Gazebo's
        # truth on the pawls in the bay, the robot wholly in the throne room.
        believed = game[0]
        assert believed is not None
        walls = sum(element.stones for element in believed.elements
                    if element.role == GameElement.WALL)
        assert walls >= 3, walls
        assert grail_standing() == 0, 'the Graal was never declared taken'
        assert_grail_on_the_roof(config)
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestWallsGrail(unittest.TestCase):
    """Play the walls tree through a whole match, the Graal standing (ADR-060)."""

    def test_walls_then_the_grail_on_the_roof(self) -> None:
        run_walls_grail()
