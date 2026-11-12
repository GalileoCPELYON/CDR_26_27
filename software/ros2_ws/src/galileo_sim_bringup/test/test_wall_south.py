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


"""Gazebo acceptance of the test strategy: a stack carried to the south wall, no edge touched."""

import math
import os
from pathlib import Path
import sys
from typing import Callable, List, Optional, Tuple
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_config.body import Footprint
from galileo_config.field_map import Rectangle
from galileo_config.geometry import Pose
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.msg import LoadState, MatchState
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
# The wall the test theme built before ADR-047: its place at x = 0.24 m.
WALL_X = 0.24


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the test theme."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'test',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _call(probe: SimulationProbe, client: object, request: object) -> object:
    assert client.wait_for_service(timeout_sec=10.0), client.srv_name  # type: ignore[attr-defined]
    return wait_goal(probe, client.call_async(request), timeout=5.0)  # type: ignore[attr-defined]


def _outside(footprint: Footprint, pose: Pose, length: float, width: float) -> float:
    """Return how far the footprint at ``pose`` reaches past a table edge, 0 if not."""
    cosine, sine = math.cos(pose.theta), math.sin(pose.theta)
    worst = 0.0
    for along, across in footprint.vertices:
        x = pose.x + cosine * along - sine * across
        y = pose.y + sine * along + cosine * across
        worst = max(worst, -x, -y, x - length, y - width)
    return worst


def run_wall_south() -> None:
    config = load_project_config(*installed_config_paths())
    field = config.field
    rclpy.init()
    probe = SimulationProbe(field.start_pose('yellow'))
    match: List[Optional[MatchState]] = [None]
    probe.create_subscription(
        MatchState, 'match/state', lambda message: match.__setitem__(0, message), LATCHED)
    loads: List[LoadState] = []
    probe.create_subscription(LoadState, 'robot/load', loads.append, LATCHED)

    def state() -> int:
        return match[0].state if match[0] is not None else MatchState.UNKNOWN

    try:
        # The lift homed, as the screen does before a match (ADR-069).
        home_actuators(probe, config)
        probe.wait_for(
            lambda: state() == MatchState.PREPARING and not match[0].arm_blockers
            and probe.true_pose is not None and bool(loads),
            40.0, 'an armable match')
        choice = SelectStrategy.Request()
        choice.theme = 'test'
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

        # ADR-047: judged on Gazebo's truth, the robot never puts what it
        # occupies, a carried stack included, over a table edge.
        worst: List[Tuple[float, Pose, int]] = [(0.0, Pose(0.0, 0.0, 0.0), 0)]
        carried = [False]
        gripper = config.robot.gripper
        assert gripper is not None

        def watch() -> bool:
            here = true_pose(probe)
            load = loads[-1]
            carried[0] |= load.state == LoadState.CARRYING
            footprint = config.loaded_footprint if load.state != LoadState.EMPTY \
                else config.robot.empty_footprint
            reach = _outside(footprint, here, field.length_x, field.width_y)
            if load.state != LoadState.EMPTY:
                # The model holds the stack up to cup_reach off the plate; in
                # Gazebo it rests on it, against the south edge at the quarry.
                reach -= gripper.cup_reach
            if reach > worst[0][0]:
                worst[0] = (reach, here, int(load.state))
            return state() == MatchState.FINISHED

        finished: Callable[[], bool] = watch
        probe.wait_for(finished, 4.0 * float(match[0].duration), 'the end of the match')
        assert carried[0], 'the robot never carried the stack'
        assert worst[0][0] <= 0.005, f'over an edge by {worst[0][0]:.3f} m at {worst[0][1:]}'
        # The same wall as before: three stones resting on one another in the
        # south wall zone, centred where the place puts them.
        zone = field.game_map.element('wall_south', 'yellow')
        assert zone is not None and isinstance(zone.shape, Rectangle)
        stones = [stone.name for stone in field.game_map.initial_objects
                  if stone.group == 'quarry_south_outer']
        truth = gazebo_positions(stones)
        for name, (x, y, z) in truth.items():
            assert within(zone.shape, x, y), (name, x, y)
            assert abs(x - WALL_X) <= 0.03, (name, x)
        heights = sorted(z for _, _, z in truth.values())
        assert heights[0] < 0.08 and heights[-1] > 0.22, heights
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestWallSouth(unittest.TestCase):
    """Play the test tree through a whole match."""

    def test_wall_south(self) -> None:
        run_wall_south()
