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

"""Gazebo acceptance of the walls strategy: a sequence alone, then a whole match."""

import math
import os
from pathlib import Path
import sys
from typing import Any, Callable, Optional
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import (
    CalibrateStart,
    NavigateRotate,
    NavigateTo,
    NavigateTranslate,
    RecalibrateAt,
    RunSequence,
)
from galileo_interfaces.msg import (
    GameElement,
    GameState,
    MatchState,
    MotionOutcome,
    StrategyState,
)
from galileo_interfaces.srv import SelectStrategy, SimSetStartCord
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import (  # noqa: E402
    gazebo_positions, home_actuators, SimulationProbe, true_pose, within,
)
from std_srvs.srv import Trigger  # noqa: E402

# The walls tour reaches well past this from the start pose.
MIN_EXCURSION = 0.5


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the walls theme, robot at its start."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'walls',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _call(probe: SimulationProbe, client: Any, request: Any) -> Any:
    assert client.wait_for_service(timeout_sec=10.0), client.srv_name
    return wait_goal(probe, client.call_async(request), timeout=5.0)


def _play(
    probe: SimulationProbe, client: ActionClient, place: str,
    watch: Callable[[], None] = lambda: None, sequence: str = 'GoAndBack',
) -> Any:
    """Play one of the walls theme's sequences from ``place`` and return its result."""
    goal = RunSequence.Goal()
    goal.sequence = sequence
    goal.parameters = ['place']
    goal.places = [place]
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted
    result = handle.get_result_async()

    def over() -> bool:
        watch()
        return bool(result.done())

    probe.wait_for(over, 60.0, 'the end of the sequence')
    return result.result().result


def run_strategy() -> None:
    config = load_project_config(*installed_config_paths())
    start = config.field.start_pose('yellow')
    zone = config.field.start_zone('yellow')
    rclpy.init()
    probe = SimulationProbe(start)
    match: list[Optional[MatchState]] = [None]
    probe.create_subscription(
        MatchState, 'match/state', lambda message: match.__setitem__(0, message),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    def state() -> int:
        return match[0].state if match[0] is not None else MatchState.UNKNOWN

    game: list[Optional[GameState]] = [None]
    probe.create_subscription(
        GameState, 'game/state', lambda message: game.__setitem__(0, message),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    try:
        # The lift homed, as the screen does before a match (ADR-069).
        home_actuators(probe, config)
        probe.wait_for(
            lambda: state() == MatchState.PREPARING and not match[0].arm_blockers
            and probe.true_pose is not None,
            40.0, 'an armable match',
        )
        strategy: list[Optional[StrategyState]] = [None]
        probe.create_subscription(
            StrategyState, 'strategy/state', lambda message: strategy.__setitem__(0, message),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        probe.wait_for(
            lambda: strategy[0] is not None and 'walls' in strategy[0].themes, 5.0,
            'the offered strategies',
        )
        assert [(info.name, list(info.parameters)) for info in strategy[0].sequences] == [
            ('BuildWall', ['place']), ('GoAndBack', ['place']),
            ('RecalibrateAt', ['place']), ('Recalibration', []),
            ('TakeStack', ['place']), ('WallRecalibration', ['place']),
        ]
        # ADR-031: a sequence plays alone while preparing, with the match colour.
        sequences = ActionClient(probe, RunSequence, 'strategy/run_sequence')
        assert sequences.wait_for_server(timeout_sec=10.0)
        # The engine is up before the motion servers its leaves call.
        for kind, name in (
            (NavigateTo, 'navigation/navigate_to'), (NavigateTranslate, 'navigation/translate'),
            (NavigateRotate, 'navigation/rotate'), (RecalibrateAt, 'localization/recalibrate'),
        ):
            assert ActionClient(probe, kind, name).wait_for_server(timeout_sec=30.0), name
        assert _play(probe, sequences, 'nowhere').code == RunSequence.Result.REFUSED
        excursion = 0.0

        def watch() -> None:
            nonlocal excursion
            here = true_pose(probe)
            excursion = max(excursion, math.hypot(here.x - start.x, here.y - start.y))

        played = _play(probe, sequences, 'quarry_center_south', watch)
        assert played.code == RunSequence.Result.SUCCEEDED, played.detail
        assert excursion >= MIN_EXCURSION, f'the sequence only went {excursion:.2f} m away'
        # ADR-032: dock the west edge mid-game, judged consistent, then back
        # away, turn around and drive home with the small moves.
        recalibrated = _play(
            probe, sequences, 'courtyard_recalibration', sequence='WallRecalibration')
        assert recalibrated.code == RunSequence.Result.SUCCEEDED, recalibrated.detail
        # Moving widened the envelope, and a contact mid-game never narrows it
        # (ADR-028): as on the real table, the start sequence runs again from
        # where the robot stands before arming.
        calibration = ActionClient(probe, CalibrateStart, 'localization/calibrate_start')
        assert calibration.wait_for_server(timeout_sec=10.0)
        again = CalibrateStart.Goal()
        again.side = CalibrateStart.Goal.SIDE_YELLOW
        again.placement = CalibrateStart.Goal.KEEP_ESTIMATE
        handle = wait_goal(probe, calibration.send_goal_async(again), timeout=5.0)
        assert handle.accepted
        calibrated = wait_goal(probe, handle.get_result_async(), timeout=90.0).result
        assert calibrated.outcome.code == MotionOutcome.SUCCEEDED, calibrated.outcome.detail
        probe.wait_for(
            lambda: not match[0].arm_blockers, 10.0, 'an armable match after the sequences',
        )
        select = probe.create_client(SelectStrategy, 'strategy/select')
        choice = SelectStrategy.Request()
        choice.theme = 'walls'
        assert _call(probe, select, choice).accepted, 'chosen while preparing'
        assert _call(probe, probe.create_client(Trigger, 'match/arm'), Trigger.Request()).success
        probe.wait_for(lambda: state() == MatchState.ARMED, 2.0, 'armed')
        # Armed, the table is as play starts: what sequences recorded while
        # preparing is forgotten (ADR-042); no Graal is placed (ADR-060).
        probe.wait_for(
            lambda: game[0] is not None and game[0].held == 0 and all(
                element.stones == (3 if element.role == GameElement.QUARRY else 0)
                for element in game[0].elements),
            2.0, 'the believed table reset when armed')
        assert not _call(probe, select, choice).accepted, 'frozen once armed'
        assert _play(probe, sequences, 'quarry_center_south').code == RunSequence.Result.REFUSED
        pull = SimSetStartCord.Request()
        pull.inserted = False
        assert _call(probe, probe.create_client(SimSetStartCord, 'sim/start_cord'), pull).accepted
        probe.wait_for(lambda: state() == MatchState.RUNNING, 2.0, 'the start')

        excursion = 0.0

        def finished() -> bool:
            nonlocal excursion
            here = true_pose(probe)
            excursion = max(excursion, math.hypot(here.x - start.x, here.y - start.y))
            return state() == MatchState.FINISHED

        probe.wait_for(finished, 4.0 * float(match[0].duration), 'the end of the match')
        assert match[0].end_reason == MatchState.END_TIMEOUT
        assert excursion >= MIN_EXCURSION, f'the robot only went {excursion:.2f} m away'
        # Rules E.3: stopped entirely inside the throne room, judged on truth.
        reached = true_pose(probe)
        outside = [
            corner for corner in config.robot.footprint_corners(reached)
            if not zone.contains(*corner)
        ]
        assert not outside, f'footprint leaves the throne room at {outside} ({reached})'
        # The robot believes every stack it took is a wall of its colour, or
        # still in its hands: the table records only its own actions.
        believed = game[0]
        assert believed is not None
        emptied = [element.name for element in believed.elements
                   if element.role == GameElement.QUARRY and element.stones < 3]
        taken = sum(3 - element.stones for element in believed.elements
                    if element.role == GameElement.QUARRY)
        walls = {element.name: element.stones for element in believed.elements
                 if element.role == GameElement.WALL and element.stones}
        # One wall at least: a second takes the recalibration, if time allows.
        assert taken >= 3 and taken == sum(walls.values()) + believed.held, (taken, walls)
        assert all(name.startswith('yellow_') for name in walls), walls
        # And Gazebo agrees: the stones of the emptied quarries really lie in
        # the wall zones of its colour, the gripper having let them go.
        zones = [zone.shape for zone in config.field.game_map.zones
                 if zone.role == 'wall' and zone.name in walls]
        stones = [stone.name for stone in config.field.game_map.initial_objects
                  if stone.group in emptied]
        truth = gazebo_positions(stones)
        misplaced = {name: position for name, position in truth.items()
                     if not any(within(shape, position[0], position[1]) for shape in zones)}
        assert believed.held or not misplaced, misplaced
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestStrategy(unittest.TestCase):
    """Play the walls tree through a whole match."""

    def test_walls_strategy(self) -> None:
        run_strategy()
