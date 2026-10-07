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

"""Gazebo acceptance of the actuators: moved on the HAL's permission, then a stack carried."""

import os
from pathlib import Path
import sys
import time
from typing import Any, Optional
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import Rectangle
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import MoveActuator, NavigateTo, RunSequence
from galileo_interfaces.msg import ActuatorStates, MatchState
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import gazebo_positions, SimulationProbe, within  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

Result = MoveActuator.Result


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point with the walls theme."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'walls',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _send(
    probe: SimulationProbe, client: ActionClient, actuator: str,
    position: str = '', value: float = 0.0,
) -> Any:
    goal = MoveActuator.Goal()
    goal.actuator, goal.position, goal.value = actuator, position, value
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted, 'refusals are answered in the result'
    return handle.get_result_async()


def _move(probe: SimulationProbe, client: ActionClient, *args: Any) -> Any:
    return wait_goal(probe, _send(probe, client, *args), timeout=10.0).result


def _trigger(probe: SimulationProbe, name: str) -> Any:
    client = probe.create_client(Trigger, name)
    assert client.wait_for_service(timeout_sec=10.0), name
    return wait_goal(probe, client.call_async(Trigger.Request()), timeout=5.0)


def _play(probe: SimulationProbe, client: ActionClient, sequence: str, place: str) -> Any:
    goal = RunSequence.Goal()
    goal.sequence, goal.parameters, goal.places = sequence, ['place'], [place]
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    return wait_goal(probe, handle.get_result_async(), timeout=90.0).result


def run_actuators() -> None:
    config = load_project_config(*installed_config_paths())
    lift = config.robot.actuators['lift']
    stack = [stone for stone in config.field.game_map.initial_objects
             if stone.group == 'quarry_center_south']
    rclpy.init()
    probe = SimulationProbe(config.field.start_pose('yellow'))
    match: list[Optional[MatchState]] = [None]
    probe.create_subscription(
        MatchState, 'match/state', lambda message: match.__setitem__(0, message),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    states: list[Optional[ActuatorStates]] = [None]
    probe.create_subscription(
        ActuatorStates, 'actuators/state', lambda message: states.__setitem__(0, message),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
    )

    def published(name: str) -> Any:
        message = states[0]
        return next((s for s in message.actuators if s.name == name), None) if message else None

    try:
        actuators = ActionClient(probe, MoveActuator, 'actuators/move')
        assert actuators.wait_for_server(timeout_sec=40.0)
        probe.wait_for(
            lambda: probe.status is not None and probe.status.motion_permitted
            and match[0] is not None and not match[0].arm_blockers,
            40.0, 'an armable match whose permission lets things move',
        )
        # Closed loop: measured at the named position, within tolerance.
        reached = _move(probe, actuators, 'lift', 'carry')
        assert reached.code == Result.REACHED, reached.detail
        assert abs(reached.value - lift.positions['carry']) <= lift.tolerance
        # The HAL publishes every actuator, measured or only commanded.
        probe.wait_for(
            lambda: published('lift') is not None and not published('lift').moving
            and abs(published('lift').value - lift.positions['carry']) <= lift.tolerance,
            2.0, 'the lift published where it stopped',
        )
        assert published('lift').measured and not published('vacuum_low').measured
        # Open loop: only the command is known, and said so.
        pumped = _move(probe, actuators, 'vacuum_low', 'suction')
        assert pumped.code == Result.COMMANDED, pumped.detail
        assert pumped.value == 1.0
        assert _move(probe, actuators, 'vacuum_low', 'release').code == Result.COMMANDED
        # A raw value within bounds, as the screen will jog; anything else is refused.
        assert _move(probe, actuators, 'lift', '', 0.01).code == Result.REACHED
        for args in (('lift', '', 0.05), ('lift', 'middle'), ('gripper', 'down')):
            refused = _move(probe, actuators, *args)
            assert refused.code == Result.REFUSED and refused.detail, args
        # A second goal on the same actuator replaces the first.
        first = _send(probe, actuators, 'lift', 'carry')
        second = _move(probe, actuators, 'lift', 'down')
        assert wait_goal(probe, first, timeout=5.0).result.code == Result.PREEMPTED
        assert second.code == Result.REACHED, second.detail
        # Under emergency stop nothing moves; engaged mid-travel, the move ends.
        moving = _send(probe, actuators, 'lift', 'carry')
        time.sleep(0.2)
        probe.call_estop(True)
        interrupted = wait_goal(probe, moving, timeout=5.0).result
        assert interrupted.code == Result.INTERRUPTED, interrupted.detail
        assert _move(probe, actuators, 'lift', 'down').code == Result.REFUSED
        probe.call_estop(False)
        # Armed, nobody touches the robot (rules H.1): its actuators neither.
        probe.wait_for(
            lambda: not match[0].arm_blockers, 10.0, 'armable again after the stop',
        )
        assert _trigger(probe, 'match/arm').success
        probe.wait_for(lambda: not probe.status.motion_permitted, 2.0, 'the match permit off')
        armed = _move(probe, actuators, 'lift', 'down')
        assert armed.code == Result.REFUSED and 'permitted' in armed.detail, armed.detail
        assert _trigger(probe, 'match/disarm').success
        probe.wait_for(lambda: probe.status.motion_permitted, 2.0, 'the permit back')
        # ADR-033: a sequence drives and moves its actuators, some in parallel.
        # The gripper takes the whole stack in Gazebo: the three stones rise
        # with the lift, held by their rows, not merely believed taken.
        assert ActionClient(probe, NavigateTo, 'navigation/navigate_to').wait_for_server(
            timeout_sec=30.0)
        sequences = ActionClient(probe, RunSequence, 'strategy/run_sequence')
        assert sequences.wait_for_server(timeout_sec=10.0)
        before = gazebo_positions(stone.name for stone in stack)
        played = _play(probe, sequences, 'TakeStack', 'quarry_center_south')
        assert played.code == RunSequence.Result.SUCCEEDED, played.detail
        carried = gazebo_positions(stone.name for stone in stack)
        for stone in stack:
            rise = carried[stone.name][2] - before[stone.name][2]
            assert rise >= 0.5 * lift.positions['carry'], (stone.name, rise)
        # Set down on the front wall: resting on the table, one on another,
        # inside the zone, and let go, since the robot backed away without them.
        built = _play(probe, sequences, 'BuildWall', 'wall_front')
        assert built.code == RunSequence.Result.SUCCEEDED, built.detail
        zone = config.field.game_map.element('wall_front', 'yellow')
        assert zone is not None and isinstance(zone.shape, Rectangle)
        time.sleep(1.0)
        wall = gazebo_positions(stone.name for stone in stack)
        for stone in stack:
            x, y, z = wall[stone.name]
            assert within(zone.shape, x, y), (stone.name, x, y)
            assert abs(z - before[stone.name][2]) <= 0.01, (stone.name, z)
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestActuators(unittest.TestCase):
    """Move the gripper of robot.yaml, and carry a stack with it."""

    def test_actuators_follow_the_permission_and_play_in_a_sequence(self) -> None:
        run_actuators()
