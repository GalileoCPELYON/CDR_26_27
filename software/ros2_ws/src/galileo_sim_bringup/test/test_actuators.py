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

"""Gazebo acceptance of the actuators: the gripper's interlocks, then a stack carried."""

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
from galileo_interfaces.action import MoveActuator, NavigateTo, RunSequence, Translate
from galileo_interfaces.msg import ActuatorStates, LoadState, MatchState, MotionOutcome
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import (  # noqa: E402
    gazebo_positions, home_actuators, SimulationProbe, within,
)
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
    position: str = '', value: float = 0.0, home: bool = False,
) -> Any:
    goal = MoveActuator.Goal()
    goal.actuator, goal.position, goal.value, goal.home = actuator, position, value, home
    handle = wait_goal(probe, client.send_goal_async(goal), timeout=5.0)
    assert handle.accepted, 'refusals are answered in the result'
    return handle.get_result_async()


def _move(probe: SimulationProbe, client: ActionClient, *args: Any, **kwargs: Any) -> Any:
    return wait_goal(probe, _send(probe, client, *args, **kwargs), timeout=10.0).result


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
    plate = config.robot.actuators['plate']
    gripper = config.robot.gripper
    assert gripper is not None
    drawer = config.robot.actuators[gripper.drawer]
    rows = {f'vacuum_{row}': [f'vacuum_{row}_{side}' for side in ('left', 'right')]
            for row in ('low', 'middle', 'high')}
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

    # What the HAL says the robot carries, and how fast it really goes then:
    # measured on Gazebo's ground truth, since the published odometry carries
    # the simulated sensors' scale error (ADR-019).
    loads: list[LoadState] = []
    probe.create_subscription(
        LoadState, 'robot/load', loads.append,
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    carrying_pace = [0.0, 0.0]

    def on_odom(message: Odometry) -> None:
        if loads and loads[-1].state == LoadState.CARRYING:
            twist = message.twist.twist
            carrying_pace[0] = max(carrying_pace[0], abs(twist.linear.x))
            carrying_pace[1] = max(carrying_pace[1], abs(twist.angular.z))

    probe.create_subscription(Odometry, 'sim/odom_raw', on_odom, 10)

    def front() -> float:
        return max(point.x for point in loads[-1].footprint.points)

    def published(name: str) -> Any:
        message = states[0]
        return next((s for s in message.actuators if s.name == name), None) if message else None

    try:
        actuators = ActionClient(probe, MoveActuator, 'actuators/move')
        assert actuators.wait_for_server(timeout_sec=40.0)
        probe.wait_for(
            lambda: probe.status is not None and probe.status.motion_permitted,
            40.0, 'a permission that lets things move',
        )
        # The board emulated by galileo_hal_sim (firmware:=false, ADR-075)
        # starts at robot.yaml's initial positions, its lift known: once the
        # gripper is back there, the match arms.
        home_actuators(probe, config)
        probe.wait_for(lambda: not match[0].arm_blockers, 5.0, 'an armable match')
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
        assert published('lift').measured and published('plate').measured
        assert published('drawer').measured
        assert not published('vacuum_low_left').measured
        # ADR-075: the plate turns only with the drawer out, and the lift in
        # the band where the plate clears the table.
        stuck = _move(probe, actuators, 'plate', 'vertical')
        assert stuck.code == Result.REFUSED and 'drawer out' in stuck.detail, stuck.detail
        out = _move(probe, actuators, 'drawer', 'out')
        assert out.code == Result.REACHED, out.detail
        assert abs(out.value - drawer.positions['out']) <= drawer.tolerance
        # Out, the drawer reaches past the footprint: the robot does not drive.
        assert probe.translate.wait_for_server(timeout_sec=10.0)
        step = Translate.Goal()
        step.distance = 0.05
        handle = wait_goal(probe, probe.translate.send_goal_async(step), timeout=5.0)
        assert not handle.accepted, 'a motion with the drawer out'
        low = _move(probe, actuators, 'plate', 'vertical')
        assert low.code == Result.REFUSED and 'between' in low.detail, low.detail
        assert _move(probe, actuators, 'lift', 'rotate').code == Result.REACHED
        turned = _move(probe, actuators, 'plate', 'vertical')
        assert turned.code == Result.REACHED, turned.detail
        assert abs(turned.value - plate.positions['vertical']) <= plate.tolerance
        held = _move(probe, actuators, 'drawer', 'in')
        assert held.code == Result.REFUSED and 'back at 0' in held.detail, held.detail
        back = _move(probe, actuators, 'plate', 'horizontal')
        assert back.code == Result.REACHED, back.detail
        home = _move(probe, actuators, 'drawer', 'in')
        assert home.code == Result.REACHED, home.detail
        assert abs(home.value - drawer.positions['in']) <= drawer.tolerance
        assert _move(probe, actuators, 'lift', 'down').code == Result.REACHED
        # In again, the drawer lets the robot drive.
        handle = wait_goal(probe, probe.translate.send_goal_async(step), timeout=5.0)
        assert handle.accepted, 'a motion with the drawer in'
        assert wait_goal(probe, handle.get_result_async(), timeout=10.0).result.outcome.code \
            == MotionOutcome.SUCCEEDED
        # The emulated board homes nothing (ADR-071 is the firmware's).
        for refused in ('lift', 'plate', 'vacuum_low'):
            cannot = _move(probe, actuators, refused, '', 0.0, home=True)
            assert cannot.code == Result.REFUSED and 'does not home' in cannot.detail
        # Above loaded_lift_max no circuit sucks: a held stack would pass 350 mm.
        assert _move(probe, actuators, 'lift', 'up').code == Result.REACHED
        high = _move(probe, actuators, 'vacuum_middle_left', 'suction')
        assert high.code == Result.REFUSED and '350 mm' in high.detail, high.detail
        assert _move(probe, actuators, 'lift', 'carry').code == Result.REACHED
        # Open loop: only the command is known, and said so.
        probe.wait_for(lambda: bool(loads) and loads[-1].state == LoadState.EMPTY, 5.0,
                       'the robot empty-handed')
        empty_front = front()
        pumped = _move(probe, actuators, 'vacuum_low', 'suction')
        assert pumped.code == Result.COMMANDED, pumped.detail
        assert pumped.value == 1.0
        # A row is a group: both of its circuits, and only them, obey.
        probe.wait_for(
            lambda: all(published(c).value == 1.0 for c in rows['vacuum_low'])
            and all(published(c).value == 0.0
                    for c in rows['vacuum_middle'] + rows['vacuum_high']),
            2.0, 'the low row sucking, alone',
        )
        # ADR-047: a pump on answers once the HAL applies the carrying body.
        assert probe.status is not None and probe.status.load == LoadState.CARRYING
        probe.wait_for(lambda: loads[-1].state == LoadState.CARRYING, 2.0, 'robot/load')
        assert front() > empty_front
        assert loads[-1].limits.linear_speed <= gripper.carrying.linear_speed
        # A circuit sucking or holding keeps the lift at or under loaded_lift_max,
        # but for a construction position named (ADR-072): a bare value is refused.
        loaded = _move(probe, actuators, 'lift', '', 0.05)
        assert loaded.code == Result.REFUSED and '350 mm' in loaded.detail, loaded.detail
        # Each circuit on its own: one holds, its neighbour still sucks.
        held = _move(probe, actuators, 'vacuum_low_left', 'hold')
        assert held.code == Result.COMMANDED and held.value == 0.5, held.detail
        probe.wait_for(
            lambda: published('vacuum_low_left').value == 0.5
            and published('vacuum_low_right').value == 1.0,
            2.0, 'one circuit holding, the other sucking',
        )
        assert loads[-1].state == LoadState.CARRYING
        assert _move(probe, actuators, 'lift', '', 0.05).code == Result.REFUSED
        assert _move(probe, actuators, 'vacuum_low', 'release').code == Result.COMMANDED
        probe.wait_for(lambda: loads[-1].state == LoadState.EMPTY, 2.0, 'empty again')
        # A raw value within bounds, as the screen will jog; anything else is refused.
        assert _move(probe, actuators, 'lift', '', 0.01).code == Result.REACHED
        for args in (('lift', '', lift.maximum + 0.01), ('lift', 'middle'),
                     ('gripper', 'down'), ('vacuum_low', 'down')):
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
        # The permission seen granted again first: the withdrawal awaited next
        # is then the arming's, not the emergency stop's still in hand.
        probe.wait_for(
            lambda: probe.status.motion_permitted and not match[0].arm_blockers,
            10.0, 'armable again after the stop',
        )
        armed_match = _trigger(probe, 'match/arm')
        assert armed_match.success, armed_match.message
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
        # Heights are judged against where the map lays each stone, not
        # against a measure of the simulation, which would take a stack sunk
        # into the table both times for one resting on it.
        resting = {stone.name: stone.base + stone.size[2] / 2.0 for stone in stack}
        played = _play(probe, sequences, 'TakeStack', 'quarry_center_south')
        assert played.code == RunSequence.Result.SUCCEEDED, played.detail
        carried = gazebo_positions(stone.name for stone in stack)
        for stone in stack:
            rise = carried[stone.name][2] - resting[stone.name]
            assert rise >= 0.5 * lift.positions['carry'], (stone.name, rise)
        # Set down on the front wall: resting on the table, one on another,
        # inside the zone, and let go, since the robot backed away without them.
        assert loads[-1].state == LoadState.CARRYING
        # The base seen at rest after the take, so that the motion awaited next
        # is the way to the wall, not the take's last one still in hand.
        probe.wait_for(lambda: not (probe.status.motion_active or probe.status.lease_id),
                       5.0, 'the base at rest after the take')
        goal = RunSequence.Goal()
        goal.sequence, goal.parameters, goal.places = 'BuildWall', ['place'], ['wall_front']
        building = wait_goal(probe, sequences.send_goal_async(goal), timeout=5.0)
        # On the way, carrying: the pumps hold, whoever asks (ADR-047).
        probe.wait_for(lambda: probe.status is not None and probe.status.motion_active,
                       10.0, 'the robot on its way to the wall')
        dropped = _move(probe, actuators, 'vacuum_low', 'release')
        assert dropped.code == Result.REFUSED and 'still' in dropped.detail, dropped.detail
        built = wait_goal(probe, building.get_result_async(), timeout=90.0).result
        assert built.code == RunSequence.Result.SUCCEEDED, built.detail
        # The base never went past the carrying caps while it held the stack.
        assert 0.0 < carrying_pace[0] <= gripper.carrying.linear_speed + 0.01, carrying_pace
        assert carrying_pace[1] <= gripper.carrying.angular_speed + 0.05, carrying_pace
        probe.wait_for(lambda: loads[-1].state == LoadState.EMPTY, 2.0, 'empty after the wall')
        zone = config.field.game_map.element('wall_front', 'yellow')
        assert zone is not None and isinstance(zone.shape, Rectangle)
        time.sleep(1.0)
        wall = gazebo_positions(stone.name for stone in stack)
        for stone in stack:
            x, y, z = wall[stone.name]
            assert within(zone.shape, x, y), (stone.name, x, y, wall)
            assert abs(z - resting[stone.name]) <= 0.01, (stone.name, z, resting[stone.name])
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestActuators(unittest.TestCase):
    """Move the gripper of robot.yaml, and carry a stack with it."""

    def test_actuators_follow_the_permission_and_play_in_a_sequence(self) -> None:
        run_actuators()
