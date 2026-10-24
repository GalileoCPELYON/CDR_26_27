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
Gazebo acceptance of the gripper head (ADR-059): stones stood on end by the head.

From a full quarry, the head takes the top stone, pulls it off the stack,
rolls it upright, stands it on the table beside the plate, and hands it to a
plate column (step 1 of the tower kit); then it takes the middle stone and
sets it down on its own. Everything is judged on Gazebo's truth, the poses of
the stones and of the gripper links, never on the believed table.
"""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, Iterator, List, Optional, Tuple
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import MoveActuator, NavigateTo, NavigateTranslate
from galileo_interfaces.msg import LoadState, MotionOutcome
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import (  # noqa: E402
    gazebo_poses, Pose3, pose_of, SimulationProbe, true_pose,
)

Result = MoveActuator.Result
# The face of a stack, and the robot's face 75 mm from it: the approach of the
# quarry places of the themes.
APPROACH_GAP = 0.075
# What a mechanism may be off its commanded position when Gazebo is asked.
SLIDE_TOLERANCE = 0.004
ROLL_TOLERANCE = 0.04
# A stone "stands" with its long axis this close to the vertical.
STANDING_DEGREES = 5.0
STONE = 'quarry_center_south'


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point; the head is driven by hand, no theme plays."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={
            'gui': 'false', 'start_side': 'yellow', 'strategy_theme': 'walls',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _rotation(quaternion: Tuple[float, float, float, float]) -> List[List[float]]:
    x, y, z, w = quaternion
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


class Stone:
    """Where a stone is, from a Gazebo pose, and how it stands."""

    def __init__(self, pose: Pose3, half: Tuple[float, float, float]) -> None:
        (self.x, self.y, self.z), quaternion = pose
        rotation = _rotation(quaternion)
        reach = sum(abs(rotation[2][axis]) * half[axis] for axis in range(3))
        self.bottom, self.top = self.z - reach, self.z + reach
        # The long axis of the box against the vertical.
        self.tilt = math.degrees(math.acos(min(1.0, abs(rotation[2][0]))))

    def __repr__(self) -> str:
        return (f'(x {self.x:.3f} y {self.y:.3f} z {self.z:.3f} bottom {self.bottom:.3f} '
                f'top {self.top:.3f} tilt {self.tilt:.1f} deg)')


class PoseRecorder:
    """Record every pose Gazebo publishes while a block runs, to judge what no sample sees."""

    def __init__(self, half: Tuple[float, float, float]) -> None:
        self._half = half
        self._file = tempfile.TemporaryFile('w+')
        self._process: Optional[subprocess.Popen] = None

    def __enter__(self) -> 'PoseRecorder':
        self._process = subprocess.Popen(
            ['gz', 'topic', '--echo', '--topic', '/world/table/pose/info', '--json-output'],
            stdout=self._file, stderr=subprocess.DEVNULL)
        # The subscription takes a moment to be matched by the publisher.
        time.sleep(1.5)
        return self

    def __exit__(self, *_: Any) -> None:
        assert self._process is not None
        time.sleep(0.3)
        self._process.send_signal(signal.SIGINT)
        try:
            self._process.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            self._process.kill()

    def frames(self) -> Iterator[Dict[str, Pose3]]:
        """Yield the poses of every message recorded, by name."""
        self._file.seek(0)
        text = self._file.read()
        decoder, position = json.JSONDecoder(), 0
        while True:
            while position < len(text) and text[position].isspace():
                position += 1
            if position >= len(text):
                return
            try:
                document, position = decoder.raw_decode(text, position)
            except json.JSONDecodeError:
                return  # the last message, cut short when the recording ended
            yield {item['name']: pose_of(item) for item in document.get('pose', ())}

    def stones(self, name: str) -> Iterator[Stone]:
        """Yield the named stone as each recorded message had it."""
        for frame in self.frames():
            if name in frame:
                yield Stone(frame[name], self._half)


class Gripper:
    """Drive the gripper through the public actions, and watch Gazebo's links follow."""

    def __init__(self, probe: SimulationProbe, config: Any, stones: Dict[int, Any]) -> None:
        self.probe = probe
        self.config = config
        gripper = config.robot.gripper
        self.gripper = gripper
        self.head = gripper.head
        self.stones = {level: stone.name for level, stone in stones.items()}
        size = stones[0].size
        self.half = (size[0] / 2.0, size[1] / 2.0, size[2] / 2.0)
        self.plate_centre = gripper.bottom_z + gripper.height_z / 2.0
        self.face = config.robot.footprint['front_contact_offset']
        self.actuators = ActionClient(probe, MoveActuator, 'actuators/move')
        self.translation = ActionClient(probe, NavigateTranslate, 'navigation/translate')
        self.navigation = ActionClient(probe, NavigateTo, 'navigation/navigate_to')
        # What each axis was last commanded, to wait for Gazebo's joints.
        self.commanded: Dict[str, float] = {}
        self.loads: List[LoadState] = []
        probe.create_subscription(
            LoadState, 'robot/load', self.loads.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait_servers(self) -> None:
        for client in (self.actuators, self.translation, self.navigation):
            assert client.wait_for_server(timeout_sec=40.0)

    def move(self, actuator: str, position: str = '', value: float = 0.0) -> None:
        goal = MoveActuator.Goal()
        goal.actuator, goal.position, goal.value = actuator, position, value
        handle = wait_goal(self.probe, self.actuators.send_goal_async(goal), timeout=5.0)
        assert handle.accepted
        result = wait_goal(self.probe, handle.get_result_async(), timeout=10.0).result
        assert result.code in (Result.REACHED, Result.COMMANDED), (
            actuator, position, result.detail)
        known = self.config.robot.actuators[actuator]
        if known.feedback:
            self.commanded[actuator] = known.positions[position] if position else value

    def suck(self, *pumps: str) -> None:
        for pump in pumps:
            self.move(pump, 'suction')
        time.sleep(0.3)

    def release(self, *pumps: str) -> None:
        for pump in pumps:
            self.move(pump, 'release')
        time.sleep(0.3)

    def settle(self) -> None:
        """Wait until Gazebo's lift and head joints stand where they were last sent."""
        head, expected = self.head, self.commanded
        deadline, worst = time.monotonic() + 6.0, 'nothing read'
        while time.monotonic() < deadline:
            links = gazebo_poses(['lift', 'head'])
            (_, ly, lz), _ = links['lift']
            (hx, hy, hz), (qx, _, _, qw) = links['head']
            seen = {
                self.gripper.lift: lz - self.plate_centre,
                head.x: hx - self.face, head.y: hy, head.z: hz,
                head.roll: 2.0 * math.atan2(qx, qw),
            }
            errors = {
                name: abs(seen[name] - value) for name, value in expected.items()
                if name in seen}
            worst = ', '.join(f'{name} {seen[name]:.3f}/{expected[name]:.3f}' for name in errors)
            if all(error <= (ROLL_TOLERANCE if name == head.roll else SLIDE_TOLERANCE)
                   for name, error in errors.items()):
                return
            time.sleep(0.15)
        raise AssertionError(f'Gazebo never followed the gripper: {worst}')

    def stone(self, level: int) -> Stone:
        name = self.stones[level]
        return Stone(gazebo_poses([name])[name], self.half)

    def robot(self) -> Any:
        return true_pose(self.probe)

    def travel(self, distance: float, contact: bool = False) -> int:
        goal = NavigateTranslate.Goal()
        goal.distance, goal.contact = distance, contact
        handle = wait_goal(self.probe, self.translation.send_goal_async(goal), timeout=5.0)
        assert handle.accepted
        result = wait_goal(self.probe, handle.get_result_async(), timeout=30.0).result
        self.probe.wait_for(
            lambda: self.probe.true_speed < 0.01, 5.0, 'the robot at rest')
        return int(result.outcome.code)

    def drive_to(self, x: float, y: float, theta: float) -> None:
        goal = NavigateTo.Goal()
        goal.target.x, goal.target.y, goal.target.theta = x, y, theta
        handle = wait_goal(self.probe, self.navigation.send_goal_async(goal), timeout=5.0)
        assert handle.accepted
        result = wait_goal(self.probe, handle.get_result_async(), timeout=90.0).result
        assert result.outcome.code == MotionOutcome.SUCCEEDED, result.outcome.detail
        self.probe.wait_for(lambda: self.probe.true_speed < 0.01, 5.0, 'the robot at rest')

    def ahead(self, stone: Stone) -> Tuple[float, float]:
        """Return where a stone is from the plate face, forward and to the left."""
        robot = self.robot()
        dx, dy = stone.x - robot.x, stone.y - robot.y
        return (math.cos(robot.theta) * dx + math.sin(robot.theta) * dy - self.face,
                -math.sin(robot.theta) * dx + math.cos(robot.theta) * dy)


def _near(value: float, expected: float, tolerance: float, label: str, stone: Any = '') -> None:
    assert abs(value - expected) <= tolerance, (
        f'{label}: {value:.3f}, expected {expected:.3f} {stone}')


def _take(arm: Gripper, level: int, lifted: str, width: float) -> None:
    """Take a stone by the head and pull it off the stack: the robot backs 0.13 m."""
    head = arm.head
    # The roll turns the stone about the cups' axis: with the stone 6 mm off
    # it, a corner already passes 350 mm, or the table. Centre the cups on it.
    _, aside = arm.ahead(arm.stone(level))
    arm.move(head.y, value=aside)
    arm.settle()
    arm.suck(head.vacuum)
    arm.move(head.z, lifted)
    arm.settle()
    assert arm.travel(-0.13) == MotionOutcome.SUCCEEDED
    forward, aside = arm.ahead(arm.stone(level))
    taken = arm.stone(level)
    _near(aside, arm.commanded[head.y], 0.01, 'the stone kept at the head', taken)
    _near(forward - arm.commanded[head.x], width / 2.0, 0.015, 'the stone kept at the head', taken)


def _roll_upright(arm: Gripper, level: int) -> Stone:
    """Roll the held stone upright, judged on every pose Gazebo publishes meanwhile."""
    head = arm.head
    arm.move(head.z, 'roll')
    arm.settle()
    with PoseRecorder(arm.half) as recording:
        arm.move(head.roll, 'upright')
        arm.settle()
    samples = list(recording.stones(arm.stones[level]))
    assert len(samples) > 20, f'only {len(samples)} poses recorded during the roll'
    highest = max(sample.top for sample in samples)
    lowest = min(sample.bottom for sample in samples)
    # Nothing the robot carries may pass the rules' height, the roll included.
    limit = arm.config.robot.rules['max_height']
    assert highest < limit, f'the stone reached {highest:.3f} m while rolling, over {limit} m'
    assert lowest > -0.003, f'the stone went through the table, to {lowest:.3f} m'
    print(f'roll: stone between {lowest:.3f} and {highest:.3f} m over {len(samples)} poses')
    upright = arm.stone(level)
    assert upright.tilt <= STANDING_DEGREES, f'not upright after the roll: {upright}'
    return upright


def run_head() -> None:
    config = load_project_config(*installed_config_paths())
    field = config.field
    stones = {stone.level: stone for stone in field.game_map.initial_objects
              if stone.group == STONE}
    quarry = field.game_map.element(STONE, 'yellow')
    assert quarry is not None and len(stones) == 3
    rclpy.init()
    probe = SimulationProbe(field.start_pose('yellow'))
    try:
        arm = Gripper(probe, config, stones)
        gripper, head = arm.gripper, arm.head
        arm.wait_servers()
        probe.wait_for(
            lambda: probe.status is not None and probe.status.motion_permitted
            and probe.true_pose is not None and bool(arm.loads),
            40.0, 'a robot that may move')
        width = stones[0].size[1]
        middle, high = 1, 2
        positions = config.robot.actuators
        stand = positions[head.z].positions['stand']
        # Facing the stack, its face 75 mm from the plate.
        face_x = quarry.shape.center[0] - width / 2.0
        arm.drive_to(face_x - APPROACH_GAP - arm.face, quarry.shape.center[1], 0.0)
        for actuator, position in (
                (gripper.lift, 'down'), (head.x, 'flush'), (head.y, 'centre'),
                (head.z, 'high'), (head.roll, 'flat')):
            arm.move(actuator, position)
        arm.settle()
        # The last centimetres, stopping a few millimetres short of the stack:
        # the cups seal within cup_reach, and nothing is pushed, whatever the
        # contact approach of the themes does to a stack that gives way.
        forward, _ = arm.ahead(arm.stone(high))
        assert arm.travel(forward - width / 2.0 - 0.003, contact=True) == MotionOutcome.SUCCEEDED
        top = arm.stone(high)
        forward, _ = arm.ahead(top)
        _near(forward, width / 2.0, 0.008, 'the stack against the plate', top)

        # Step 1 of the tower kit: the top stone, C, taken by the head.
        _take(arm, high, 'high_lifted', width)
        lifted = arm.stone(high).z - (stones[high].base + stones[high].size[2] / 2.0)
        assert 0.002 <= lifted <= 0.012, f'C lifted by {lifted:.3f} m off the stack'
        assert arm.stone(middle).z < arm.stone(high).bottom + 0.1, 'the stack left with it'
        _roll_upright(arm, high)
        arm.move(head.z, 'middle')
        arm.move(head.y, 'left')
        arm.settle()
        arm.move(head.z, 'stand')
        arm.settle()
        stood = arm.stone(high)
        _near(stood.z, stand, 0.01, 'C stood at the head', stood)
        assert stood.tilt <= STANDING_DEGREES, f'C tilted on the way: {stood}'
        _, aside = arm.ahead(stood)
        _near(aside, gripper.column_y, 0.015, 'C at the left column', stood)
        # Handed to the left column of the plate, the head lets go.
        arm.suck(gripper.rows[0].left, gripper.rows[1].left)
        arm.release(head.vacuum)
        arm.move(head.y, 'centre')
        arm.move(head.roll, 'flat')
        arm.settle()
        parked = arm.stone(high)
        assert parked.tilt <= STANDING_DEGREES, f'C not standing, parked: {parked}'
        assert -0.004 <= parked.bottom <= 0.01, f'C not on the table, lift down: {parked}'
        forward, aside = arm.ahead(parked)
        _near(forward, width / 2.0, 0.02, 'C against the plate', parked)
        _near(aside, gripper.column_y, 0.02, 'C at the left column', parked)
        carry = positions[gripper.lift].positions['carry']
        arm.move(gripper.lift, 'carry')
        arm.settle()
        carried = arm.stone(high)
        _near(carried.bottom, carry, 0.006, 'C raised by the lift', carried)
        before = arm.robot()
        assert arm.travel(-0.1) == MotionOutcome.SUCCEEDED
        after = arm.robot()
        backed = math.hypot(after.x - before.x, after.y - before.y)
        assert backed > 0.08, f'the robot only backed {backed:.3f} m'
        followed = arm.stone(high)
        _near(math.hypot(followed.x - carried.x, followed.y - carried.y), backed, 0.01,
              'C following the robot', followed)
        assert followed.tilt <= STANDING_DEGREES, f'C tilted while carried: {followed}'

        # The middle stone, B, set down standing on its own, beside C: the
        # robot drives up until C touches what is left of the stack.
        clear = arm.ahead(arm.stone(middle))[0] - arm.ahead(followed)[0] - width
        assert arm.travel(clear - 0.003, contact=True) == MotionOutcome.SUCCEEDED
        arm.move(head.x, 'out')
        arm.move(head.z, 'middle')
        arm.settle()
        _take(arm, middle, 'middle_lifted', width)
        _roll_upright(arm, middle)
        arm.move(head.z, 'middle')
        arm.move(head.y, 'centre')
        arm.settle()
        arm.move(head.x, 'flush')
        arm.settle()
        arm.move(head.z, 'stand')
        arm.settle()
        held = arm.stone(middle)
        assert held.tilt <= STANDING_DEGREES, f'B tilted before it is set down: {held}'
        arm.release(head.vacuum)
        arm.settle()
        assert arm.travel(-0.1) == MotionOutcome.SUCCEEDED
        time.sleep(1.0)
        set_down = arm.stone(middle)
        assert set_down.tilt <= STANDING_DEGREES, f'B fell over after the head left: {set_down}'
        assert -0.004 <= set_down.bottom <= 0.01, f'B not on the table: {set_down}'
        _, aside = arm.ahead(set_down)
        assert abs(aside) <= 0.03, f'B not at the centre: {set_down}'
        still = arm.stone(high)
        assert still.tilt <= STANDING_DEGREES, f'C fell over meanwhile: {still}'
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestHead(unittest.TestCase):
    """Take a stone with the head, stand it on end, park it, and set another down."""

    def test_the_head_stands_stones_on_end(self) -> None:
        run_head()
