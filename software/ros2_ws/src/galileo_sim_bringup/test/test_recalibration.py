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

"""Gazebo acceptance of mid-game recalibrations: the robot's own edge, then one stopped short."""

import os
from pathlib import Path
import subprocess
import sys
import unittest

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config, Wall
from galileo_hal_contract_tests import wait_goal
from galileo_interfaces.action import RecalibrateAt
from galileo_interfaces.msg import MotionOutcome
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient

sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import believed_pose, SimulationProbe, true_pose  # noqa: E402


# A place like the walls theme's courtyard_recalibration, its back to the
# west wall, north enough that the panel clears the robot docked at the start.
APPROACH = (0.40, 1.45, 0.0)
# A flat panel standing in for an opponent's flank 6 cm off the west wall:
# both rear switches press on it about 10 cm early, which the board still
# takes for the wall (its window is 0.18 m) but which lies far outside the
# published envelope (ADR-065).
PANEL_SIZE = (0.04, 0.30, 0.40)
PANEL = (0.08, 1.45)
# Whatever the restored envelope, a kept false contact would be ~10 cm off.
RESTORED_ERROR = 0.05


def generate_test_description() -> LaunchDescription:
    """Launch the supported entry point, robot at its yellow start."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
        launch_arguments={'gui': 'false', 'start_side': 'yellow'}.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


def _spawn_panel() -> None:
    geometry = '<box><size>{} {} {}</size></box>'.format(*PANEL_SIZE)
    panel = (
        '<sdf version="1.10"><model name="false_wall"><static>true</static>'
        f'<link name="link"><collision name="collision"><geometry>{geometry}</geometry>'
        f'</collision><visual name="visual"><geometry>{geometry}</geometry></visual>'
        '</link></model></sdf>'
    )
    subprocess.run(
        [
            'ros2', 'run', 'ros_gz_sim', 'create', '-world', 'table', '-string', panel,
            '-name', 'false_wall', '-x', str(PANEL[0]), '-y', str(PANEL[1]),
            '-z', str(PANEL_SIZE[2] / 2.0),
        ],
        check=True, capture_output=True, text=True, timeout=10.0,
    )


def dock_the_nearest_edge(probe: SimulationProbe, recalibrate: ActionClient) -> None:
    """From the yellow start, the robot chooses the west edge, a few cm away (ADR-055)."""
    docked: list[int] = []

    def feedback(message: RecalibrateAt.Impl.FeedbackMessage) -> None:
        if message.feedback.step == RecalibrateAt.Feedback.STEP_DOCK:
            docked.append(message.feedback.wall)

    goal = RecalibrateAt.Goal()
    goal.mode = RecalibrateAt.Goal.MODE_NEAREST_WALL
    handle = wait_goal(
        probe, recalibrate.send_goal_async(goal, feedback_callback=feedback), timeout=5.0)
    assert handle.accepted
    result = wait_goal(probe, handle.get_result_async(), timeout=60.0).result
    assert result.outcome.code == MotionOutcome.SUCCEEDED, (
        result.outcome.code, result.outcome.detail)
    assert docked == [int(Wall.WEST)], docked
    probe.wait_for(
        lambda: probe.localization is not None
        and probe.localization.correction_revision >= result.correction_revision,
        5.0, 'the corrected estimate',
    )
    state = probe.localization
    assert state is not None and state.valid
    believed, truth = believed_pose(probe), true_pose(probe)
    error = abs(believed.x - truth.x)
    assert error <= state.error_bound_x + 0.01, (error, state.error_bound_x)


def run_recalibrations() -> None:
    config = load_project_config(*installed_config_paths())
    rclpy.init()
    probe = SimulationProbe(config.field.start_pose('yellow'))
    try:
        recalibrate = ActionClient(probe, RecalibrateAt, 'localization/recalibrate')
        assert recalibrate.wait_for_server(timeout_sec=40.0)
        probe.wait_for(
            lambda: probe.localization is not None and probe.true_pose is not None,
            10.0, 'the estimate and the truth',
        )
        dock_the_nearest_edge(probe, recalibrate)
        _spawn_panel()
        goal = RecalibrateAt.Goal()
        goal.mode = RecalibrateAt.Goal.MODE_AT_PLACE
        goal.approach.x, goal.approach.y, goal.approach.theta = APPROACH
        goal.wall = int(Wall.WEST)
        handle = wait_goal(probe, recalibrate.send_goal_async(goal), timeout=5.0)
        assert handle.accepted
        result = wait_goal(probe, handle.get_result_async(), timeout=90.0).result
        assert result.outcome.code == MotionOutcome.CALIBRATION_INCONSISTENT, (
            result.outcome.code, result.outcome.detail,
        )
        assert 'restored' in result.outcome.detail
        probe.wait_for(
            lambda: probe.localization is not None
            and probe.localization.correction_revision >= result.correction_revision,
            5.0, 'the restored estimate',
        )
        # The false correction was undone: the estimate still matches the
        # truth within its envelope, far from the ~10 cm the panel implied.
        state = probe.localization
        assert state is not None and state.valid
        believed, truth = believed_pose(probe), true_pose(probe)
        error = abs(believed.x - truth.x)
        assert error <= state.error_bound_x + 0.01, (error, state.error_bound_x)
        assert error < RESTORED_ERROR, f'estimate {believed} kept the false contact ({truth})'
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


class TestRecalibration(unittest.TestCase):
    """Dock the edge the robot chooses, then west with a panel in the way."""

    def test_the_nearest_edge_then_a_false_contact_undone(self) -> None:
        run_recalibrations()
