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

"""Launch-testing entry point for the end-to-end waypoint routine."""

import os
from pathlib import Path
import sys
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions

# The runners are not installed modules, so put their own directory on the
# path rather than relying on whatever PYTHONPATH the caller happens to have.
sys.path.insert(0, str(Path(__file__).parent))

from simulation_probe import ODOMETRY_STRESS  # noqa: E402
from waypoint_routine_runner import run_waypoint_routine  # noqa: E402


@launch_testing.parametrize(
    'start_side,recalibrate',
    [
        ('yellow', False),
        ('yellow', True),
        ('blue', False),
        ('blue', True),
    ],
)
def generate_test_description(
    start_side: str,
    recalibrate: bool,
) -> LaunchDescription:
    """Launch the supported simulation entry point before active tests."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'robot.launch.py')
        ),
        launch_arguments={
            'gui': 'false',
            'start_side': start_side,
            **ODOMETRY_STRESS,
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestWaypointRoutine(unittest.TestCase):
    """Drive a waypoint routine that only a wall contact can complete."""

    def test_routine(self, start_side: str, recalibrate: bool) -> None:
        run_waypoint_routine(start_side, recalibrate)
