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

"""Launch-testing entry point for the end-to-end start sequence."""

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

from start_calibration_runner import run_start_calibration  # noqa: E402


@launch_testing.parametrize('start_side', ['yellow', 'blue'])
def generate_test_description(start_side: str) -> LaunchDescription:
    """Spawn the robot near its table corner through the supported entry point."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'robot.launch.py')
        ),
        launch_arguments={
            'gui': 'false',
            'start_side': start_side,
            'placement': 'corner',
            # Fixed per colour so a CI failure can be replayed; the draw is
            # still an arbitrary point of the envelope, not the nominal pose.
            'placement_seed': f'start-calibration-{start_side}',
            # The Graal stands in the throne room the whole time: from the
            # north corner, the sequence never crosses it.
            'grail': 'true',
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestStartCalibration(unittest.TestCase):
    """Calibrate from a hand placement, rerun, and park in the zone each time."""

    def test_sequence(self, start_side: str) -> None:
        run_start_calibration(start_side)
