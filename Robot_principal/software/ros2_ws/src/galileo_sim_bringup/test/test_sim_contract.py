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

"""Launch-testing entry point for the complete headless simulation contract."""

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

from sim_contract_runner import run_simulation_contract  # noqa: E402
from simulation_probe import ODOMETRY_STRESS  # noqa: E402


@launch_testing.parametrize('start_side', ['yellow', 'blue'])
def generate_test_description(start_side: str) -> LaunchDescription:
    """Launch the supported simulation entry point before active tests."""
    share = get_package_share_directory('galileo_sim_bringup')
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'robot.launch.py')
        ),
        # The contract kills the HAL on purpose to prove the watchdog stops the
        # robot, so this run opts out of the production critical-exit handler.
        launch_arguments={
            'gui': 'false',
            'hal_critical': 'false',
            'start_side': start_side,
            **ODOMETRY_STRESS,
        }.items(),
    )
    return LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestSimulationContract(unittest.TestCase):
    """Exercise the complete public and below-HAL simulation contract."""

    def test_contract(self, start_side: str) -> None:
        run_simulation_contract(start_side)
