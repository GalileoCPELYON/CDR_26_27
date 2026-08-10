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

"""Semantic validation for configuration-generated Gazebo assets."""

import os
from pathlib import Path
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
import xacro


def test_authoritative_config_generates_valid_models() -> None:
    config = load_project_config(*installed_config_paths())
    simulation_share = get_package_share_directory('galileo_simulation')
    description_share = get_package_share_directory('galileo_description')
    world = xacro.process_file(
        os.path.join(simulation_share, 'worlds', 'table.sdf'),
        mappings=config.world_xacro_mappings(headless=True),
    )
    robot = xacro.process_file(
        os.path.join(description_share, 'urdf', 'galileo.urdf.xacro'),
        mappings=config.robot_xacro_mappings(),
    )

    with tempfile.TemporaryDirectory(prefix='galileo_asset_validation_') as temp:
        world_path = Path(temp, 'table.sdf')
        robot_path = Path(temp, 'galileo.urdf')
        world_path.write_text(world.toxml(), encoding='utf-8')
        robot_path.write_text(robot.toxml(), encoding='utf-8')
        for asset in (world_path, robot_path):
            subprocess.run(
                ['gz', 'sdf', '-k', str(asset)],
                check=True,
                capture_output=True,
                text=True,
                timeout=10.0,
            )
