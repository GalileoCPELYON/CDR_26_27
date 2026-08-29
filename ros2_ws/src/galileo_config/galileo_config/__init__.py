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

"""Versioned configuration loading for the Galileo robot."""

from galileo_config.configuration import (
    FieldConfig,
    installed_config_paths,
    load_project_config,
    ProjectConfig,
    RobotConfig,
)
from galileo_config.geometry import normalize_angle, Pose, yaw_from_quaternion
from galileo_config.walls import ContactAxis, Wall, wall_contact, WallContact

__all__ = [
    'ContactAxis',
    'FieldConfig',
    'Pose',
    'ProjectConfig',
    'RobotConfig',
    'Wall',
    'WallContact',
    'installed_config_paths',
    'load_project_config',
    'normalize_angle',
    'wall_contact',
    'yaw_from_quaternion',
]
