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

from typing import Any, List

from galileo_config.geometry import normalize_angle, Pose, yaw_from_quaternion
from galileo_config.walls import ContactAxis, Wall, wall_contact, WallContact

# Loading configuration needs ament, PyYAML and jsonschema; planar geometry and
# wall maths need nothing at all. Importing the loader eagerly here dragged all
# three into every consumer of the pure domain maths — including the calibration
# tools and the CAN catalog codegen, which run outside a sourced workspace. These
# names are therefore resolved on first access.
_LAZY_CONFIGURATION_NAMES = frozenset(
    {
        'ActuatorConfig',
        'FieldConfig',
        'ProjectConfig',
        'RobotConfig',
        'installed_config_paths',
        'load_project_config',
    }
)

__all__ = [
    'ActuatorConfig',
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


def __getattr__(name: str) -> Any:
    """Resolve the configuration-loading names only when they are used."""
    if name in _LAZY_CONFIGURATION_NAMES:
        from galileo_config import configuration

        return getattr(configuration, name)
    raise AttributeError(f'module {__name__!r} has no attribute {name!r}')


def __dir__() -> List[str]:
    """Expose the lazy names to introspection and tab completion."""
    return sorted(__all__)
