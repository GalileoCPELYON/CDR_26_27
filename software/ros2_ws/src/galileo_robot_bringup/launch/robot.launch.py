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

"""Future hardware bringup which fails honestly until the motor firmware speaks the catalogue."""

from launch import LaunchDescription


def generate_launch_description() -> LaunchDescription:
    """Reject hardware bringup until its required safety contract is complete."""
    raise RuntimeError(
        'galileo_robot_bringup is unavailable: the motor firmware does not speak the '
        'CAN catalogue yet, and the CAN backend and hardware safety contract have not '
        'been validated on the robot'
    )
