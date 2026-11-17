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

"""A stack straight ahead is a landmark on one table axis (ADR-066)."""

import math

from galileo_config import installed_config_paths, load_project_config
from galileo_config.field_map import Rectangle
from galileo_config.geometry import Pose
from galileo_config.landmarks import stack_face_ahead
from galileo_config.walls import ContactAxis
import pytest

# A quarry against the south edge, lying along x, and one turned a quarter.
SOUTH = Rectangle((0.75, 0.055), (0.32, 0.11), 0.0)
TURNED = Rectangle((1.245, 0.5), (0.32, 0.11), math.pi / 2.0)


def test_the_face_ahead_measures_one_axis() -> None:
    face = stack_face_ahead(Pose(0.75, 0.31, -math.pi / 2.0), [SOUTH, TURNED], 0.1, 0.5, 0.02)
    assert face is not None
    assert face.axis is ContactAxis.Y
    assert face.coordinate == pytest.approx(0.11)
    assert face.direction == -1.0
    assert face.distance == pytest.approx(0.20)


def test_a_turned_stack_shows_its_narrow_face_along_x() -> None:
    face = stack_face_ahead(Pose(1.0, 0.5, 0.0), [SOUTH, TURNED], 0.1, 0.5, 0.02)
    assert face is not None and face.axis is ContactAxis.X
    assert face.coordinate == pytest.approx(1.19)
    assert face.direction == 1.0


def test_no_face_askew_beside_or_behind() -> None:
    # Askew beyond the window, beside the stack, out of reach, behind.
    assert stack_face_ahead(Pose(0.75, 0.31, -1.3), [SOUTH], 0.1, 0.5, 0.02) is None
    assert stack_face_ahead(Pose(0.92, 0.31, -math.pi / 2.0), [SOUTH], 0.1, 0.5, 0.02) is None
    assert stack_face_ahead(Pose(0.75, 0.9, -math.pi / 2.0), [SOUTH], 0.1, 0.5, 0.02) is None
    assert stack_face_ahead(Pose(0.75, 0.31, math.pi / 2.0), [SOUTH], 0.1, 0.5, 0.02) is None


def test_every_quarry_approach_of_the_walls_theme_has_a_face() -> None:
    config = load_project_config(*installed_config_paths())
    stacks = config.field.game_map.stone_groups
    parameters = config.landmark_parameters()
    assert len(parameters['landmarks.x']) == len(stacks)
    gripper = config.robot.gripper
    assert gripper is not None
    assert parameters['landmarks.tolerance'] == pytest.approx(
        gripper.tof.accuracy + config.field.game_map.placement_tolerance)
    # The south outer quarry, from its approach place.
    face = stack_face_ahead(Pose(0.75, 0.31, -math.pi / 2.0), stacks, 0.1, 0.5, 0.02)
    assert face is not None and face.coordinate == pytest.approx(0.11)
