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

"""Tests for the pure pose-declaration logic of the simulation HAL."""

import math

from galileo_config.geometry import compose_pose, Pose
from galileo_hal_sim.initialization import declaration_error, declared_map_from_odom
import pytest

LENGTH = 3.0
WIDTH = 2.0


def test_a_hand_placed_robot_against_the_edge_is_accepted() -> None:
    """The reference point, not the turning circle, must be on the table."""
    assert declaration_error(Pose(0.125, 0.86, 0.0), (0.02, 0.02, 0.05), LENGTH, WIDTH) is None


@pytest.mark.parametrize('pose', [
    Pose(-0.01, 1.0, 0.0),
    Pose(1.0, 2.5, 0.0),
    Pose(math.nan, 1.0, 0.0),
    Pose(1.0, 1.0, math.inf),
])
def test_a_pose_off_the_table_is_rejected(pose: Pose) -> None:
    assert declaration_error(pose, (0.0, 0.0, 0.0), LENGTH, WIDTH) is not None


@pytest.mark.parametrize('bounds', [(-0.01, 0.0, 0.0), (0.0, math.nan, 0.0), (0.0, 0.0, math.inf)])
def test_unusable_error_bounds_are_rejected(bounds: tuple) -> None:
    assert declaration_error(Pose(1.0, 1.0, 0.0), bounds, LENGTH, WIDTH) is not None


def test_declaration_rewrites_only_the_table_correction() -> None:
    """The current local estimate composes exactly into the declared pose."""
    odom_from_base = Pose(0.4, -0.2, 0.7)
    declared = Pose(0.125, 0.86, 0.0)
    correction = declared_map_from_odom(declared, odom_from_base)
    result = compose_pose(correction, odom_from_base)
    assert math.isclose(result.x, declared.x, abs_tol=1e-12)
    assert math.isclose(result.y, declared.y, abs_tol=1e-12)
    assert math.isclose(result.theta, declared.theta, abs_tol=1e-12)
