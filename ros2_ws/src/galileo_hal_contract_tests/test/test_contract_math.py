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

"""Unit tests for backend-neutral contract helpers."""

import math

from galileo_config.geometry import normalize_angle, Pose
from galileo_config.walls import ContactAxis, Wall, wall_contact
from galileo_hal_contract_tests.contract import (
    _angle_error,
    _compose,
    _normalize_angle,
    _remaining_approach,
    _wall_contact,
)
from galileo_interfaces.action import Recalibrate


def test_probe_angle_convention_matches_the_shared_definition() -> None:
    """Pin the black-box helper to the one definition used by the backends."""
    for step in range(-40, 41):
        angle = step * math.pi / 8.0
        assert math.isclose(
            _normalize_angle(angle),
            normalize_angle(angle),
            abs_tol=1e-12,
        )


def test_compose_rotated_transform() -> None:
    """Compose planar transforms with rotation and normalized heading."""
    pose = _compose((1.0, 2.0, math.pi / 2.0), (0.5, 0.0, math.pi))

    assert math.isclose(pose[0], 1.0, abs_tol=1e-9)
    assert math.isclose(pose[1], 2.5, abs_tol=1e-9)
    assert math.isclose(pose[2], -math.pi / 2.0, abs_tol=1e-9)


def test_angle_error_wraps_at_pi() -> None:
    """Measure the shortest signed angular distance across the wrap point."""
    error = _angle_error(-math.pi + 0.1, math.pi - 0.1)

    assert math.isclose(error, 0.2, abs_tol=1e-9)


def test_probe_wall_geometry_matches_the_shared_definition() -> None:
    """Pin the black-box wall expectations to the one domain definition."""
    geometry = {'length_x': 3.0, 'width_y': 2.0, 'bumper_offset': 0.125}
    constants = {
        Wall.NORTH: Recalibrate.Goal.WALL_NORTH,
        Wall.SOUTH: Recalibrate.Goal.WALL_SOUTH,
        Wall.EAST: Recalibrate.Goal.WALL_EAST,
        Wall.WEST: Recalibrate.Goal.WALL_WEST,
    }

    for wall, constant in constants.items():
        expected = wall_contact(
            geometry['length_x'],
            geometry['width_y'],
            wall,
            geometry['bumper_offset'],
        )
        axis, coordinate, heading = _wall_contact(constant, geometry)

        assert axis == (0 if expected.axis is ContactAxis.X else 1)
        assert math.isclose(coordinate, expected.coordinate, abs_tol=1e-12)
        assert math.isclose(heading, expected.heading, abs_tol=1e-12)


def test_probe_approach_distance_matches_the_shared_definition() -> None:
    """The probe and the backends must agree on what is still to be driven."""
    geometry = {'length_x': 3.0, 'width_y': 2.0, 'bumper_offset': 0.125}
    samples = ((0.6, 1.0, 0.0), (0.05, 0.05, 1.0), (2.9, 1.95, -2.0))
    constants = (
        Recalibrate.Goal.WALL_NORTH,
        Recalibrate.Goal.WALL_SOUTH,
        Recalibrate.Goal.WALL_EAST,
        Recalibrate.Goal.WALL_WEST,
    )

    for sample in samples:
        for constant in constants:
            expected = wall_contact(
                geometry['length_x'],
                geometry['width_y'],
                Wall(constant),
                geometry['bumper_offset'],
            ).remaining_approach(Pose(*sample))

            assert math.isclose(
                _remaining_approach(sample, _wall_contact(constant, geometry)),
                expected,
                abs_tol=1e-12,
            )
