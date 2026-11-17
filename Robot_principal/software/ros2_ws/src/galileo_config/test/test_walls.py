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

"""Tests for the shared wall-contact geometry of the recalibration."""

import math
from pathlib import Path

from galileo_config import (
    installed_config_paths,
    load_project_config,
    normalize_angle,
    Pose,
)
from galileo_config.walls import ContactAxis, Wall, wall_contact
from galileo_interfaces.action import Recalibrate
import pytest
import yaml  # type: ignore[import-untyped]


def test_wall_constants_match_the_published_action() -> None:
    """Pin the shared enumeration to the wire constants of the contract."""
    goal = Recalibrate.Goal
    assert Wall.NORTH == goal.WALL_NORTH
    assert Wall.SOUTH == goal.WALL_SOUTH
    assert Wall.EAST == goal.WALL_EAST
    assert Wall.WEST == goal.WALL_WEST


def test_each_wall_pins_one_axis_and_the_heading_back_to_it() -> None:
    """A flush rear contact fixes where the robot centre sits and where it looks (ADR-065)."""
    contacts = {
        wall: wall_contact(3.0, 2.0, wall, 0.125) for wall in Wall
    }

    assert contacts[Wall.WEST].axis is ContactAxis.X
    assert math.isclose(contacts[Wall.WEST].coordinate, 0.125)
    assert math.isclose(contacts[Wall.WEST].heading, 0.0)

    assert contacts[Wall.EAST].axis is ContactAxis.X
    assert math.isclose(contacts[Wall.EAST].coordinate, 2.875)
    assert math.isclose(contacts[Wall.EAST].heading, math.pi)

    assert contacts[Wall.SOUTH].axis is ContactAxis.Y
    assert math.isclose(contacts[Wall.SOUTH].coordinate, 0.125)
    assert math.isclose(contacts[Wall.SOUTH].heading, math.pi / 2.0)

    assert contacts[Wall.NORTH].axis is ContactAxis.Y
    assert math.isclose(contacts[Wall.NORTH].coordinate, 1.875)
    assert math.isclose(contacts[Wall.NORTH].heading, -math.pi / 2.0)
    # The robot backs into the wall: it pushes opposite its heading.
    for contact in contacts.values():
        assert math.isclose(math.cos(contact.push), -math.cos(contact.heading), abs_tol=1e-12)
        assert math.isclose(math.sin(contact.push), -math.sin(contact.heading), abs_tol=1e-12)


def test_a_contact_never_claims_to_know_the_tangential_coordinate() -> None:
    """The wall says nothing about where along it the robot stands."""
    contact = wall_contact(3.0, 2.0, Wall.WEST, 0.125)
    corrected = contact.corrected(Pose(0.4, 1.234, 0.1))

    assert math.isclose(corrected.x, 0.125)
    assert corrected.y == 1.234
    assert math.isclose(corrected.theta, 0.0)


def test_remaining_approach_measures_travel_toward_the_wall_only() -> None:
    """Approaching means backing toward the wall, never moving away from it."""
    west = wall_contact(3.0, 2.0, Wall.WEST, 0.125)
    east = wall_contact(3.0, 2.0, Wall.EAST, 0.125)
    north = wall_contact(3.0, 2.0, Wall.NORTH, 0.125)
    south = wall_contact(3.0, 2.0, Wall.SOUTH, 0.125)

    assert math.isclose(west.remaining_approach(Pose(0.6, 1.0, 0.0)), 0.475)
    assert math.isclose(east.remaining_approach(Pose(0.6, 1.0, 0.0)), 2.275)
    assert math.isclose(north.remaining_approach(Pose(0.6, 1.0, 0.0)), 0.875)
    assert math.isclose(south.remaining_approach(Pose(0.6, 1.0, 0.0)), 0.875)
    # An estimate that already sits past the contact still owes a push.
    assert west.remaining_approach(Pose(0.05, 1.0, 0.0)) == 0.0


def test_mirrored_walls_follow_the_colour_symmetry() -> None:
    """Only the axis crossed by the symmetry plane swaps."""
    assert Wall.EAST.mirrored() is Wall.WEST
    assert Wall.WEST.mirrored() is Wall.EAST
    assert Wall.NORTH.mirrored() is Wall.NORTH
    assert Wall.SOUTH.mirrored() is Wall.SOUTH


def test_a_mirrored_contact_is_the_contact_of_the_mirrored_wall() -> None:
    """Colour symmetry holds for recalibration, not only for start poses."""
    config = load_project_config(*installed_config_paths())
    field = config.field
    offset = config.robot.dock_offset
    contact = field.wall_contact(Wall.WEST, offset)
    mirrored = field.wall_contact(Wall.WEST.mirrored(), offset)

    docked = Pose(contact.coordinate, 0.8, contact.heading)
    expected = field.mirror(docked)

    assert math.isclose(mirrored.coordinate, expected.x)
    assert math.isclose(
        normalize_angle(mirrored.heading - expected.theta),
        0.0,
        abs_tol=1e-12,
    )


def test_the_docking_face_is_the_rear_face_of_the_authoritative_footprint() -> None:
    config = load_project_config(*installed_config_paths())
    footprint = config.robot.footprint

    assert math.isclose(
        config.robot.dock_offset,
        footprint['length_x'] - footprint['front_contact_offset'],
    )
    assert config.hal_parameters('yellow')['robot.dock_offset'] == (
        config.robot.dock_offset
    )


def test_a_negative_dock_offset_is_rejected() -> None:
    with pytest.raises(ValueError, match='dock_offset must be finite'):
        wall_contact(3.0, 2.0, Wall.WEST, -0.1)


def test_the_chassis_must_be_able_to_touch_the_borders(tmp_path: Path) -> None:
    """A robot riding above the edge could never square against it."""
    field_path, robot_path = installed_config_paths()
    with open(robot_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    with open(field_path, encoding='utf-8') as stream:
        field_document = yaml.safe_load(stream)
    radius = field_document['field']['border_height_z'] + 0.01
    document['robot']['footprint']['ground_clearance'] = radius
    invalid_path = tmp_path / 'invalid_robot.yaml'
    invalid_path.write_text(yaml.safe_dump(document), encoding='utf-8')

    with pytest.raises(ValueError, match='must overlap the table borders'):
        load_project_config(field_path, str(invalid_path))
