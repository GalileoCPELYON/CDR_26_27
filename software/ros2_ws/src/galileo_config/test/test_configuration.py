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

"""Tests for authoritative configuration loading and generated symmetry."""

from dataclasses import replace
import math
from pathlib import Path
import subprocess
import sys
from types import MappingProxyType
from typing import Any

from galileo_config import installed_config_paths, load_project_config, Wall
import pytest
import yaml  # type: ignore[import-untyped]


def test_planar_geometry_imports_without_the_configuration_stack() -> None:
    """The pure domain maths must stay usable outside a sourced workspace."""
    # The calibration tools and the CAN catalog codegen consume this geometry
    # without ament, PyYAML or jsonschema. A re-export in __init__ that loads
    # the configuration module eagerly drags all three back in, silently, for
    # every consumer. The probe measures what the import *adds*, not what the
    # interpreter already holds: a dev machine, a Mac container and the Pi do
    # not start Python with the same site hooks.
    probe = (
        'import sys;'
        'before = set(sys.modules);'
        'import galileo_config.geometry;'
        'import galileo_config.walls;'
        'added = set(sys.modules) - before;'
        "assert not [name for name in added if name.split('.')[0] in "
        "{'jsonschema', 'yaml', 'ament_index_python'}], sorted(added);"
        "assert 'galileo_config.configuration' not in added, sorted(added)"
    )
    subprocess.run([sys.executable, '-c', probe], check=True, timeout=120)


def test_the_configuration_loader_is_still_reachable_from_the_package() -> None:
    """Laziness may not cost the launches their documented import."""
    import galileo_config

    assert galileo_config.load_project_config is load_project_config
    assert 'load_project_config' in dir(galileo_config)
    with pytest.raises(AttributeError):
        getattr(galileo_config, 'no_such_name')


def test_installed_configuration_is_valid_and_blue_is_generated() -> None:
    field_path, robot_path = installed_config_paths()
    config = load_project_config(field_path, robot_path)
    yellow = config.field.start_pose('yellow')
    blue = config.field.start_pose('blue')

    assert math.isclose(yellow.x + blue.x, 2.0 * config.field.symmetry_axis_x)
    assert blue.y == yellow.y
    assert math.isclose(blue.theta, math.pi)
    assert config.match_parameters() == {'match.duration': 100.0}


def test_hal_parameters_contain_only_backend_neutral_values() -> None:
    config = load_project_config(*installed_config_paths())
    parameters = config.hal_parameters('yellow')

    assert parameters['field.length_x'] == 3.0
    assert 'robot.footprint_radius' not in parameters
    assert parameters['footprint.empty.x'] == [x for x, _ in config.robot.empty_footprint.vertices]
    assert parameters['load.vacuums'] == [
        'vacuum_low_left', 'vacuum_low_right', 'vacuum_high_left', 'vacuum_high_right',
        'head_vacuum']
    assert parameters['start_pose.x'] == 0.25


def test_a_held_stone_lies_across_the_plate_and_widens_the_turn() -> None:
    """ADR-047, ADR-059: a stone deep and a stone long, a standing one off its column."""
    config = load_project_config(*installed_config_paths())
    robot, loaded = config.robot, config.loaded_footprint
    gripper = robot.gripper
    assert gripper is not None
    length, width, _ = config.field.game_map.initial_objects[0].size
    assert loaded.front == pytest.approx(robot.bumper_offset + gripper.cup_reach + width)
    # A stone standing on a column overhangs more than one lying across.
    assert gripper.column_y + width / 2.0 > length / 2.0
    assert loaded.half_width == pytest.approx(gripper.column_y + width / 2.0)
    assert loaded.half_width == pytest.approx(0.175)
    assert loaded.rear == pytest.approx(robot.rear_reach)
    assert loaded.contains(robot.empty_footprint)
    assert robot.footprint_radius == pytest.approx(0.195, abs=1e-3)
    assert loaded.radius == pytest.approx(math.hypot(0.245, 0.175))
    assert config.turning_radius(True) == loaded.radius


def test_a_stone_held_by_the_head_out_reaches_ahead_of_the_others() -> None:
    """ADR-059: the loaded footprint, as far ahead as the head slides out."""
    config = load_project_config(*installed_config_paths())
    robot, loaded, reaching = config.robot, config.loaded_footprint, config.reaching_footprint
    gripper = robot.gripper
    assert gripper is not None
    out = robot.actuators[gripper.head.x].positions['out']
    _, width, _ = config.field.game_map.initial_objects[0].size
    assert reaching.front == pytest.approx(loaded.front + out)
    assert reaching.front == pytest.approx(
        robot.bumper_offset + gripper.cup_reach + out + width)
    assert (reaching.half_width, reaching.rear) == (loaded.half_width, loaded.rear)
    assert reaching.contains(loaded)


def test_without_a_gripper_nothing_widens_the_robot() -> None:
    config = load_project_config(*installed_config_paths())
    bare = replace(config, robot=replace(config.robot, gripper=None))
    assert bare.loaded_footprint == bare.reaching_footprint == bare.robot.empty_footprint
    assert not {'load.vacuums', 'load.reach', 'footprint.reaching.x'} & set(
        bare.load_parameters())


def test_carrying_caps_lower_the_drive() -> None:
    config = load_project_config(*installed_config_paths())
    parameters = config.load_parameters()
    gripper = config.robot.gripper
    assert gripper is not None
    assert [parameters[f'carrying.{name}'] for name in (
        'linear_speed', 'angular_speed', 'linear_acceleration', 'angular_acceleration',
    )] == list(gripper.carrying.values)
    for name, footprint in (('loaded', config.loaded_footprint),
                            ('reaching', config.reaching_footprint)):
        assert parameters[f'footprint.{name}.x'] == [x for x, _ in footprint.vertices]
        assert parameters[f'footprint.{name}.y'] == [y for _, y in footprint.vertices]


def test_the_head_slide_tells_the_hal_whether_a_stone_reaches() -> None:
    """ADR-059: reaching once the measured head_x is past half of its out position."""
    config = load_project_config(*installed_config_paths())
    parameters = config.load_parameters()
    assert parameters['load.reach'] == 'head_x'
    assert parameters['load.reach_threshold'] == pytest.approx(0.06)


def test_a_wall_place_must_hold_the_carried_stack(tmp_path: Path) -> None:
    """A place where stones are put is reached with them on the plate (ADR-047)."""
    config = load_project_config(*installed_config_paths())
    points = tmp_path / 'points.yaml'
    for x, theta, refused in ((0.24, -1.5708, False), (0.24, 3.1416, True)):
        points.write_text(yaml.safe_dump({'schema_version': 2, 'points': {
            'wall_south': {'x': x, 'y': 0.63, 'theta': theta, 'at': 'wall_south'}}}),
            encoding='utf-8')
        if refused:
            # Facing west, the stack would hang over the west edge.
            with pytest.raises(ValueError, match='stack over a table edge'):
                config.strategy_parameters(str(points))
        else:
            config.strategy_parameters(str(points))


def test_perception_sees_the_chassis_faces_around_its_reference_point() -> None:
    config = load_project_config(*installed_config_paths())
    parameters = config.perception_parameters()
    footprint = config.robot.empty_footprint

    # The body itself comes from robot/load (ADR-047), derived from these.
    assert not any(name.startswith('robot.') for name in parameters)
    assert math.isclose(footprint.front + footprint.rear, config.robot.footprint['length_x'])
    assert footprint.half_width == config.robot.footprint['width_y'] / 2.0
    assert parameters['lidar.yaw'] == config.robot.lidar['yaw']
    assert config.lidar_parameters()['lidar.samples'] == 500


def test_generated_model_mappings_keep_drive_and_odometry_distinct() -> None:
    config = load_project_config(*installed_config_paths())
    mappings = config.robot_xacro_mappings()

    assert float(mappings['wheel_separation']) == config.robot.drive[
        'wheel_separation'
    ]
    assert config.robot.odometry['wheel_separation'] != config.robot.drive[
        'wheel_separation'
    ]
    assert set(config.world_xacro_mappings()) == {
        'field_length_x',
        'field_width_y',
        'field_border_height_z',
        'headless',
        'lidar',
    }
    assert config.world_xacro_mappings()['headless'] == 'false'
    assert config.world_xacro_mappings()['lidar'] == 'false'
    assert config.world_xacro_mappings(lidar=True)['lidar'] == 'true'
    assert config.world_xacro_mappings(headless=True)['headless'] == 'true'


def test_loaded_configuration_is_deeply_immutable() -> None:
    config = load_project_config(*installed_config_paths())

    assert isinstance(config.robot.drive, MappingProxyType)
    with pytest.raises(TypeError):
        config.robot.drive['wheel_radius'] = 99.0  # type: ignore[index]


def test_wheels_sticking_out_of_the_footprint_are_refused(tmp_path: Path) -> None:
    _, robot_path = installed_config_paths()
    with open(robot_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    document['robot']['drive']['wheel_separation'] = 0.4
    document['robot']['drive']['wheel_width'] = 0.04
    changed_path = tmp_path / 'wide_robot.yaml'
    changed_path.write_text(yaml.safe_dump(document), encoding='utf-8')

    def clear_the_corner(field: Any) -> None:
        # A wider robot turns on a larger circle: the corner placement and the
        # first staging must move out with it, or loading rightly fails.
        calibration = field['start_calibration']
        calibration['placement']['x'] = calibration['placement']['y'] = 0.30
        calibration['contacts'][0]['staging']['x'] = 0.30
        calibration['contacts'][0]['staging']['y'] = 0.30

    # The footprint is the chassis box everyone turns and drives with: a
    # wheel beyond it would sweep what nobody checks.
    with pytest.raises(ValueError, match='wheels stick out'):
        load_project_config(_write_field(tmp_path, clear_the_corner), str(changed_path))


def test_the_motor_board_profiles_come_from_robot_yaml(tmp_path: Path) -> None:
    """The one source of the profiles the firmware compiles (ADR-057)."""
    field_path, robot_path = installed_config_paths()
    with open(robot_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    robot = load_project_config(field_path, robot_path).robot
    assert dict(robot.motion) == document['robot']['motion']
    assert dict(robot.docking) == document['robot']['docking']
    del document['robot']['docking']
    changed_path = tmp_path / 'changed_robot.yaml'
    changed_path.write_text(yaml.safe_dump(document), encoding='utf-8')
    with pytest.raises(ValueError, match='docking'):
        load_project_config(field_path, str(changed_path))


def test_the_robot_is_one_the_general_rules_homologate() -> None:
    """Chassis, emergency stop, beacon mast and the LiDAR in it (rules F.3, F.6)."""
    robot = load_project_config(*installed_config_paths()).robot
    rules = robot.rules
    assert 2 * (robot.footprint['length_x'] + robot.footprint['width_y']) <= 1.2
    assert robot.chassis_top <= rules['max_height'] == 0.35
    assert robot.chassis_top + robot.emergency_stop['height'] <= 0.375
    assert abs(robot.mast['top_z'] - 0.43) <= 0.005
    # The scan plane clears the 330 mm quarry stacks and stays under the
    # opponents' beacon supports, in the band the rules keep solid.
    assert 0.35 < robot.scan_height < 0.43
    assert robot.scan_height > 0.33 + 0.04
    assert robot.lidar['visual_length'] < 0.02


def test_the_gripper_serves_a_quarry_stack_within_the_rules() -> None:
    """Plate cups on the first and the last stone, the head on the middle one."""
    config = load_project_config(*installed_config_paths())
    robot, stones = config.robot, config.field.game_map.initial_objects
    gripper = robot.gripper
    assert gripper is not None
    length, width, height = stones[0].size
    assert [round(row.z / height - 0.5) for row in gripper.rows] == [0, 2]
    assert 2.0 * gripper.column_y + gripper.cup_diameter <= length
    assert gripper.column_y >= width
    lift = robot.actuators[gripper.lift]
    assert gripper.bottom_z + gripper.height_z + lift.maximum <= robot.rules['max_height']
    # A carried stack stays under 350 mm too.
    assert 3 * height + lift.positions['carry'] <= robot.rules['max_height']
    assert not any(robot.actuators[name].feedback for name in gripper.vacuums)
    assert all(robot.actuators[name].feedback for name in gripper.head.axes)
    assert round(robot.actuators[gripper.head.z].positions['middle'] / height - 0.5) == 1
    assert len(set(gripper.vacuums)) == 5


def test_the_head_and_the_plate_reach_the_urdf_as_mappings() -> None:
    config = load_project_config(*installed_config_paths())
    robot = config.robot
    gripper = robot.gripper
    assert gripper is not None
    mappings = config.robot_xacro_mappings()
    assert not {'gripper_cup_spacing', 'gripper_rows_vacuum'} & set(mappings)
    assert mappings['gripper_column_y'] == '0.12'
    assert mappings['gripper_rows_z'] == repr([row.z for row in gripper.rows])
    assert mappings['gripper_rows_left'] == repr(['vacuum_low_left', 'vacuum_high_left'])
    assert mappings['gripper_rows_right'] == repr(['vacuum_low_right', 'vacuum_high_right'])
    assert mappings['head_mass'] == '0.15'
    assert mappings['head_cup_spacing'] == '0.05'
    assert mappings['head_top_above_cups'] == '0.01'
    assert mappings['head_vacuum'] == 'head_vacuum'
    for axis in ('x', 'y', 'z', 'roll'):
        actuator = robot.actuators[f'head_{axis}']
        assert mappings[f'head_{axis}'] == f'head_{axis}'
        assert float(mappings[f'head_{axis}_min']) == actuator.minimum
        assert float(mappings[f'head_{axis}_max']) == actuator.maximum
        assert float(mappings[f'head_{axis}_speed']) == actuator.speed


@pytest.mark.parametrize('edit,problem', [
    (lambda r: r['robot']['footprint'].update(length_x=0.40), 'perimeter'),
    (lambda r: r['robot']['footprint'].update(height_z=0.34), 'chassis top'),
    (lambda r: r['robot']['emergency_stop'].update(height=0.05), 'too high'),
    (lambda r: r['robot']['emergency_stop'].update(diameter=0.015), 'too small'),
    (lambda r: r['robot']['mast'].update(top_z=0.44), '430'),
    (lambda r: r['robot']['mast'].update(side=0.12), 'section'),
    (lambda r: r['robot']['mast'].update(x=-0.095), 'on the chassis'),
    (lambda r: r['robot']['sensors']['lidar'].update(visual_length=0.03), 'opening'),
    (lambda r: r['robot']['sensors']['lidar'].update(z=0.40), 'below the beacon'),
    (lambda r: r['robot']['actuators']['lift'].update(max=0.06), 'raised plate top'),
])
def test_a_robot_outside_the_rules_is_refused(
    tmp_path: Path, edit: Any, problem: str,
) -> None:
    field_path, robot_path = installed_config_paths()
    document = yaml.safe_load(Path(robot_path).read_text(encoding='utf-8'))
    edit(document)
    path = tmp_path / 'robot.yaml'
    path.write_text(yaml.safe_dump(document), encoding='utf-8')
    with pytest.raises(ValueError, match=problem):
        load_project_config(field_path, str(path))


def _unmeasured(actuator: Any) -> None:
    actuator.update(feedback=False)
    actuator.pop('tolerance')


def _gripper_edit(edit: Any) -> Any:
    return lambda robot: edit(robot['gripper'], robot['actuators'])


@pytest.mark.parametrize('edit,problem', [
    (_gripper_edit(lambda g, a: g.update(depth_x=0.05)), 'front caster'),
    (_gripper_edit(lambda g, a: g.update(bottom_z=0.08)), 'table borders'),
    (_gripper_edit(lambda g, a: g.update(lift='nowhere')), 'lift .* not an actuator'),
    (_gripper_edit(lambda g, a: g.update(lift='vacuum_low_left')), 'measured'),
    (_gripper_edit(lambda g, a: g['rows'][0].update(z=0.12)), 'stone 1'),
    (_gripper_edit(lambda g, a: g['rows'][1].update(z=0.2)), 'stone 3'),
    (_gripper_edit(lambda g, a: g['rows'][1].update(z=0.31)), 'lie on the plate'),
    (_gripper_edit(lambda g, a: g.update(column_y=0.151)), 'fit on one stone'),
    (_gripper_edit(lambda g, a: g.update(column_y=0.145)), 'across the plate'),
    (_gripper_edit(lambda g, a: g.update(column_y=0.10)), 'side by side'),
    (_gripper_edit(lambda g, a: g['rows'][1].update(left='vacuum_low_left')), 'own vacuum'),
    (_gripper_edit(lambda g, a: g['head'].update(vacuum='vacuum_high_right')), 'own vacuum'),
    (_gripper_edit(lambda g, a: g['rows'][0].update(left='nowhere')), 'vacuum .* not an actuator'),
    (_gripper_edit(lambda g, a: a['vacuum_high_left'].update(max=2.0)), 'from 0 \\(off\\) to 1'),
    (_gripper_edit(lambda g, a: a['head_vacuum'].update(min=-1.0)), 'from 0 \\(off\\) to 1'),
    (_gripper_edit(lambda g, a: g['head'].update(y='nowhere')), 'head.y.* not an actuator'),
    (_gripper_edit(lambda g, a: _unmeasured(a['head_z'])), 'head.z.* measured'),
    (_gripper_edit(lambda g, a: a['head_x']['positions'].pop('out')), "head.x: no position 'out'"),
    (_gripper_edit(lambda g, a: a['head_x']['positions'].update(flush=0.001)), 'flush must be 0'),
    (_gripper_edit(lambda g, a: a['head_x']['positions'].update(out=0.1)), 'out must reach'),
    (_gripper_edit(lambda g, a: a['head_y']['positions'].update(centre=0.01)), 'centre must be 0'),
    (_gripper_edit(lambda g, a: a['head_y']['positions'].update(left=0.1)), 'plate columns'),
    (_gripper_edit(lambda g, a: a['head_y']['positions'].update(right=-0.1)), 'plate columns'),
    (_gripper_edit(lambda g, a: a['head_z']['positions'].update(middle=0.1)), 'middle stone'),
    (_gripper_edit(lambda g, a: a['head_z']['positions'].update(roll=0.16)), 'hit the table'),
    (_gripper_edit(lambda g, a: a['head_z']['positions'].update(roll=0.19)), 'upright.*pass'),
    (_gripper_edit(lambda g, a: a['head_z'].update(max=0.345)), 'highest cups'),
    (_gripper_edit(lambda g, a: g['head'].update(band_offset=0.005)), 'cup radius'),
    (_gripper_edit(lambda g, a: a['head_z']['positions'].update(band=0.02)), 'band must be'),
    (_gripper_edit(lambda g, a: a['head_z']['positions'].update(lintel=0.33)), 'lintel'),
    (_gripper_edit(lambda g, a: a['head_roll']['positions'].update(flat=0.1)), 'flat must be 0'),
    (_gripper_edit(lambda g, a: a['head_roll']['positions'].update(upright=1.0)), 'quarter turn'),
    (_gripper_edit(lambda g, a: g['head'].update(cup_spacing=0.1)), 'face of a stone'),
])
def test_a_gripper_that_cannot_serve_a_stack_is_refused(
    tmp_path: Path, edit: Any, problem: str,
) -> None:
    field_path, _ = installed_config_paths()
    with pytest.raises(ValueError, match=problem):
        load_project_config(field_path, _write_robot(tmp_path, edit))


def test_a_gripper_serves_stacks_of_three_stones(tmp_path: Path) -> None:
    field_path, robot_path = installed_config_paths()
    document = yaml.safe_load(Path(field_path).read_text(encoding='utf-8'))
    document['game_map']['stones_per_quarry'] = 2
    path = tmp_path / 'field.yaml'
    path.write_text(yaml.safe_dump(document), encoding='utf-8')
    with pytest.raises(ValueError, match='stacks of 3 stones, not 2'):
        load_project_config(str(path), robot_path)


def test_smaller_caster_uses_its_own_mounting_height(tmp_path: Path) -> None:
    """Different wheel radii are valid when mounting heights are derived."""
    field_path, robot_path = installed_config_paths()
    with open(robot_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    document['robot']['caster']['radius'] = (
        document['robot']['drive']['wheel_radius'] - 0.005
    )
    invalid_path = tmp_path / 'invalid_robot.yaml'
    invalid_path.write_text(yaml.safe_dump(document), encoding='utf-8')

    config = load_project_config(field_path, str(invalid_path))
    assert config.robot.caster['radius'] < config.robot.drive['wheel_radius']


def test_lidar_must_look_over_the_table_borders(tmp_path: Path) -> None:
    """Reject geometry that would make the LiDAR mistake walls for opponents."""
    field_path, robot_path = installed_config_paths()
    with open(field_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    document['field']['border_height_z'] = 1.0
    invalid_path = tmp_path / 'invalid_field.yaml'
    invalid_path.write_text(yaml.safe_dump(document), encoding='utf-8')

    with pytest.raises(ValueError, match='LiDAR must sit above'):
        load_project_config(str(invalid_path), robot_path)


def _write_robot(tmp_path: Path, edit: Any) -> str:
    _, robot_path = installed_config_paths()
    with open(robot_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    edit(document['robot'])
    path = tmp_path / 'robot.yaml'
    path.write_text(yaml.safe_dump(document), encoding='utf-8')
    return str(path)


def test_lidar_must_scan_over_its_own_chassis(tmp_path: Path) -> None:
    """A scan plane inside the body would report the robot as an obstacle."""
    field_path, _ = installed_config_paths()

    def raise_chassis(robot: Any) -> None:
        robot['footprint']['height_z'] = robot['sensors']['lidar']['z'] + 0.05

    with pytest.raises(ValueError, match='scan plane must clear the chassis'):
        load_project_config(field_path, _write_robot(tmp_path, raise_chassis))


@pytest.mark.parametrize('ranges', [(0.01, 12.0), (0.5, 0.2)])
def test_lidar_ranges_start_past_the_housing_and_are_ordered(
    tmp_path: Path, ranges: Any,
) -> None:
    field_path, _ = installed_config_paths()

    def set_ranges(robot: Any) -> None:
        robot['sensors']['lidar']['range_min'], robot['sensors']['lidar']['range_max'] = ranges

    with pytest.raises(ValueError, match='LiDAR ranges must start beyond'):
        load_project_config(field_path, _write_robot(tmp_path, set_ranges))


def test_lidar_beam_count_is_an_integer(tmp_path: Path) -> None:
    field_path, _ = installed_config_paths()

    def fractional_beams(robot: Any) -> None:
        robot['sensors']['lidar']['samples'] = 500.5

    with pytest.raises(ValueError, match='samples'):
        load_project_config(field_path, _write_robot(tmp_path, fractional_beams))


def test_nonfinite_yaml_value_is_rejected(tmp_path: Path) -> None:
    field_path, robot_path = installed_config_paths()
    with open(field_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    document['field']['length_x'] = math.nan
    invalid_path = tmp_path / 'invalid_field.yaml'
    invalid_path.write_text(yaml.safe_dump(document), encoding='utf-8')

    with pytest.raises(ValueError, match='must be finite'):
        load_project_config(str(invalid_path), robot_path)


def _write_field(tmp_path: Path, edit: Any) -> str:
    field_path, _ = installed_config_paths()
    with open(field_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    edit(document)
    changed_path = tmp_path / 'changed_field.yaml'
    changed_path.write_text(yaml.safe_dump(document), encoding='utf-8')
    return str(changed_path)


def test_corner_placement_must_leave_room_to_turn(tmp_path: Path) -> None:
    """The first contact starts with a turn on the spot, next to two walls."""
    def edit(document: Any) -> None:
        document['start_calibration']['placement']['y'] = 0.12

    with pytest.raises(ValueError, match='corner placement has no turning clearance'):
        load_project_config(_write_field(tmp_path, edit), installed_config_paths()[1])


def test_blue_start_sequence_is_the_generated_mirror() -> None:
    config = load_project_config(*installed_config_paths())
    yellow = config.field.corner_placement('yellow')
    blue = config.field.corner_placement('blue')

    assert math.isclose(yellow.x + blue.x, config.field.length_x)
    assert blue.y == yellow.y
    assert math.isclose(abs(blue.theta), math.pi)
    for (yellow_wall, yellow_staging), (blue_wall, blue_staging) in zip(
        config.field.calibration_stages('yellow'),
        config.field.calibration_stages('blue'),
    ):
        assert blue_wall is yellow_wall.mirrored()
        assert math.isclose(yellow_staging.x + blue_staging.x, config.field.length_x)
    parameters = config.localization_parameters()
    assert parameters['blue.stages.walls'] == [
        int(wall) for wall, _ in config.field.calibration_stages('blue')
    ]


def test_start_pose_footprint_must_fit_in_the_start_zone(tmp_path: Path) -> None:
    def edit(document: Any) -> None:
        document['start_pose']['yellow']['y'] = 0.80

    with pytest.raises(ValueError, match='starting pose footprint leaves the start zone'):
        load_project_config(_write_field(tmp_path, edit), installed_config_paths()[1])


def test_start_sequence_needs_two_perpendicular_edges(tmp_path: Path) -> None:
    def edit(document: Any) -> None:
        document['start_calibration']['contacts'][1] = {
            'wall': 'north', 'staging': {'x': 0.40, 'y': 1.60, 'theta': 1.57},
        }

    with pytest.raises(ValueError, match='two perpendicular edges'):
        load_project_config(_write_field(tmp_path, edit), installed_config_paths()[1])


def test_staging_pose_must_lie_in_its_docking_span(tmp_path: Path) -> None:
    def edit(document: Any) -> None:
        document['start_calibration']['contacts'][0]['staging']['x'] = 2.95

    with pytest.raises(ValueError, match='staging pose'):
        load_project_config(_write_field(tmp_path, edit), installed_config_paths()[1])


def _points(tmp_path: Path, body: str) -> str:
    path = tmp_path / 'points.yaml'
    path.write_text('schema_version: 2\npoints:\n' + body, encoding='utf-8')
    return str(path)


def test_strategy_points_are_mirrored_for_blue(tmp_path: Path) -> None:
    config = load_project_config(*installed_config_paths())
    values = config.strategy_parameters(
        _points(tmp_path, '  tour_a: {x: 0.9, y: 1.4, theta: 0.0}\n'),
    )
    assert values['points.names'] == ['start', 'tour_a']
    start = config.field.start_pose('blue')
    assert values['points.blue.x'][0] == pytest.approx(start.x)
    assert values['points.blue.x'][1] == pytest.approx(2.1)
    assert values['points.blue.theta'][1] == pytest.approx(math.pi)
    assert values['points.yellow.y'] == values['points.blue.y']


def test_a_place_carries_its_edge_mirrored_for_blue(tmp_path: Path) -> None:
    config = load_project_config(*installed_config_paths())
    values = config.strategy_parameters(_points(
        tmp_path,
        '  recal: {x: 0.4, y: 1.0, theta: 3.1416, wall: west}\n'
        '  tour_a: {x: 0.9, y: 1.4, theta: 0.0}\n',
    ))
    assert values['points.yellow.wall'] == [-1, int(Wall.WEST), -1]
    assert values['points.blue.wall'] == [-1, int(Wall.EAST), -1]


def test_a_place_is_named_after_the_map_element_it_serves(tmp_path: Path) -> None:
    config = load_project_config(*installed_config_paths())
    values = config.strategy_parameters(_points(
        tmp_path,
        '  tower_south_front: {x: 1.1, y: 0.75, theta: 3.1416, at: tower_south_front}\n'
        '  quarry_center_south_west: {x: 1.245, y: 0.5, theta: 0.0, at: quarry_center_south}\n',
    ))
    # The link names the element; it is no parameter of the running robot.
    assert values['points.names'] == ['start', 'tower_south_front', 'quarry_center_south_west']
    game_map = config.field.game_map
    assert game_map.element('tower_south_front', 'blue').name == 'blue_tower_south_front'
    assert game_map.element('quarry_south_outer', 'blue').name == 'quarry_south_outer_mirror'
    assert game_map.element('quarry_center_south', 'blue').name == 'quarry_center_south'
    assert game_map.element('quarry_south_outer_mirror', 'yellow') is None


@pytest.mark.parametrize('body', [
    '  start: {x: 1.0, y: 1.0, theta: 0.0}\n',
    '  recal: {x: 0.4, y: 1.9, theta: 3.1416, wall: west}\n',
    '  recal: {x: 0.4, y: 1.0, theta: 3.1416, wall: up}\n',
    '  corner: {x: 0.05, y: 0.05, theta: 0.0}\n',
    '  Bad-Name: {x: 1.0, y: 1.0, theta: 0.0}\n',
    '  keep: {x: 1.1, y: 0.75, theta: 3.1416, at: keep}\n',
    # Docking north here drives into the stones standing against that edge.
    '  recal: {x: 0.75, y: 1.5, theta: 1.5708, wall: north}\n',
    # So close to a quarry that turning would sweep its stones.
    '  quarry: {x: 1.3, y: 0.5, theta: 0.0}\n',
    '  pillar: {x: 1.1, y: 0.75, theta: 3.1416, at: tower_south_front}\n',
    '  tower_south_front_x: {x: 1.1, y: 0.75, theta: 3.1416, at: yellow_tower_south_front}\n',
])
def test_invalid_strategy_points_are_rejected(tmp_path: Path, body: str) -> None:
    config = load_project_config(*installed_config_paths())
    with pytest.raises(ValueError):
        config.strategy_parameters(_points(tmp_path, body))


def _write_actuators(tmp_path: Path, edit: Any) -> str:
    _, robot_path = installed_config_paths()
    with open(robot_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    edit(document['robot']['actuators'])
    changed_path = tmp_path / 'changed_robot.yaml'
    changed_path.write_text(yaml.safe_dump(document), encoding='utf-8')
    return str(changed_path)


def test_actuators_reach_their_consumers_as_parameters() -> None:
    config = load_project_config(*installed_config_paths())
    values = config.actuator_parameters()
    assert values['actuators.names'] == list(config.robot.actuators)
    for name, actuator in config.robot.actuators.items():
        assert values[f'actuators.{name}.position_names'] == list(actuator.positions)
        assert values[f'actuators.{name}.position_values'] == list(actuator.positions.values())
        assert values[f'actuators.{name}.feedback'] is actuator.feedback
    assert isinstance(config.robot.actuators, MappingProxyType)


def test_without_actuators_no_parameter_is_generated() -> None:
    config = load_project_config(*installed_config_paths())
    bare = replace(config.robot, actuators=MappingProxyType({}), gripper=None)
    assert replace(config, robot=bare).actuator_parameters() == {}


def test_travel_time_follows_the_configured_speed() -> None:
    config = load_project_config(*installed_config_paths())
    arm = next(iter(config.robot.actuators.values()))
    assert arm.travel_time(arm.minimum, arm.maximum) == pytest.approx(
        (arm.maximum - arm.minimum) / arm.speed,
    )


@pytest.mark.parametrize('edit', [
    lambda a: a['lift']['positions'].update(outside=5.0),
    lambda a: a['lift'].update(initial='nowhere'),
    lambda a: a['lift'].update(min=3.0),
    lambda a: a['lift'].pop('tolerance'),
    lambda a: a['lift'].update(tolerance=10.0),
    lambda a: a['vacuum_low_left'].update(tolerance=0.1),
    lambda a: a.update({'Mauvais-Nom': dict(a['vacuum_low_left'])}),
    lambda a: a['vacuum_low_left'].update(speed=0.0),
])
def test_invalid_actuators_are_rejected(tmp_path: Path, edit: Any) -> None:
    field_path, _ = installed_config_paths()
    with pytest.raises(ValueError):
        load_project_config(field_path, _write_actuators(tmp_path, edit))
