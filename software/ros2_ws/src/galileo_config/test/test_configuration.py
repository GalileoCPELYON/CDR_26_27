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
from typing import Any, Dict

from galileo_config import installed_config_paths, load_project_config, Wall
import pytest
import yaml  # type: ignore[import-untyped]


GRAIL_ROBOT = Path(__file__).with_name('grail_robot.yaml')


def _with_grail(document: Any) -> Any:
    """Make robot.yaml the robot of ADR-060, with its Graal lift (ADR-067)."""
    grail = yaml.safe_load(GRAIL_ROBOT.read_text(encoding='utf-8'))
    robot = document['robot']
    robot['grail_lift'], robot['grail'] = grail['grail_lift'], grail['grail']
    for section in ('actuators', 'footprint', 'skids', 'docking', 'gripper', 'mast'):
        robot[section].update(grail[section])
    robot['sensors']['lidar'].update(grail['lidar'])
    return document


def _grail(edit: Any) -> Any:
    """Apply ``edit`` to a robot.yaml that has the Graal lift."""
    return lambda document: edit(_with_grail(document))


def _grail_layout(document: Any) -> None:
    """
    Lay field.yaml out for the robot of ADR-060 and its Graal (ADR-067).

    Its start pose sat 85 mm north of the throne room's middle, the west
    contact level with it, so that the robot turned clear of the Graal.
    """
    document['start_pose']['yellow']['y'] = 1.085
    document['start_calibration']['contacts'][1]['staging']['y'] = 1.085


def _grail_field_path(tmp_path: Path, edit: Any = None) -> str:
    """Return field.yaml laid out for the Graal robot, then ``edit``-ed."""
    def layout(document: Any) -> None:
        _grail_layout(document)
        if edit is not None:
            edit(document)

    return _write_field(tmp_path, layout)


def _grail_robot_path(tmp_path: Path) -> str:
    _, robot_path = installed_config_paths()
    document = _with_grail(yaml.safe_load(Path(robot_path).read_text(encoding='utf-8')))
    path = tmp_path / 'grail_robot.yaml'
    path.write_text(yaml.safe_dump(document), encoding='utf-8')
    return str(path)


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
        f'vacuum_{row}_{side}' for row in ('low', 'middle', 'high') for side in ('left', 'right')]
    assert parameters['start_pose.x'] == 0.25


def test_a_held_stack_lies_across_the_plate_and_widens_the_turn() -> None:
    """ADR-047: a stone deep and a stone long, up to cup_reach off the face."""
    config = load_project_config(*installed_config_paths())
    robot, loaded = config.robot, config.loaded_footprint
    gripper = robot.gripper
    assert gripper is not None
    length, width, _ = config.field.game_map.initial_objects[0].size
    assert loaded.front == pytest.approx(robot.bumper_offset + gripper.cup_reach + width)
    # The 330 mm chassis is wider than a stone is long (320 mm).
    assert loaded.half_width == pytest.approx(
        max(length, robot.footprint['width_y']) / 2.0)
    assert loaded.rear == pytest.approx(robot.rear_reach)
    assert loaded.contains(robot.empty_footprint)
    assert robot.footprint_radius == pytest.approx(math.hypot(0.1491, 0.165), abs=1e-3)
    assert loaded.radius == pytest.approx(math.hypot(0.1491 + 0.01 + 0.11, 0.16))
    assert config.turning_radius(True) == loaded.radius


def test_carrying_caps_lower_the_drive() -> None:
    config = load_project_config(*installed_config_paths())
    parameters = config.load_parameters()
    gripper = config.robot.gripper
    assert gripper is not None
    assert [parameters[f'carrying.{name}'] for name in (
        'linear_speed', 'angular_speed', 'linear_acceleration', 'angular_acceleration',
    )] == list(gripper.carrying.values)
    assert parameters['footprint.loaded.x'] == [
        x for x, _ in config.loaded_footprint.vertices]


def test_paces_reach_the_hal_and_the_trees_as_columns() -> None:
    config = load_project_config(*installed_config_paths())
    parameters = config.pace_parameters()
    names = list(config.robot.paces)
    assert parameters['paces.names'] == names and 'approach' in names
    approach = config.robot.paces['approach']
    index = names.index('approach')
    # 0 where the pace keeps the profile's value.
    assert [parameters[f'paces.{cap}'][index] for cap in (
        'linear_speed', 'angular_speed', 'linear_acceleration', 'angular_acceleration',
    )] == [cap or 0.0 for cap in approach.caps]
    assert config.hal_parameters('yellow')['paces.names'] == names


@pytest.mark.parametrize('pace, problem', [
    ({'linear_speed': 5.0}, 'exceeds the motion profile'),
    ({'angular_acceleration': 50.0}, 'exceeds the motion profile'),
    ({'linear_speed': 0.01}, 'least motion speed'),
    ({}, 'paces'),
])
def test_a_pace_that_would_not_apply_is_refused(
    tmp_path: Path, pace: Dict[str, float], problem: str,
) -> None:
    field_path, _ = installed_config_paths()

    def edit(robot: Any) -> None:
        robot['paces'] = {'odd': pace}

    with pytest.raises(ValueError, match=problem):
        load_project_config(field_path, _write_robot(tmp_path, edit))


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

    # The CAD gives the drive and odometry wheels; the mapping keeps what the
    # simulation's own collisions need (ADR-068).
    assert float(mappings['wheel_radius']) == config.robot.drive['wheel_radius']
    assert 'wheel_separation' not in mappings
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
    """One row of two cups per stone of a stack, the raised plate under 350 mm."""
    config = load_project_config(*installed_config_paths())
    robot, stones = config.robot, config.field.game_map.initial_objects
    gripper = robot.gripper
    assert gripper is not None
    length, _, height = stones[0].size
    assert [round(row.z / height - 0.5) for row in gripper.rows] == [0, 1, 2]
    assert gripper.cup_spacing + gripper.cup_diameter <= length
    lift = robot.actuators[gripper.lift]
    assert gripper.bottom_z + gripper.height_z + lift.maximum <= robot.rules['max_height']
    # A stack stays under 350 mm wherever a loaded lift may take it (ADR-068).
    assert (3 * height + gripper.loaded_lift_max + lift.tolerance
            <= robot.rules['max_height'] + 1e-9)
    assert not any(robot.actuators[circuit].feedback for circuit in gripper.vacuums)
    assert dict(gripper.groups) == {
        f'vacuum_{row}': (f'vacuum_{row}_left', f'vacuum_{row}_right')
        for row in ('low', 'middle', 'high')}
    mappings = config.robot_xacro_mappings()
    assert mappings['gripper_circuits'] == repr([list(row.circuits) for row in gripper.rows])
    plate = robot.actuators[gripper.plate]
    assert plate.feedback and plate.positions == {'horizontal': 0.0, 'vertical': 1.5708}


@pytest.mark.parametrize('edit,problem', [
    (lambda r: r['robot']['footprint'].update(length_x=0.40), 'perimeter'),
    (lambda r: r['robot']['footprint'].update(height_z=0.36), 'chassis top'),
    (lambda r: r['robot']['emergency_stop'].update(height=0.05), 'too high'),
    (lambda r: r['robot']['emergency_stop'].update(diameter=0.015), 'too small'),
    (lambda r: r['robot']['mast'].update(top_z=0.44), '430'),
    (lambda r: r['robot']['mast'].update(side=0.12), 'section'),
    (lambda r: r['robot']['mast'].update(x=-0.08), 'on the chassis'),
    (lambda r: r['robot']['sensors']['lidar'].update(visual_length=0.03), 'opening'),
    (lambda r: r['robot']['sensors']['lidar'].update(z=0.40), 'below the beacon'),
    (lambda r: r['robot']['actuators']['lift'].update(max=0.12), 'raised plate top'),
    (lambda r: r['robot']['gripper'].update(loaded_lift_max=0.03), 'stack raised'),
    (lambda r: r['robot']['gripper'].update(loaded_lift_max=0.11), 'within the lift'),
    (lambda r: r['robot']['gripper'].update(construction_lift=['top']), 'not a lift position'),
    (lambda r: r['robot']['gripper'].update(construction_lift=['carry']), 'loaded anywhere'),
    (lambda r: r['robot']['gripper'].update(turning_lift={'min': 0.05, 'max': 0.11}), 'band'),
    (lambda r: r['robot']['gripper'].update(plate='vacuum_low_left'), 'plate must be measured'),
    (lambda r: r['robot']['gripper'].update(plate='lift'), 'of its own'),
    (lambda r: r['robot']['gripper'].update(drawer='plate'), 'drawer'),
    (lambda r: r['robot']['gripper'].update(drawer='vacuum_low_left'), 'drawer must be measured'),
    (lambda r: r['robot']['gripper'].update(turning_lift_loaded={'min': 0.09, 'max': 0.11}),
     'turning_lift_loaded must be a band'),
    (lambda r: r['robot']['gripper']['rows'][0].update(left='pump'), 'not an actuator'),
    (lambda r: r['robot']['gripper']['rows'][0].update(vacuum='lift'), 'names a group'),
    (lambda r: r['robot']['actuators']['vacuum_low_right']['positions'].pop('hold'),
     'same positions'),
    (lambda r: r['robot']['gripper']['rows'][0].update(z=0.12), 'stone 1'),
    (lambda r: r['robot']['gripper']['rows'].pop(), 'rows for stacks'),
    (lambda r: r['robot']['gripper'].update(cup_spacing=0.32), 'across the plate'),
    (lambda r: r['robot']['gripper'].update(floor_clearance=0.05), 'off the table'),
    (lambda r: r['robot']['gripper'].update(floor_clearance=0.0), 'floor_clearance'),
    (lambda r: r['robot']['gripper']['rows'][1].update(vacuum='vacuum_low'), 'own vacuum'),
    (lambda r: r['robot']['gripper'].update(lift='vacuum_low_left'), 'measured'),
    (lambda r: r['robot']['gripper'].update(bottom_z=0.08), 'table borders'),
    (lambda r: r['robot']['gripper'].update(depth_x=0.05), 'front skids'),
    (lambda r: r['robot']['gripper'].update(width_y=0.34), 'wider than the footprint'),
    (lambda r: r['robot']['emergency_stop'].update(y=0.0), 'stands on the mast'),
    (lambda r: r['robot']['skids'].update(front_x=0.04, y=0.09), 'skid lies on a drive wheel'),
    (lambda r: r['robot']['skids'].update(y=0.16), 'skids extend beyond the side faces'),
    (lambda r: r['robot']['skids'].update(rear_x=0.11), 'rear skids extend beyond the rear'),
    (_grail(lambda r: (r['robot']['mast'].update(x=-0.06),
                       r['robot']['sensors']['lidar'].update(x=-0.06))),
     'mast stands in the Graal bay'),
    (_grail(lambda r: r['robot']['grail_lift'].update(pawl_z=0.29)), 'over 0.3 m'),
    (_grail(lambda r: r['robot']['grail_lift'].update(carriage_height=0.04)), 'carriage rises'),
    (_grail(lambda r: r['robot']['grail_lift'].update(tine_thickness=0.012)),
     'fit under the pallet'),
    (_grail(lambda r: r['robot']['grail_lift'].update(bay_half_width=0.17, pawl_reach=0.13)),
     'sides of the chassis'),
    (_grail(lambda r: r['robot']['grail_lift'].update(pawl_reach=0.005)),
     'reach under the pallet'),
    (lambda r: r['robot']['docking'].update(switch_y=0.17), 'beyond the side faces'),
    (_grail(lambda r: r['robot']['docking'].update(switch_y=0.05)), 'in the Graal bay'),
    (lambda r: r['robot']['docking'].update(switch_z=0.08), 'over the table borders'),
    (lambda r: r['robot']['docking'].update(trigger_reach=0.25), 'beyond the docking margin'),
    (lambda r: r['robot']['docking'].update(switch_tolerance=0.025), 'no tighter than'),
    (_grail(lambda r: r['robot']['grail_lift'].update(pawl_clearance=0.005)),
     'fall back under it'),
    (_grail(lambda r: r['robot']['grail_lift'].update(tine_y=0.03)), 'between the pallet'),
    (_grail(lambda r: r['robot']['grail'].update(side=0.13)), 'fit in the bay'),
    (_grail(lambda r: r['robot']['grail'].update(height=0.2)), 'stands over'),
    (_grail(lambda r: r['robot']['grail'].update(mass=2.0)), 'weighs over'),
    (_grail(lambda r: r['robot']['grail'].update(side=0.05)), 'bigger than'),
    (_grail(lambda r: r['robot']['actuators']['grail_lift']['positions'].update(up=0.32)),
     'over the pawls'),
    (_grail(lambda r: r['robot']['actuators']['grail_lift']['positions'].update(down=0.02)),
     'under the deck'),
    (_grail(lambda r: r['robot']['grail_lift'].update(bay_depth=0.24)), 'behind the gripper slab'),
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


def test_without_its_lift_the_robot_has_no_graal_to_take() -> None:
    """The robot of the CAD carries no Graal (ADR-067): no element, no actuator."""
    config = load_project_config(*installed_config_paths())
    assert config.robot.grail is None and config.robot.grail_lift is None
    assert 'grail_lift' not in config.robot.actuators
    assert 'grail' not in config.game_parameters()['elements.roles']


def test_the_graal_is_an_element_of_each_colour_and_bounds_backing_into_contact(
    tmp_path: Path,
) -> None:
    config = load_project_config(_grail_field_path(tmp_path), _grail_robot_path(tmp_path))
    values = config.game_parameters()
    names = values['elements.names']
    for side in ('yellow', 'blue'):
        index = names.index(f'{side}_grail')
        pose, grail = config.field.grail_pose(side), config.robot.grail
        assert grail is not None
        assert (values['elements.roles'][index], values['elements.teams'][index]) == (
            'grail', side)
        assert (values['elements.x'][index], values['elements.y'][index]) == (pose.x, pose.y)
        assert values['elements.length'][index] == grail.side
    assert config.element_role('grail') == 'grail' and 'grail' in config.element_names
    # From a Graal just clear of the turning circle to its pallet in the bay.
    reach = config.navigation_parameters()['route.back_contact_reach']
    start, pose = config.field.start_pose('yellow'), config.field.grail_pose('yellow')
    lift = config.robot.grail_lift
    assert lift is not None
    backing = math.dist((start.x, start.y), (pose.x, pose.y)) - (
        config.robot.rear_reach - lift.bay_depth / 2.0)
    assert backing <= reach


@pytest.mark.parametrize('grail,problem', [
    ({'x': 0.25, 'y': 0.70, 'theta': 1.5708}, 'leaves the throne room'),
    ({'x': 0.25, 'y': 0.86, 'theta': 1.5708}, 'turning circle'),
    ({'x': 0.25, 'y': 0.81, 'theta': 0.0}, 'cannot back onto the Graal'),
])
def test_a_grail_the_robot_cannot_leave_or_fetch_is_refused(
    tmp_path: Path, grail: Dict[str, float], problem: str,
) -> None:
    """The Graal shares the throne room with the robot's start and its return (ADR-060)."""
    def edit(document: Any) -> None:
        document['grail_pose']['yellow'] = grail

    with pytest.raises(ValueError, match=problem):
        load_project_config(_grail_field_path(tmp_path, edit), _grail_robot_path(tmp_path))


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


@pytest.mark.parametrize('staging, message', [
    # Level with the Graal's north edge, the robot would turn into it.
    ({'x': 0.40, 'y': 1.0}, 'turns into the Graal'),
    # Clear to turn, but the slide to the west edge crosses the pallet.
    ({'x': 0.50, 'y': 0.83}, 'docks WEST through the Graal'),
])
def test_start_sequence_docks_clear_of_a_graal_stood_early(
    tmp_path: Path, staging: Dict[str, float], message: str,
) -> None:
    def edit(document: Any) -> None:
        document['start_calibration']['contacts'][1]['staging'].update(staging)

    with pytest.raises(ValueError, match=message):
        load_project_config(_grail_field_path(tmp_path, edit), _grail_robot_path(tmp_path))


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


def test_every_theme_reaches_the_engine_with_its_files_and_places(tmp_path: Path) -> None:
    config = load_project_config(*installed_config_paths())
    for name in ('alpha', 'beta'):
        folder = tmp_path / name
        (folder / 'sequences').mkdir(parents=True)
        (folder / 'points.yaml').write_text(
            'schema_version: 2\npoints:\n  tour_a: {x: 0.9, y: 1.4, theta: 0.0}\n',
            encoding='utf-8')
    (tmp_path / 'alpha' / 'sequences' / 'pick.xml').write_text('<root/>', encoding='utf-8')
    (tmp_path / 'alpha' / 'sequences' / 'notes.txt').write_text('', encoding='utf-8')
    themes = {name: str(tmp_path / name) for name in ('alpha', 'beta')}
    values = config.strategy_themes_parameters(themes, 'beta')
    assert values['themes.names'] == ['alpha', 'beta'] and values['theme'] == 'beta'
    assert values['themes.alpha.tree_file'] == str(tmp_path / 'alpha' / 'tree.xml')
    assert values['themes.alpha.sequence_files'] == [
        str(tmp_path / 'alpha' / 'sequences' / 'pick.xml')]
    # An empty list has no ROS parameter type: a theme without sequences names none.
    assert 'themes.beta.sequence_files' not in values
    assert values['themes.beta.points.names'] == ['start', 'tour_a']
    with pytest.raises(ValueError, match='unknown strategy theme'):
        config.strategy_themes_parameters(themes, 'gamma')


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
        '  quarry_center_south_west: {x: 1.2216, y: 0.5, theta: 0.0, at: quarry_center_south}\n',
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
