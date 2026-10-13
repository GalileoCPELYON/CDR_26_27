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

from dataclasses import replace
import importlib.util
import math
import os
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
from typing import Any

from ament_index_python.packages import get_package_share_directory
from galileo_config import installed_config_paths, load_project_config
import xacro
import yaml  # type: ignore[import-untyped]


def _launch_module() -> Any:
    """Import the installed launch file for direct helper coverage."""
    path = Path(
        get_package_share_directory('galileo_sim_bringup'),
        'launch',
        'robot.launch.py',
    )
    spec = importlib.util.spec_from_file_location('galileo_sim_launch', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_every_gazebo_executable_resolves() -> None:
    """Cover the default gui:=true path, which no launch test exercises."""
    launch = _launch_module()
    for name in (launch.SERVER_EXECUTABLE, launch.GUI_EXECUTABLE):
        resolved = launch._gazebo_executable(name)
        assert os.access(resolved, os.X_OK), f'{name} resolved to {resolved}'
    gui_config = Path(
        get_package_share_directory('galileo_simulation'), 'gui', 'gui.config',
    )
    assert gui_config.is_file(), f'missing Gazebo client config {gui_config}'


def test_one_shot_launch_processes_only_shutdown_on_failure() -> None:
    launch = _launch_module()
    assert launch._shutdown_on_failure(
        SimpleNamespace(returncode=0), None, 'setup failed',
    ) == []
    actions = launch._shutdown_on_failure(
        SimpleNamespace(returncode=7), None, 'setup failed',
    )
    assert len(actions) == 1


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
    drive = next(
        plugin for plugin in robot.getElementsByTagName('plugin')
        if plugin.getAttribute('name') == 'gz::sim::systems::DiffDrive'
    )
    hal_config = Path(
        get_package_share_directory('galileo_hal_sim'), 'config', 'hal_sim.yaml',
    )
    control = yaml.safe_load(hal_config.read_text(encoding='utf-8'))[
        '/**/hal_sim'
    ]['ros__parameters']['control']
    for axis in ('linear', 'angular'):
        gazebo_cap = float(drive.getElementsByTagName(
            f'max_{axis}_acceleration',
        )[0].firstChild.nodeValue)
        assert control[f'{axis}_accel_max'] <= gazebo_cap

    launch = _launch_module()
    launch._add_initial_stones(world, config, simulation_share)
    stones = {
        model.getAttribute('name'): model for model in world.getElementsByTagName('model')
        if '_stone_' in model.getAttribute('name')
    }
    # Every initial stone of the map, at its place, standing on the table.
    assert set(stones) == {stone.name for stone in config.field.game_map.initial_objects}
    for stone in config.field.game_map.initial_objects:
        model = stones[stone.name]
        assert model.getElementsByTagName('static') == []
        x, y, z, _, _, yaw = (
            float(v) for v in model.getElementsByTagName('pose')[0].firstChild.nodeValue.split())
        assert (x, y, yaw) == (stone.pose.x, stone.pose.y, stone.pose.theta)
        # Half a millimetre into what bears it, the table included: in contact
        # from the first physics step, never dropped onto it.
        resting = stone.base + stone.size[2] / 2.0
        assert resting - 0.0005 * (stone.level + 1) - 1e-9 <= z < resting
        size = [float(v) for v in model.getElementsByTagName('size')[0].firstChild.nodeValue
                .split()]
        assert size == list(stone.size)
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


def test_offset_contact_face_and_smaller_casters_match_the_geometry_contract() -> None:
    config = load_project_config(*installed_config_paths())
    robot = replace(
        config.robot,
        footprint={**config.robot.footprint, 'front_contact_offset': 0.13},
        caster={**config.robot.caster, 'radius': 0.02},
    )
    config = replace(config, robot=robot)
    model = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings=config.robot_xacro_mappings(),
    )
    base = next(link for link in model.getElementsByTagName('link')
                if link.getAttribute('name') == 'base_link')
    collision = base.getElementsByTagName('collision')[0]
    origin = collision.getElementsByTagName('origin')[0]
    center = [float(v) for v in origin.getAttribute('xyz').split()]
    size = [float(v) for v in collision.getElementsByTagName('box')[0]
            .getAttribute('size').split()]
    # The gripper plate is the front of the footprint, the chassis the rest:
    # the plate's collision face is the contact face (ADR-044).
    gripper = robot.gripper
    assert gripper is not None
    assert math.isclose(center[0] + size[0] / 2.0, robot.bumper_offset - gripper.depth_x)
    assert math.isclose(center[0] - size[0] / 2.0, -robot.rear_reach)
    lift = next(joint for joint in model.getElementsByTagName('joint')
                if joint.getAttribute('name') == 'lift_joint')
    plate_x = float(lift.getElementsByTagName('origin')[0].getAttribute('xyz').split()[0])
    plate = next(link for link in model.getElementsByTagName('link')
                 if link.getAttribute('name') == 'lift')
    plate_size = [float(v) for v in plate.getElementsByTagName('collision')[0]
                  .getElementsByTagName('box')[0].getAttribute('size').split()]
    assert math.isclose(plate_x + plate_size[0] / 2.0, robot.bumper_offset)
    assert math.isclose(center[2] + robot.drive['wheel_radius']
                        - robot.footprint['height_z'] / 2.0,
                        robot.footprint['ground_clearance'])
    assert robot.footprint_radius >= math.hypot(
        robot.bumper_offset, robot.footprint['width_y'] / 2.0,
    )
    caster_joints = [joint for joint in model.getElementsByTagName('joint')
                     if 'caster' in joint.getAttribute('name')]
    assert len(caster_joints) == 2
    for joint in caster_joints:
        z = float(joint.getElementsByTagName('origin')[0].getAttribute('xyz').split()[2])
        assert math.isclose(z + robot.drive['wheel_radius'], robot.caster['radius'])


def test_generated_lidar_matches_robot_yaml() -> None:
    """The simulated sensor has no value of its own: robot.yaml sets them all."""
    config = load_project_config(*installed_config_paths())
    lidar = config.robot.lidar
    robot = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings={
            **config.robot_xacro_mappings(),
            'frame_prefix': 'team/robot/',
            'lidar_sensor': 'true',
        },
    )
    (sensor,) = robot.getElementsByTagName('sensor')

    def value(tag: str) -> float:
        return float(sensor.getElementsByTagName(tag)[0].firstChild.nodeValue)

    assert sensor.getAttribute('type') == 'gpu_lidar'
    assert sensor.parentNode.getAttribute('reference') == 'laser'
    frame = sensor.getElementsByTagName('frame_id')[0].firstChild.nodeValue
    assert frame == 'team/robot/laser'
    assert value('update_rate') == lidar['scan_rate']
    assert value('samples') == lidar['samples']
    assert value('min') == lidar['range_min']
    assert value('max') == lidar['range_max']
    assert value('stddev') == lidar['range_noise_stddev']
    span = value('max_angle') - value('min_angle')
    assert math.isclose(span, 2.0 * math.pi * (1.0 - 1.0 / lidar['samples']))

    world_path = os.path.join(
        get_package_share_directory('galileo_simulation'), 'worlds', 'table.sdf',
    )

    def renders_sensors(lidar: bool) -> bool:
        world = xacro.process_file(
            world_path, mappings=config.world_xacro_mappings(headless=True, lidar=lidar),
        )
        return any(
            plugin.getAttribute('name') == 'gz::sim::systems::Sensors'
            for plugin in world.getElementsByTagName('plugin')
        )

    # Headless too: the scan must not depend on the client window.
    assert renders_sensors(lidar=True)
    # Off by default: without it the simulator never renders anything.
    assert not renders_sensors(lidar=False)
    default_robot = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings=config.robot_xacro_mappings(),
    )
    assert not default_robot.getElementsByTagName('sensor')


def test_robot_stack_waits_for_a_warm_renderer() -> None:
    launch = _launch_module()
    stack = [object()]
    assert launch._start_when_warm(SimpleNamespace(returncode=0), None, stack) == stack
    actions = launch._start_when_warm(SimpleNamespace(returncode=124), None, stack)
    assert len(actions) == 1 and actions[0] is not stack[0]


def test_the_firmware_path_turns_the_wheels_with_the_motor_board() -> None:
    """hal:=firmware: the board in place of the DiffDrive, its sensors from sensors.yaml."""
    config = load_project_config(*installed_config_paths())
    launch = _launch_module()
    profile = launch._sensor_profile(stress=True)
    robot = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings={
            **config.robot_xacro_mappings(),
            'motor_board': 'true',
            'motor_board_bus': 'galileo-motors-test',
            **{name: str(value) for name, value in profile.items()},
        },
    )
    plugins = {plugin.getAttribute('name'): plugin
               for plugin in robot.getElementsByTagName('plugin')}
    assert 'gz::sim::systems::DiffDrive' not in plugins
    board = plugins['galileo_sim_motors::MotorBoard']

    def value(tag: str) -> str:
        return board.getElementsByTagName(tag)[0].firstChild.nodeValue

    assert value('bus') == 'galileo-motors-test'
    assert value('command_topic') == '/sim/cmd_vel'
    for name, expected in profile.items():
        assert float(value(name)) == expected
    with tempfile.TemporaryDirectory(prefix='galileo_asset_validation_') as temp:
        robot_path = Path(temp, 'galileo.urdf')
        robot_path.write_text(robot.toxml(), encoding='utf-8')
        subprocess.run(['gz', 'sdf', '-k', str(robot_path)], check=True,
                       capture_output=True, text=True, timeout=10.0)


def test_the_hal_over_the_firmware_keeps_the_contract_timings() -> None:
    """The simulated HAL's periods and deadlines, read from hal_sim.yaml, hold on CAN too."""
    launch = _launch_module()
    path = Path(get_package_share_directory('galileo_hal_sim'), 'config', 'hal_sim.yaml')
    timings = launch._contract_parameters(str(path))
    section = yaml.safe_load(path.read_text(encoding='utf-8'))['/**/hal_sim']['ros__parameters']
    assert timings == {
        'control.period': section['control']['period'],
        'control.feedback_period': section['control']['feedback_period'],
        'safety.odom_stale_timeout': section['safety']['odom_stale_timeout'],
        **{f'timeout.{name}': value for name, value in section['timeout'].items()},
    }


def test_the_robot_stack_waits_for_the_motor_board() -> None:
    """The CAN HAL refuses to start without its board: it waits for the robot's spawn."""
    launch = _launch_module()
    stack = [object()]
    assert launch._start_when_spawned(SimpleNamespace(returncode=0), None, stack) == stack
    assert launch._start_when_spawned(SimpleNamespace(returncode=1), None, stack) == []


def test_the_world_caps_its_speed_at_the_requested_real_time_factor() -> None:
    """Below 1 only on request: half real time is half the update rate of a 20 ms step."""
    config = load_project_config(*installed_config_paths())
    world_path = os.path.join(
        get_package_share_directory('galileo_simulation'), 'worlds', 'table.sdf',
    )
    for factor, rate in ((None, 50.0), (0.5, 25.0)):
        mappings = config.world_xacro_mappings(headless=True)
        if factor is not None:
            mappings['real_time_factor'] = str(factor)
        world = xacro.process_file(world_path, mappings=mappings)
        (physics,) = world.getElementsByTagName('physics')

        def value(tag: str) -> float:
            return float(physics.getElementsByTagName(tag)[0].firstChild.nodeValue)

        assert value('real_time_factor') == (factor or 1.0)
        assert value('real_time_update_rate') == rate
        assert math.isclose(value('max_step_size') * rate, factor or 1.0)
