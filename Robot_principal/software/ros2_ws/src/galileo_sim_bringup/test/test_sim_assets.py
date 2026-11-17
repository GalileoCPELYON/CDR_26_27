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
import numpy
import xacro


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


def _origin(element: Any) -> Any:
    """Return the homogeneous transform of an URDF <origin>, identity without one."""
    transform = numpy.eye(4)
    origins = element.getElementsByTagName('origin')
    if not origins:
        return transform
    roll, pitch, yaw = (float(v) for v in (origins[0].getAttribute('rpy') or '0 0 0').split())
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    transform[:3, :3] = (
        numpy.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        @ numpy.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        @ numpy.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    )
    transform[:3, 3] = [float(v) for v in (origins[0].getAttribute('xyz') or '0 0 0').split()]
    return transform


def _link_pose(model: Any, link: str, root: str = 'base_link') -> Any:
    """Return where ``link`` is in ``root``, every movable joint at 0."""
    joints = {
        joint.getElementsByTagName('child')[0].getAttribute('link'): joint
        for joint in model.getElementsByTagName('joint')
    }
    transform = numpy.eye(4)
    while link != root:
        joint = joints[link]
        transform = _origin(joint) @ transform
        link = joint.getElementsByTagName('parent')[0].getAttribute('link')
    return transform


def _link(model: Any, name: str) -> Any:
    return next(link for link in model.getElementsByTagName('link')
                if link.getAttribute('name') == name)


def _box(link: Any) -> tuple[list[float], list[float]]:
    """Return the centre and size of the box bounding the collision boxes of ``link``."""
    low, high = numpy.full(3, numpy.inf), numpy.full(3, -numpy.inf)
    for collision in link.getElementsByTagName('collision'):
        centre = _origin(collision)[:3, 3]
        size = numpy.array([float(v) for v in collision.getElementsByTagName('box')[0]
                            .getAttribute('size').split()])
        low = numpy.minimum(low, centre - size / 2.0)
        high = numpy.maximum(high, centre + size / 2.0)
    return [float(v) for v in (low + high) / 2.0], [float(v) for v in high - low]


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


def test_offset_contact_face_and_skids_match_the_geometry_contract() -> None:
    config = load_project_config(*installed_config_paths())
    robot = replace(
        config.robot,
        footprint={**config.robot.footprint, 'front_contact_offset': 0.15},
        skids={**config.robot.skids, 'clearance': 0.001},
    )
    config = replace(config, robot=robot)
    model = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings=config.robot_xacro_mappings(),
    )
    center, size = _box(_link(model, 'chassis_body'))
    # The gripper plate is the front of the footprint, the chassis the rest:
    # the plate's collision face is the contact face (ADR-044). The robot of
    # the CAD has no Graal bay (ADR-067): one block.
    gripper = robot.gripper
    assert gripper is not None
    assert math.isclose(center[0] + size[0] / 2.0, robot.bumper_offset - gripper.depth_x)
    assert math.isclose(center[0] - size[0] / 2.0, -robot.rear_reach)
    assert math.isclose(center[2] + robot.drive['wheel_radius']
                        - robot.footprint['height_z'] / 2.0,
                        robot.footprint['ground_clearance'])
    assert robot.footprint_radius >= math.hypot(
        robot.bumper_offset, robot.footprint['width_y'] / 2.0,
    )
    # Four skids, their undersides the clearance above the table.
    skid_joints = [joint for joint in model.getElementsByTagName('joint')
                   if joint.getAttribute('name').endswith('_skid_joint')]
    assert len(skid_joints) == 4
    for joint in skid_joints:
        z = float(joint.getElementsByTagName('origin')[0].getAttribute('xyz').split()[2])
        bottom = z + robot.drive['wheel_radius'] - robot.skids['height_z'] / 2.0
        assert math.isclose(bottom, robot.skids['clearance'])
    assert not [joint for joint in model.getElementsByTagName('joint')
                if 'grail' in joint.getAttribute('name')]


def test_the_plate_of_the_cad_is_the_gripper_of_robot_yaml() -> None:
    """The gripper placed by the CAD lies where robot.yaml says it is (ADR-068)."""
    config = load_project_config(*installed_config_paths())
    robot, gripper = config.robot, config.robot.gripper
    assert gripper is not None
    model = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings=config.robot_xacro_mappings(),
    )
    # Lift down, drawer in, plate at 0: the frames of the lower plate and of
    # the lintel head coincide on the AX-12 axis, facing forward, z up.
    frame = _link_pose(model, 'suction_plate_frame')
    assert numpy.allclose(frame[:3, :3], numpy.eye(3), atol=1e-3)
    assert numpy.allclose(_link_pose(model, 'suction_head_frame'), frame, atol=1e-6)
    # Together, their collisions are the gripper's slab of robot.yaml.
    low, high = numpy.full(3, numpy.inf), numpy.full(3, -numpy.inf)
    for name in ('suction_plate_frame', 'suction_head_frame'):
        centre, size = (numpy.array(v) for v in _box(_link(model, name)))
        low = numpy.minimum(low, centre - size / 2.0)
        high = numpy.maximum(high, centre + size / 2.0)
    face = frame[0, 3] + high[0]
    bottom = frame[2, 3] + low[2] + robot.drive['wheel_radius']
    assert abs(face - robot.bumper_offset) <= 5e-4, face
    assert abs(high[0] - low[0] - gripper.depth_x) <= 5e-4, (low, high)
    assert abs(high[1] - low[1] - gripper.width_y) <= 5e-4, (low, high)
    assert abs(high[2] - low[2] - gripper.height_z) <= 5e-4, (low, high)
    assert abs(bottom - gripper.bottom_z) <= 5e-4, bottom
    # Turning, the plate never strikes the table: no corner of its collision
    # reaches farther from the AX-12 axis than the axis stands above the
    # table with the lift at the bottom of its turning band.
    axis_height = frame[2, 3] + robot.drive['wheel_radius'] + gripper.turning_lift[0]
    for collision in _link(model, 'suction_plate_frame').getElementsByTagName('collision'):
        centre = _origin(collision)[:3, 3]
        size = [float(v) for v in collision.getElementsByTagName('box')[0]
                .getAttribute('size').split()]
        for y in (centre[1] - size[1] / 2.0, centre[1] + size[1] / 2.0):
            for z in (centre[2] - size[2] / 2.0, centre[2] + size[2] / 2.0):
                assert math.hypot(y, z) < axis_height, size
    # The cup lips on the face, a row per stone, the two cups of a row either
    # side of the middle; the widest row is cup_spacing apart.
    spacings = []
    for row in ('bottom', 'middle', 'top'):
        left, right = (_link_pose(model, f'suction_cup_{row}_{side}')[:3, 3]
                       for side in ('left', 'right'))
        for lip in (left, right):
            assert abs(lip[0] - robot.bumper_offset) <= 5e-4, (row, lip)
        assert abs(left[1] + right[1]) <= 5e-4, (row, left, right)
        spacings.append(left[1] - right[1])
    assert abs(max(spacings) - gripper.cup_spacing) <= 5e-4, spacings
    # Only the wheels, the lift, the drawer and the lower plate move (ADR-068).
    movable = {joint.getAttribute('name') for joint in model.getElementsByTagName('joint')
               if joint.getAttribute('type') not in ('fixed', '')
               and not joint.getElementsByTagName('mimic')}
    assert movable == {'left_wheel_joint', 'right_wheel_joint', 'suction_lift_joint',
                       'suction_drawer_joint', 'suction_plate_joint'}, movable


def test_every_cad_mesh_of_the_model_is_installed() -> None:
    """The visuals come from the CAD: each mesh the model names must exist."""
    config = load_project_config(*installed_config_paths())
    meshes = os.path.join(get_package_share_directory('galileo_description'), 'meshes')
    model = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings={**config.robot_xacro_mappings(), 'mesh_root': 'file://' + meshes},
    )
    names = [mesh.getAttribute('filename') for mesh in model.getElementsByTagName('mesh')]
    assert names
    for name in names:
        assert name.startswith('file://' + meshes)
        assert os.path.isfile(name[len('file://'):]), name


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


def test_the_motor_board_turns_the_wheels() -> None:
    """The firmware drives the wheels (ADR-057), its sensors wrong as sensors.yaml says."""
    config = load_project_config(*installed_config_paths())
    launch = _launch_module()
    profile = launch._sensor_profile(stress=True)
    robot = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings={
            **config.robot_xacro_mappings(),
            'motor_board_bus': 'galileo-motors-test',
            'actuator_board_bus': 'galileo-actuators-test',
            **{name: str(value) for name, value in profile.items()},
        },
    )
    plugins = {plugin.getAttribute('name'): plugin
               for plugin in robot.getElementsByTagName('plugin')}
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


def test_the_actuator_board_drives_the_gripper() -> None:
    """The firmware moves lift and plate and runs each circuit the cups follow (ADR-070)."""
    config = load_project_config(*installed_config_paths())
    gripper = config.robot.gripper
    assert gripper is not None
    robot = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings={**config.robot_xacro_mappings(), 'actuator_board_bus': 'galileo-act-test'},
    )
    plugins = {plugin.getAttribute('name'): plugin
               for plugin in robot.getElementsByTagName('plugin')}
    board = plugins['galileo_sim_actuators::ActuatorBoard']

    def values(tag: str) -> list[str]:
        return [element.firstChild.nodeValue for element in board.getElementsByTagName(tag)]

    assert values('bus') == ['galileo-act-test']
    assert values('lift_joint') == ['suction_lift_joint']
    assert values('plate_joint') == ['suction_plate_joint']
    # Each joint follows what the board publishes of its mechanism, at most
    # at the actuator's speed.
    controllers = {
        plugin.getElementsByTagName('joint_name')[0].firstChild.nodeValue: plugin
        for plugin in robot.getElementsByTagName('plugin')
        if plugin.getAttribute('name') == 'gz::sim::systems::JointPositionController'
    }
    assert set(controllers) == {'suction_lift_joint', 'suction_plate_joint'}
    for joint, actuator, tag in (('suction_lift_joint', gripper.lift, 'lift_topic'),
                                 ('suction_plate_joint', gripper.plate, 'plate_topic')):
        controller = controllers[joint]
        assert controller.getElementsByTagName('topic')[0].firstChild.nodeValue == values(tag)[0]
        assert values(tag) == [f'/sim/actuators/{actuator}']
        speed = float(controller.getElementsByTagName('cmd_max')[0].firstChild.nodeValue)
        assert speed == config.robot.actuators[actuator].speed
    # V1 to V6 of the board, bottom row first, left then right: the very
    # topics the cups of each circuit listen to.
    circuits = [circuit for row in gripper.rows for circuit in row.circuits]
    assert values('circuit') == [f'/sim/actuators/{name}' for name in circuits]
    suction = plugins['galileo_simulation::Suction']
    rows = [row.getElementsByTagName('topic')[0].firstChild.nodeValue
            for row in suction.getElementsByTagName('row')]
    assert rows == values('circuit')
    # Bottom and middle rows on the lower plate, the top row on the lintel head.
    carriers = [row.getElementsByTagName('link')[0].firstChild.nodeValue
                for row in suction.getElementsByTagName('row')]
    assert carriers == 4 * ['suction_plate_frame'] + 2 * ['suction_head_frame']


def test_the_emulated_board_drives_the_drawer_too() -> None:
    """With firmware:=false, galileo_hal_sim drives every joint, the drawer's too (ADR-075)."""
    config = load_project_config(*installed_config_paths())
    gripper = config.robot.gripper
    assert gripper is not None
    robot = xacro.process_file(
        os.path.join(get_package_share_directory('galileo_description'),
                     'urdf', 'galileo.urdf.xacro'),
        mappings={**config.robot_xacro_mappings(), 'actuator_firmware': 'false'},
    )
    plugins = {plugin.getAttribute('name'): plugin
               for plugin in robot.getElementsByTagName('plugin')}
    assert 'galileo_sim_actuators::ActuatorBoard' not in plugins
    joints = {
        'suction_lift_joint': gripper.lift,
        'suction_plate_joint': gripper.plate,
        'suction_drawer_joint': gripper.drawer,
    }
    published = plugins['gz::sim::systems::JointStatePublisher']
    assert published.getElementsByTagName('topic')[0].firstChild.nodeValue == '/sim/joint_states'
    assert {element.firstChild.nodeValue
            for element in published.getElementsByTagName('joint_name')} == set(joints)
    controllers = {
        plugin.getElementsByTagName('joint_name')[0].firstChild.nodeValue: plugin
        for plugin in robot.getElementsByTagName('plugin')
        if plugin.getAttribute('name') == 'gz::sim::systems::JointPositionController'
    }
    assert set(controllers) == set(joints)
    for joint, actuator in joints.items():
        controller = controllers[joint]
        topic = controller.getElementsByTagName('topic')[0].firstChild.nodeValue
        assert topic == f'/sim/actuators/{actuator}'
        speed = float(controller.getElementsByTagName('cmd_max')[0].firstChild.nodeValue)
        assert speed == config.robot.actuators[actuator].speed
    # The board measures each joint where Gazebo reports it, and publishes it
    # for the TF.
    measured = _launch_module()._measured_joints(config, emulated=True)
    assert dict(zip(measured['joints.actuators'], measured['joints.names'])) == {
        actuator: joint for joint, actuator in joints.items()}
    assert measured['joint_states.joints'] == measured['joints.names']
    with tempfile.TemporaryDirectory(prefix='galileo_asset_validation_') as temp:
        robot_path = Path(temp, 'galileo.urdf')
        robot_path.write_text(robot.toxml(), encoding='utf-8')
        subprocess.run(['gz', 'sdf', '-k', str(robot_path)], check=True,
                       capture_output=True, text=True, timeout=10.0)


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
