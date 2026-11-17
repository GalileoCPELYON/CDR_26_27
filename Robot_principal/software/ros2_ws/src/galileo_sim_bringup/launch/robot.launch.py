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

"""Complete software-only Galileo bringup with no hardware dependencies."""

from __future__ import annotations

from functools import partial
import glob
import hashlib
import math
import os
import random
import re
import tempfile
from typing import Any, Dict, List
import uuid

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from galileo_config import installed_config_paths, load_project_config
from galileo_sim_operator.placement import hand_placement
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml  # type: ignore[import-untyped]


# Gazebo names the windowed client gz-sim-gui-client, not gz-sim-gui. Only the
# headless path is covered by the launch test, so test_sim_assets.py asserts
# both names below still resolve inside the image.
SERVER_EXECUTABLE = 'gz-sim-server'
GUI_EXECUTABLE = 'gz-sim-gui-client'
# Bound on the first LiDAR scan, which also bounds the renderer warm-up.
WARM_UP_TIMEOUT = 30.0
# Gazebo turns the robot's URDF into its model inside its own loop, after the
# spawn has returned: about 11 s for the drawer gripper's 183 links on the VM,
# without a single physics step meanwhile.
MODEL_TIMEOUT = 60.0


def _critical_process_handler(
    process: Node | ExecuteProcess,
    reason: str,
) -> RegisterEventHandler:
    return RegisterEventHandler(
        OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason=reason))],
        )
    )


def _shutdown_on_failure(
    event: Any,
    _context: LaunchContext,
    reason: str,
) -> list:
    """Keep successful one-shot setup processes from stopping the bringup."""
    if event.returncode == 0:
        return []
    return [EmitEvent(event=Shutdown(reason=f'{reason} (exit {event.returncode})'))]


def _one_shot_handler(
    process: Node,
    reason: str,
) -> RegisterEventHandler:
    return RegisterEventHandler(
        OnProcessExit(
            target_action=process,
            on_exit=partial(_shutdown_on_failure, reason=reason),
        )
    )


def _start_when_warm(
    event: Any,
    _context: LaunchContext,
    stack: list,
) -> list:
    """Start the robot stack once the simulator has rendered its first scan."""
    if event.returncode == 0:
        return stack
    return [EmitEvent(event=Shutdown(
        reason=f'no LiDAR scan within {WARM_UP_TIMEOUT:.0f} s (exit {event.returncode})',
    ))]


def _start_when_spawned(
    event: Any,
    _context: LaunchContext,
    stack: list,
) -> list:
    """Start the robot stack once the robot, and so its motor board, exists."""
    if event.returncode == 0:
        return stack
    return []


def _start_when_moving(
    event: Any,
    _context: LaunchContext,
    stack: list,
) -> list:
    """Start the robot stack once the robot's model steps in Gazebo."""
    if event.returncode == 0:
        return stack
    return [EmitEvent(event=Shutdown(
        reason=f'no odometry from the robot model within {MODEL_TIMEOUT:.0f} s '
               f'(exit {event.returncode})',
    ))]


def _remove_temporary_world(
    _context: LaunchContext,
    path: str,
    *_args: object,
    **_kwargs: object,
) -> list:
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass
    return []


def _grail_model(config: Any, side: str, simulation_share: str) -> Any:
    """Return the team's Graal on its pallet where the operator stands it (ADR-060)."""
    model = xacro.process_file(
        os.path.join(simulation_share, 'worlds', 'grail.sdf'),
        mappings=config.grail_xacro_mappings(side),
    ).getElementsByTagName('model')[0]
    # Sent as a service request when spawned later: comments, French
    # included, would only weigh on it.
    for element in [model, *model.getElementsByTagName('*')]:
        for child in list(element.childNodes):
            if child.nodeType == child.COMMENT_NODE:
                element.removeChild(child)
    return model


def _grail_placements(config: Any, simulation_share: str) -> str:
    """
    Return where the Graal stands for each colour, as its model's SDF ``<pose>``.

    One ``side x y z roll pitch yaw`` line per colour: the operator's hands
    move it to the colour the screen chooses (ADR-060).
    """
    lines = []
    for side in ('yellow', 'blue'):
        model = _grail_model(config, side, simulation_share)
        pose = next(
            child for child in model.childNodes if getattr(child, 'tagName', '') == 'pose'
        )
        lines.append(f'{side} {pose.firstChild.data.strip()}')
    return '\n'.join(lines)


def _add_grail(world: Any, config: Any, side: str, simulation_share: str) -> None:
    """Stand the Graal in the world from the start."""
    (table,) = world.getElementsByTagName('world')
    table.appendChild(world.importNode(_grail_model(config, side, simulation_share), True))


def _add_initial_stones(world: Any, config: Any, simulation_share: str) -> str:
    """
    Stand every stone of game_map at its initial place in the world document.

    Return one ``name x y z roll pitch yaw`` line per stone: the very pose the
    world stood it at, which the operator's hands restore on a reset.
    """
    template = os.path.join(simulation_share, 'worlds', 'stone.sdf')
    (table,) = world.getElementsByTagName('world')
    placements = []
    for stone in config.field.game_map.initial_objects:
        model = xacro.process_file(template, mappings={
            'name': stone.name, 'x': str(stone.pose.x), 'y': str(stone.pose.y),
            'yaw': str(stone.pose.theta), 'size_x': str(stone.size[0]),
            'size_y': str(stone.size[1]), 'size_z': str(stone.size[2]),
            'level': str(stone.level),
        }).getElementsByTagName('model')[0]
        table.appendChild(world.importNode(model, True))
        pose = next(
            child for child in model.childNodes if getattr(child, 'tagName', '') == 'pose'
        )
        placements.append(f'{stone.name} {pose.firstChild.data.strip()}')
    return '\n'.join(placements)


def _placement_envelope() -> tuple[float, float]:
    """Read the hand-placement envelope the start sequence declares to the HAL."""
    config_path = os.path.join(
        get_package_share_directory('galileo_localization'),
        'config',
        'start_calibration.yaml',
    )
    with open(config_path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    envelope = document['/**/start_calibration']['ros__parameters']['placement']
    return float(envelope['position_bound']), float(envelope['heading_bound'])


def _sensor_profile(stress: bool) -> dict:
    """Read what the simulated motor board's sensors get wrong (ADR-054)."""
    path = os.path.join(
        get_package_share_directory('galileo_sim_motors'), 'config', 'sensors.yaml',
    )
    with open(path, encoding='utf-8') as stream:
        return yaml.safe_load(stream)['stress' if stress else 'calibrated']


def _gazebo_executable(name: str) -> str:
    """Resolve a Gazebo executable without the child-spawning ``gz`` wrapper."""
    prefix = get_package_prefix('gz_sim_vendor')
    matches = glob.glob(
        os.path.join(
            prefix,
            'opt',
            'gz_sim_vendor',
            'libexec',
            'gz',
            'sim*',
            name,
        )
    )
    if len(matches) != 1:
        raise RuntimeError(
            f'expected exactly one {name} from gz_sim_vendor, found {matches}'
        )
    return matches[0]


def _measured_joints(config: Any, emulated: bool) -> Dict[str, List[str]]:
    """
    Name the URDF joint each measured actuator drives.

    The HAL publishes the board's measure of each one on joint_states, so that
    the robot model in RViz and the TF follow the gripper. The emulated board
    measures each one where Gazebo reports it (joints.*, ADR-075); the
    firmware measures its own and carries no drawer yet.
    """
    pairs = []
    gripper = config.robot.gripper
    if gripper is not None:
        pairs.append((gripper.lift, 'suction_lift_joint'))
        pairs.append((gripper.plate, 'suction_plate_joint'))
        if emulated:
            pairs.append((gripper.drawer, 'suction_drawer_joint'))
    actuators = [actuator for actuator, _ in pairs]
    joints = [joint for _, joint in pairs]
    values = {'joint_states.actuators': actuators, 'joint_states.joints': joints}
    if emulated:
        values.update({'joints.actuators': actuators, 'joints.names': joints})
    return values


def _launch_setup(context: LaunchContext, *_args: object, **_kwargs: object) -> list:
    gui_value = LaunchConfiguration('gui').perform(context).lower()
    if gui_value not in ('true', 'false'):
        raise RuntimeError("gui must be exactly 'true' or 'false'")
    hal_critical = LaunchConfiguration('hal_critical').perform(context).lower()
    if hal_critical not in ('true', 'false'):
        raise RuntimeError("hal_critical must be exactly 'true' or 'false'")
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    valid_namespace = r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*'
    if namespace and not re.fullmatch(valid_namespace, namespace):
        raise RuntimeError('namespace must contain valid ROS name components')
    frame_prefix = namespace + '/' if namespace else ''
    topic_prefix = '/' + frame_prefix + 'sim'
    model_name = 'galileo_' + namespace.replace('/', '_') if namespace else 'galileo'
    # Distinct ROS namespaces such as a/b and a_b must not share a world.
    partition = 'galileo_' + hashlib.sha256(namespace.encode()).hexdigest()[:16]
    simulation_env = {'GZ_PARTITION': partition} if namespace else {}
    ros_remappings = [('/clock', 'clock'), ('/tf', 'tf'), ('/tf_static', 'tf_static')]
    start_side = LaunchConfiguration('start_side').perform(context).lower()
    hmi_value = LaunchConfiguration('hmi').perform(context).lower()
    placement = LaunchConfiguration('placement').perform(context).lower()
    # The screen's start sequence declares the robot at its corner: with the
    # screen, the robot appears there unless asked otherwise.
    if placement == 'auto':
        placement = 'corner' if hmi_value == 'true' else 'start'
    lidar_value = LaunchConfiguration('lidar').perform(context).lower()
    if lidar_value not in ('computed', 'rendered'):
        raise RuntimeError("lidar must be exactly 'computed' or 'rendered'")
    # Rendered by Gazebo, the scan sees every model but pauses physics at
    # times; computed, it sees only the simulated opponents (ADR-038).
    lidar = lidar_value == 'rendered'
    odometry_stress = LaunchConfiguration('odometry_stress').perform(context).lower()
    if odometry_stress not in ('true', 'false'):
        raise RuntimeError("odometry_stress must be exactly 'true' or 'false'")
    if hmi_value not in ('true', 'false'):
        raise RuntimeError("hmi must be exactly 'true' or 'false'")
    real_time_factor = float(LaunchConfiguration('real_time_factor').perform(context))
    if not 0.0 < real_time_factor <= 1.0:
        raise RuntimeError('real_time_factor must lie in (0, 1]')
    if placement not in ('start', 'corner'):
        raise RuntimeError("placement must be exactly 'start' or 'corner'")
    stones_value = LaunchConfiguration('stones').perform(context).lower()
    if stones_value not in ('true', 'false'):
        raise RuntimeError("stones must be exactly 'true' or 'false'")
    grail_value = LaunchConfiguration('grail').perform(context).lower()
    if grail_value not in ('auto', 'true', 'false', 'match'):
        raise RuntimeError("grail must be exactly 'auto', 'true', 'false' or 'match'")
    firmware_value = LaunchConfiguration('firmware').perform(context).lower()
    if firmware_value not in ('true', 'false'):
        raise RuntimeError("firmware must be exactly 'true' or 'false'")
    emulated_actuators = firmware_value == 'false'
    field_path = LaunchConfiguration('field_config').perform(context)
    robot_path = LaunchConfiguration('robot_config').perform(context)
    config = load_project_config(field_path, robot_path)
    if not emulated_actuators and config.robot.gripper is not None:
        # The board's catalogue and firmware have no frame for the drawer's
        # AX-12 yet: can_actuators would refuse this robot.yaml (ADR-075).
        raise RuntimeError(
            'firmware:=true: the actuator board firmware does not carry the gripper '
            f'drawer {config.robot.gripper.drawer!r} yet (ADR-075); use firmware:=false')
    # With the screen, the Graal stands on the table from the start: the
    # start sequence runs from the north corner and never crosses it. A
    # robot without a Graal lift has no Graal on the table (ADR-067).
    if grail_value == 'auto':
        grail_value = ('true' if hmi_value == 'true' and config.robot.grail is not None
                       else 'false')
    if grail_value != 'false' and config.robot.grail is None:
        raise RuntimeError(f'grail:={grail_value} needs a robot.yaml with a Graal lift (ADR-067)')
    start = config.field.start_pose(start_side)
    # The HAL always boots believing the configured start pose. A robot spawned
    # near the corner is only known there once the start sequence declares it,
    # and then only to within the envelope, exactly as on the real table.
    seed = LaunchConfiguration('placement_seed').perform(context)
    position_bound, heading_bound = _placement_envelope()
    spawn_pose = start
    # The simulation spawns the robot exactly at the start pose and may vouch
    # for it; a hand placement near the corner leaves the believed start pose
    # unknown until the start sequence declares where the robot really is.
    start_bounds = {'start_pose.position_bound': 0.01, 'start_pose.heading_bound': 0.01}
    if placement == 'corner':
        start_bounds = {
            'start_pose.position_bound': math.hypot(config.field.length_x, config.field.width_y),
            'start_pose.heading_bound': math.pi,
        }
        spawn_pose = hand_placement(
            config.field.corner_placement(start_side),
            position_bound, heading_bound, random.Random(seed or None),
        )

    simulation_share = get_package_share_directory('galileo_simulation')
    description_share = get_package_share_directory('galileo_description')

    world_document = xacro.process_file(
        os.path.join(simulation_share, 'worlds', 'table.sdf'),
        mappings={
            **config.world_xacro_mappings(headless=gui_value == 'false', lidar=lidar),
            'real_time_factor': str(real_time_factor),
        },
    )
    stone_placements = ''
    if stones_value == 'true':
        stone_placements = _add_initial_stones(world_document, config, simulation_share)
    if grail_value == 'true':
        _add_grail(world_document, config, start_side, simulation_share)
    grail_sdf = ''
    grail_placements = ''
    if grail_value in ('true', 'match'):
        grail_placements = _grail_placements(config, simulation_share)
    if grail_value == 'match':
        grail_sdf = (
            '<sdf version="1.10">'
            f'{_grail_model(config, start_side, simulation_share).toxml()}</sdf>'
        )
    # The motor board's firmware turns the wheels in Gazebo and galileo_hal_can
    # serves the contract over its bus (ADR-054, ADR-057); the actuator
    # board's moves the gripper, on a bus of its own (ADR-070). Unique to this
    # launch: a simulator still shutting down keeps its names.
    launch_id = uuid.uuid4().hex[:12]
    motor_bus = f'galileo-motors-{launch_id}'
    actuator_bus = f'galileo-actuators-{launch_id}'
    robot_document = xacro.process_file(
        os.path.join(description_share, 'urdf', 'galileo.urdf.xacro'),
        mappings={
            **config.robot_xacro_mappings(),
            # Gazebo resolves no package:// URI: the meshes by their path.
            'mesh_root': 'file://' + os.path.join(description_share, 'meshes'),
            'sim_topic_prefix': topic_prefix,
            'frame_prefix': frame_prefix,
            'lidar_sensor': str(lidar).lower(),
            'motor_board_bus': motor_bus,
            'actuator_board_bus': actuator_bus,
            'actuator_firmware': str(not emulated_actuators).lower(),
            **{name: str(value) for name, value in
               _sensor_profile(odometry_stress == 'true').items()},
        },
    )
    # Resolve every executable before creating the temporary world: a failure
    # here must not leave an orphan file behind, since the cleanup handler is
    # only registered once this function returns successfully.
    server_executable = _gazebo_executable(SERVER_EXECUTABLE)
    gui_executable = (
        _gazebo_executable(GUI_EXECUTABLE) if gui_value == 'true' else ''
    )
    temporary_world = tempfile.NamedTemporaryFile(
        mode='w',
        prefix='galileo_table_',
        suffix='.sdf',
        encoding='utf-8',
        delete=False,
    )
    temporary_world.write(world_document.toxml())
    temporary_world.close()
    server_env = dict(simulation_env)
    server_options = []
    if lidar:
        # The LiDAR renders off-screen through EGL: no display, and never a
        # dependency on the optional client window. Software rendering would
        # otherwise spread each frame over every core and starve the HAL and
        # the board; two threads gave the shortest physics pauses measured.
        server_env['LP_NUM_THREADS'] = '2'
        server_options.append('--headless-rendering')
    gazebo = ExecuteProcess(
        additional_env=server_env,
        cmd=[
            server_executable,
            temporary_world.name,
            '-r',
            '-v',
            '1',
            '-s',
            *server_options,
        ],
        name='gazebo_server',
        output='screen',
    )
    gazebo_gui = None
    if gui_value == 'true':
        # Same bound as the off-screen LiDAR: llvmpipe would otherwise spread
        # every client frame over all cores and starve the HAL and the board.
        # Ignored when the client renders on a real GPU.
        gazebo_gui = ExecuteProcess(
            additional_env={**simulation_env, 'LP_NUM_THREADS': '2'},
            cmd=[
                gui_executable,
                '--gui-config',
                os.path.join(simulation_share, 'gui', 'gui.config'),
                '-v',
                '1',
            ],
            name='gazebo_gui',
            output='screen',
        )
    # Public timestamps share ROS time. Motion deadlines, owner leases and
    # command expiry use explicit steady time independently of /clock.
    use_sim_time = {'use_sim_time': True}
    state_publisher = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_document.toxml(),
                     'frame_prefix': frame_prefix}, use_sim_time],
    )
    spawn = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='ros_gz_sim',
        executable='create',
        name='spawn_galileo',
        output='screen',
        arguments=[
            '-topic', 'robot_description', '-name', model_name,
            '-x', str(spawn_pose.x), '-y', str(spawn_pose.y), '-z', '0.0',
            '-Y', str(spawn_pose.theta),
        ],
    )
    clock_bridge = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_clock_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
    )
    odometry_bridge = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_odometry_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            f'{topic_prefix}/odom_raw@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
    )
    # From the firmware, which publishes what it asks of its motors, for the
    # tests to observe.
    command_bridge = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_command_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            f'{topic_prefix}/cmd_vel@geometry_msgs/msg/Twist[gz.msgs.Twist',
        ],
    )
    # The emulated actuator board drives its mechanisms in Gazebo, and reads
    # where their joints really are (ADR-075); the firmware talks to Gazebo
    # from inside it.
    mechanism_bridge = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_mechanism_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            *(f'{topic_prefix}/actuators/{name}@std_msgs/msg/Float64]gz.msgs.Double'
              for name in config.robot.actuators),
            f'{topic_prefix}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
    ) if emulated_actuators else None
    # The LiDAR is wired to the Pi, not behind the HAL: this bridge stands in
    # for the real driver and publishes the public scan directly.
    scan_bridge = Node(
        namespace=namespace,
        remappings=[*ros_remappings, (f'{topic_prefix}/scan', 'scan')],
        additional_env=simulation_env,
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_scan_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            f'{topic_prefix}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
    )
    # The opponents' Gazebo models, created and moved through these services.
    world_name = 'table'
    entity_bridge = Node(
        namespace=namespace,
        remappings=[
            *ros_remappings,
            (f'/world/{world_name}/create', 'sim/create_entity'),
            (f'/world/{world_name}/set_pose', 'sim/set_entity_pose'),
        ],
        additional_env=simulation_env,
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_entity_bridge',
        output='screen',
        arguments=[
            f'/world/{world_name}/create@ros_gz_interfaces/srv/SpawnEntity',
            f'/world/{world_name}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
        ],
    )
    # The other robots on the table, and, unless Gazebo renders the scan, the
    # LiDAR that sees them: computed from geometry, it never pauses physics.
    opponents = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_sim_opponents',
        executable='opponents',
        name='sim_opponents',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('galileo_sim_opponents'), 'config', 'opponents.yaml',
            ),
            config.lidar_parameters(),
            {'frame_id': frame_prefix + 'laser', 'publish_scan': not lidar, 'seed': seed},
            use_sim_time,
        ],
    )
    hal_contract = {
        'frames.map': frame_prefix + 'map',
        'frames.odom': frame_prefix + 'odom',
        'frames.base': frame_prefix + 'base_footprint',
        # The match withholds motion once armed and after the end
        # (ADR-029), perception in front of an obstacle (ADR-038);
        # without both fresh grants nothing moves.
        'safety.required_permits': ['match', 'perception'],
    }
    # The robot's HAL, unchanged, on the simulated bus of the board. Its
    # deadlines run on the steady clock and its stamps on simulated time, as
    # the board's own clock does (ADR-054).
    hal = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_hal_can',
        executable='hal_can',
        name='hal_can',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory('galileo_hal_can'),
                         'config', 'hal_can.yaml'),
            os.path.join(get_package_share_directory('galileo_hal_core'),
                         'config', 'hal_contract.yaml'),
            config.hal_parameters(start_side),
            start_bounds,
            hal_contract,
            {'can.channel': 'sim:' + motor_bus},
            use_sim_time,
        ],
    )
    # The HAL's start cord, held in simulation by the operator's hands.
    start_cord = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_hal_sim',
        executable='start_cord',
        name='sim_start_cord',
        output='screen',
        parameters=[use_sim_time],
    )
    # The robot's actuators node, unchanged, on the simulated bus of the
    # actuator board's firmware in Gazebo (ADR-069, ADR-070): it moves on the
    # HAL's own permission, so it needs nothing from the match directly. It
    # switches the pumps only at rest, and a pump on succeeds once the HAL
    # applies the carrying footprint and caps (ADR-047). With firmware:=false,
    # the same contract over the emulated board of galileo_hal_sim, which
    # carries the drawer the firmware does not yet (ADR-075).
    if emulated_actuators:
        actuators = Node(
            namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
            package='galileo_hal_sim',
            executable='actuators',
            name='sim_actuators',
            output='screen',
            parameters=[
                config.actuator_parameters(), config.load_parameters(),
                _measured_joints(config, emulated=True), use_sim_time,
            ],
        )
    else:
        actuators = Node(
            namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
            package='galileo_hal_can',
            executable='actuators',
            name='can_actuators',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('galileo_hal_can'),
                             'config', 'hal_can.yaml'),
                config.actuator_parameters(), config.load_parameters(),
                _measured_joints(config, emulated=False),
                {'can.channel': 'sim:' + actuator_bus},
                use_sim_time,
            ],
        )
    match = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_match',
        executable='match',
        name='match',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory('galileo_match'), 'config', 'match.yaml'),
            config.match_parameters(),
            {'side': start_side},
            use_sim_time,
        ],
    )
    # The table the robot believes, from its own actions (ADR-042): what
    # navigation drives around and the strategy records its stones on.
    game = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_game',
        executable='game',
        name='game',
        output='screen',
        parameters=[
            config.game_parameters(), {'grail_placed': grail_value != 'false'}, use_sim_time,
        ],
    )
    perception = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_perception',
        executable='perception',
        name='perception',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('galileo_perception'), 'config', 'perception.yaml',
            ),
            config.perception_parameters(),
            use_sim_time,
        ],
    )
    strategy_share = get_package_share_directory('galileo_strategy')
    themes_dir = os.path.join(strategy_share, 'themes')
    themes = sorted(
        name for name in os.listdir(themes_dir)
        if os.path.isfile(os.path.join(themes_dir, name, 'tree.xml'))
    )
    theme = LaunchConfiguration('strategy_theme').perform(context)
    # Every installed theme, each with both colours' places mirrored by
    # galileo_config: the operator picks one on the screen (ADR-030).
    try:
        strategy_themes = config.strategy_themes_parameters(
            {name: os.path.join(themes_dir, name) for name in themes}, theme)
    except ValueError as error:
        raise RuntimeError(str(error)) from error
    strategy_value = LaunchConfiguration('strategy').perform(context).lower()
    if strategy_value not in ('true', 'false'):
        raise RuntimeError("strategy must be exactly 'true' or 'false'")
    strategy = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_strategy',
        executable='strategy',
        name='strategy',
        output='screen',
        parameters=[
            os.path.join(strategy_share, 'config', 'strategy.yaml'),
            strategy_themes,
            # The actuators, positions and paces trees may name, checked at startup.
            config.actuator_parameters(), config.pace_parameters(),
            use_sim_time,
        ],
    )
    readiness = Node(
        namespace=namespace,
        remappings=ros_remappings,
        additional_env=simulation_env,
        package='galileo_hal_core',
        executable='wait_ready',
        name='hal_readiness_check',
        output='screen',
        parameters=[{'timeout': 10.0}, use_sim_time],
    )
    navigation = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_navigation',
        executable='navigation',
        name='navigation',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('galileo_navigation'),
                'config',
                'navigation.yaml',
            ),
            config.navigation_parameters(),
            use_sim_time,
        ],
    )
    start_calibration = Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_localization',
        executable='start_calibration',
        name='start_calibration',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('galileo_localization'),
                'config',
                'start_calibration.yaml',
            ),
            config.localization_parameters(),
            use_sim_time,
        ],
    )
    cleanup = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                OpaqueFunction(
                    function=_remove_temporary_world,
                    kwargs={'path': temporary_world.name},
                )
            ]
        )
    )
    critical = [
        (gazebo, 'Gazebo server exited'),
        (state_publisher, 'robot state publisher exited'),
        (clock_bridge, 'simulation clock bridge exited'),
        (odometry_bridge, 'simulation odometry bridge exited'),
        (command_bridge, 'simulation command bridge exited'),
        (navigation, 'navigation exited'),
        (start_calibration, 'start calibration exited'),
        # Its grant is what lets anything move: a silent match must not leave
        # a frozen robot behind a bringup that looks alive.
        (match, 'match exited'),
        # Its grant too: a blind robot must not drive.
        (perception, 'perception exited'),
        # Its table is what routes keep off: a silent one would leave
        # navigation steering around stones that have since moved.
        (game, 'game exited'),
        (opponents, 'simulated opponents exited'),
        (entity_bridge, 'simulation entity bridge exited'),
        (start_cord, 'simulation start cord exited'),
        # A lost actuator board ends its node (ADR-069): nothing it holds is
        # known any more.
        (actuators, 'actuator board lost'),
    ]
    if mechanism_bridge is not None:
        critical.append((mechanism_bridge, 'simulation mechanism bridge exited'))
    # The HAL owns motion, the e-stop and the public pose: losing it must take
    # the bringup down rather than leave a half-up simulation. Only the contract
    # test, which kills the HAL on purpose to prove the board stops the robot
    # once its right to drive expires, opts out with hal_critical:=false.
    if hal_critical == 'true':
        critical.append((hal, 'HAL exited'))
    simulator = [
        gazebo,
        state_publisher,
        spawn,
        clock_bridge,
        odometry_bridge,
        command_bridge,
        entity_bridge,
        opponents,
    ]
    if mechanism_bridge is not None:
        simulator.append(mechanism_bridge)
    robot_stack = [
        hal,
        # Started with the HAL: their grants must arrive before the READY probe.
        match,
        game,
        perception,
        start_cord,
        actuators,
        readiness,
        navigation,
        start_calibration,
    ]
    if strategy_value == 'true':
        critical.append((strategy, 'strategy exited'))
        robot_stack.append(strategy)
    # Otherwise the strategy editor runs the engine on its source themes, and
    # starts it again on each save (galileo_strategy_editor --sim).
    if gazebo_gui is not None:
        critical.append((gazebo_gui, 'Gazebo GUI exited'))
        simulator.append(gazebo_gui)
    # The operator's hands exist only in simulation: the screen offers to move
    # the robot only when this service answers. Not critical either.
    robot_stack.append(Node(
        namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
        package='galileo_sim_operator',
        executable='sim_operator',
        name='sim_operator',
        output='screen',
        parameters=[{
            'model': model_name,
            'seed': seed,
            'stones': stone_placements,
            'grail': grail_sdf,
            'grail_placements': grail_placements,
            'start_side': start_side,
            'envelope.position_bound': position_bound,
            'envelope.heading_bound': heading_bound,
            **{f'{side}.placement.{axis}': getattr(
                config.field.corner_placement(side), axis)
               for side in ('yellow', 'blue') for axis in ('x', 'y', 'theta')},
        }],
    ))
    if hmi_value == 'true':
        # Deliberately not critical (ADR-026): closing or crashing the operator
        # screen must never take the robot down with it.
        robot_stack.append(Node(
            namespace=namespace, remappings=ros_remappings, additional_env=simulation_env,
            package='galileo_hmi',
            executable='operator_screen',
            name='operator_screen',
            output='screen',
            parameters=[
                {
                    'side': start_side,
                    'field_config': field_path,
                    'robot_config': robot_path,
                    # A cheap 2D view in place of the Gazebo client, drawn over
                    # the same table picture as the simulated world.
                    'table_image': os.path.join(simulation_share, 'media', 'table_2027.jpg'),
                },
                # The time left is counted on the match's clock.
                use_sim_time,
            ],
        ))
    # The HAL refuses to start unless the board answers: the board boots with
    # the robot's model, so the stack waits for the spawn, then for the
    # model's first odometry: Gazebo builds the model after the spawn has
    # returned, its physics stopped meanwhile, and a HAL started then gives up
    # on a board that has not ticked yet.
    model_ready = ExecuteProcess(
        additional_env=simulation_env,
        cmd=[
            'timeout', str(MODEL_TIMEOUT),
            'gz', 'topic', '--echo', '--topic', f'{topic_prefix}/odom_raw', '--num', '1',
        ],
        name='simulation_model_ready',
        output='log',
    )
    startup: list = [
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=partial(_start_when_spawned, stack=[model_ready]),
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=model_ready,
            on_exit=partial(_start_when_moving, stack=robot_stack),
        )),
        *simulator,
    ]
    if lidar:
        critical.append((scan_bridge, 'simulation scan bridge exited'))
        # The first software render of the LiDAR freezes physics for close to
        # a second while the renderer compiles its shaders. The HAL and
        # navigation would rightly read that as stale odometry, so nothing
        # above the simulator starts before a first scan proves it is warm.
        warm_up = ExecuteProcess(
            additional_env=simulation_env,
            cmd=[
                'timeout', str(WARM_UP_TIMEOUT),
                'gz', 'topic', '--echo', '--topic', f'{topic_prefix}/scan', '--num', '1',
            ],
            name='simulation_warm_up',
            output='log',
        )
        startup = [
            RegisterEventHandler(OnProcessExit(
                target_action=warm_up,
                on_exit=partial(_start_when_warm, stack=robot_stack),
            )),
            *simulator,
            scan_bridge,
            warm_up,
        ]
    # Every handler is registered before any process starts.
    return [
        LogInfo(msg=(
            f'Robot spawned at x={spawn_pose.x:.3f} y={spawn_pose.y:.3f} '
            f'theta={spawn_pose.theta:.3f} ({placement})'
        )),
        cleanup,
        _one_shot_handler(spawn, 'robot spawn failed'),
        _one_shot_handler(readiness, 'HAL did not become ready'),
        *(_critical_process_handler(process, reason) for process, reason in critical),
        *startup,
    ]


def generate_launch_description() -> LaunchDescription:
    """Build the simulation-only bringup."""
    field_path, robot_path = installed_config_paths()
    return LaunchDescription(
        [
            DeclareLaunchArgument('gui', default_value='true'),
            DeclareLaunchArgument('namespace', default_value=''),
            DeclareLaunchArgument(
                'hal_critical',
                default_value='true',
                description='shut the bringup down when the HAL exits',
            ),
            DeclareLaunchArgument(
                'start_side',
                default_value='yellow',
                description='yellow or its generated blue mirror',
            ),
            DeclareLaunchArgument(
                'placement',
                default_value='auto',
                description='spawn at the start pose, or at a random hand placement '
                'near the table corner, before the start sequence; auto: corner '
                'with the operator screen, start otherwise',
            ),
            DeclareLaunchArgument(
                'hmi',
                default_value='false',
                description='open the operator touch screen in a window',
            ),
            DeclareLaunchArgument(
                'strategy_theme',
                default_value='walls',
                description='galileo_strategy theme played until the operator picks another',
            ),
            DeclareLaunchArgument(
                'firmware',
                default_value='false',
                description='the actuator board in Gazebo: true, its firmware under '
                'galileo_hal_can (ADR-070), refused while it carries no drawer; '
                'false, the board emulated by galileo_hal_sim, drawer included '
                '(ADR-075). The motor board is always its firmware',
            ),
            DeclareLaunchArgument(
                'strategy',
                default_value='true',
                description='run the strategy engine; false leaves it to the strategy '
                'editor, which plays its source themes and restarts it on each save',
            ),
            DeclareLaunchArgument(
                'odometry_stress',
                default_value='false',
                description='simulate an uncalibrated robot instead of a calibrated one: '
                'the stress profile of galileo_sim_motors/config/sensors.yaml',
            ),
            DeclareLaunchArgument(
                'real_time_factor',
                default_value='1.0',
                description='ceiling of the simulation speed, in (0, 1]; below 1 only to '
                'prove the HAL and the firmware stay coherent when Gazebo lags (ADR-054)',
            ),
            DeclareLaunchArgument(
                'lidar',
                default_value='computed',
                description='computed: the scan sees the simulated opponents only, '
                'without rendering; rendered: Gazebo renders it, seeing every model '
                'but pausing physics at times, see docs/project/status.md',
            ),
            DeclareLaunchArgument(
                'grail',
                default_value='auto',
                description="stand the team's Graal on its pallet in the throne room, "
                'where field.yaml puts it (ADR-060): true from the start, match once '
                'the match is armed, auto: true with the operator screen and a robot '
                'that carries a Graal lift, false otherwise (ADR-067)',
            ),
            DeclareLaunchArgument(
                'stones',
                default_value='true',
                description='stand the initial stones of game_map on the table; '
                'false leaves it bare, for sensor checks against a known object',
            ),
            DeclareLaunchArgument(
                'placement_seed',
                default_value='',
                description='seed of the random corner placement; empty draws a new one',
            ),
            DeclareLaunchArgument('field_config', default_value=field_path),
            DeclareLaunchArgument('robot_config', default_value=robot_path),
            OpaqueFunction(function=_launch_setup),
        ]
    )
