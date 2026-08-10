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

import glob
import os
import tempfile

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from galileo_config import installed_config_paths, load_project_config
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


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


def _launch_setup(context: LaunchContext, *_args: object, **_kwargs: object) -> list:
    gui_value = LaunchConfiguration('gui').perform(context).lower()
    if gui_value not in ('true', 'false'):
        raise RuntimeError("gui must be exactly 'true' or 'false'")
    start_side = LaunchConfiguration('start_side').perform(context).lower()
    field_path = LaunchConfiguration('field_config').perform(context)
    robot_path = LaunchConfiguration('robot_config').perform(context)
    config = load_project_config(field_path, robot_path)
    start = config.field.start_pose(start_side)

    simulation_share = get_package_share_directory('galileo_simulation')
    description_share = get_package_share_directory('galileo_description')
    hal_share = get_package_share_directory('galileo_hal_sim')

    world_document = xacro.process_file(
        os.path.join(simulation_share, 'worlds', 'table.sdf'),
        mappings=config.world_xacro_mappings(headless=gui_value == 'false'),
    )
    robot_document = xacro.process_file(
        os.path.join(description_share, 'urdf', 'galileo.urdf.xacro'),
        mappings=config.robot_xacro_mappings(),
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
    gazebo = ExecuteProcess(
        cmd=[
            _gazebo_executable('gz-sim-server'),
            temporary_world.name,
            '-r',
            '-v',
            '1',
            '-s',
        ],
        name='gazebo_server',
        output='screen',
    )
    gazebo_gui = None
    if gui_value == 'true':
        gazebo_gui = ExecuteProcess(
            cmd=[_gazebo_executable('gz-sim-gui-client'), '-v', '1'],
            name='gazebo_gui',
            output='screen',
        )
    use_sim_time = {'use_sim_time': True}
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_document.toxml()}, use_sim_time],
    )
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_galileo',
        output='screen',
        arguments=[
            '-topic', 'robot_description', '-name', 'galileo',
            '-x', str(start.x), '-y', str(start.y), '-z', '0.0',
            '-Y', str(start.theta),
        ],
    )
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_clock_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
    )
    odometry_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_odometry_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            '/sim/odom_raw@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
    )
    command_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='simulation_command_bridge',
        output='screen',
        parameters=[use_sim_time],
        arguments=[
            '/sim/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
    )
    controller_config = os.path.join(hal_share, 'config', 'hal_sim.yaml')
    watchdog = Node(
        package='galileo_hal_sim',
        executable='cmd_watchdog',
        name='sim_command_watchdog',
        output='screen',
        parameters=[controller_config, use_sim_time],
    )
    hal = Node(
        package='galileo_hal_sim',
        executable='hal_sim',
        name='hal_sim',
        output='screen',
        parameters=[
            controller_config,
            config.hal_parameters(start_side),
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
    actions = [
        cleanup,
        _critical_process_handler(gazebo, 'Gazebo server exited'),
        _critical_process_handler(
            watchdog,
            'simulation command watchdog exited',
        ),
        _critical_process_handler(
            clock_bridge,
            'simulation clock bridge exited',
        ),
        _critical_process_handler(
            odometry_bridge,
            'simulation odometry bridge exited',
        ),
        _critical_process_handler(
            command_bridge,
            'simulation command bridge exited',
        ),
        gazebo,
        state_publisher,
        spawn,
        clock_bridge,
        odometry_bridge,
        command_bridge,
        watchdog,
        hal,
    ]
    if gazebo_gui is not None:
        actions.insert(
            2,
            _critical_process_handler(gazebo_gui, 'Gazebo GUI exited'),
        )
        actions.append(gazebo_gui)
    return actions


def generate_launch_description() -> LaunchDescription:
    """Build the simulation-only bringup."""
    field_path, robot_path = installed_config_paths()
    return LaunchDescription(
        [
            DeclareLaunchArgument('gui', default_value='true'),
            DeclareLaunchArgument(
                'start_side',
                default_value='yellow',
                description='yellow or its generated blue mirror',
            ),
            DeclareLaunchArgument('field_config', default_value=field_path),
            DeclareLaunchArgument('robot_config', default_value=robot_path),
            OpaqueFunction(function=_launch_setup),
        ]
    )
