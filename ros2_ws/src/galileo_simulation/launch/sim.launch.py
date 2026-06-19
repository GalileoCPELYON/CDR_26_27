"""Lance la simulation Gazebo : monde table 3x2, robot Galileo, ponts ROS<->gz.

Le robot est spawné à la pose de départ (provisoire ; sera lu depuis field.yaml
en bringup plus tard). Le pont expose /odom (gz->ROS) et /cmd_vel (ROS->gz) ;
ces topics sont SOUS le HAL (galileo_hal_sim les consomme/produit).

Argument `gui` : true (défaut) = interface Gazebo ; false = serveur seul (headless).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    use_sim_time = {"use_sim_time": True}
    headless = LaunchConfiguration("gui").perform(context).lower() in ("false", "0", "no")

    pkg_sim = FindPackageShare("galileo_simulation")
    pkg_desc = FindPackageShare("galileo_description")
    pkg_ros_gz = FindPackageShare("ros_gz_sim")

    world = PathJoinSubstitution([pkg_sim, "worlds", "table.sdf"]).perform(context)
    xacro_file = PathJoinSubstitution([pkg_desc, "urdf", "galileo.urdf.xacro"])
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    # -r : démarre la physique ; -s : serveur seul (pas de GUI) ; -v1 : warnings.
    gz_args = f"{world} -r -v1" + (" -s" if headless else "")
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ros_gz, "launch", "gz_sim.launch.py"]).perform(context)
        ),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}, use_sim_time],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-name", "galileo",
            # Pose de départ PROVISOIRE (cf. field.yaml start_pose.yellow).
            "-x", "0.25", "-y", "0.25", "-z", "0.05",
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[use_sim_time],
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        ],
    )

    return [gz_sim, robot_state_publisher, spawn, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true",
                              description="Interface Gazebo (false = headless, serveur seul)."),
        OpaqueFunction(function=launch_setup),
    ])
