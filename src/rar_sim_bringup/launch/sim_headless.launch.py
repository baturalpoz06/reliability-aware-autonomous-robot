"""Headless TurtleBot3 waffle simulation: Gazebo server, ros_gz bridge, robot_state_publisher. No Nav2, no GUI.

Reuses the installed nav2_minimal_tb3_sim world, bridge config, spawn launch and URDF; only the robot SDF
defaults to this package's override (IMU attached, wheel_separation 0.288, actuator-side command watchdog from
rar_gz_watchdog between the bridge and DiffDrive; GZ_SIM_SYSTEM_PLUGIN_PATH is extended so gz can load it). ground_truth:=true enables the
world's SceneBroadcaster (xacro arg headless:=false) so link and model poses are published on /world/default/dynamic_pose/info;
the server still runs without a GUI.
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _gazebo_server(context):
    tb3_sim = get_package_share_directory('nav2_minimal_tb3_sim')
    ground_truth = LaunchConfiguration('ground_truth').perform(context).lower() in ('true', '1')
    fd, world_sdf = tempfile.mkstemp(prefix='rar_world_', suffix='.sdf')
    os.close(fd)
    # Generate the world synchronously so the file exists before gz starts.
    subprocess.run(
        ['xacro', '-o', world_sdf, 'headless:=' + ('false' if ground_truth else 'true'),
         os.path.join(tb3_sim, 'worlds', 'tb3_sandbox.sdf.xacro')],
        check=True)
    server = ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '-v3', world_sdf], output='screen')
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _: os.path.exists(world_sdf) and os.remove(world_sdf))]))
    return [server, cleanup]


def _fastdds_profile(context):
    """Task 6.2: service reply-writer profile (config/fastdds_service_reply.xml) unless the user set their own file."""
    if os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        return []
    return [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(
        get_package_share_directory('rar_sim_bringup'), 'config', 'fastdds_service_reply.xml'))]


def generate_launch_description():
    pkg = get_package_share_directory('rar_sim_bringup')
    tb3_sim = get_package_share_directory('nav2_minimal_tb3_sim')
    with open(os.path.join(tb3_sim, 'urdf', 'turtlebot3_waffle.urdf'), 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_sdf',
            default_value=os.path.join(pkg, 'models', 'turtlebot3_waffle_rar.sdf.xacro'),
            description='Robot SDF xacro to spawn (default: IMU-fixed override with wheel_separation 0.288 and the '
                        'command watchdog; turtlebot3_waffle_imu_sep288.sdf.xacro is the same model without the '
                        'watchdog, turtlebot3_waffle_imu_fixed.sdf.xacro the 0.287 reference)'),
        DeclareLaunchArgument('x_pose', default_value='-2.00', description='Spawn x (m, world frame)'),
        DeclareLaunchArgument('y_pose', default_value='-0.50', description='Spawn y (m, world frame)'),
        DeclareLaunchArgument('yaw', default_value='0.00', description='Spawn yaw (rad, world frame)'),
        DeclareLaunchArgument(
            'ground_truth', default_value='true',
            description='Enable SceneBroadcaster ground-truth poses (server stays headless)'),
        OpaqueFunction(function=_fastdds_profile),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3_sim, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(tb3_sim)),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',
                                  os.path.join(get_package_prefix('rar_gz_watchdog'), 'lib')),
        OpaqueFunction(function=_gazebo_server),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3_sim, 'launch', 'spawn_tb3.launch.py')),
            launch_arguments={'robot_sdf': LaunchConfiguration('robot_sdf'),
                              'x_pose': LaunchConfiguration('x_pose'),
                              'y_pose': LaunchConfiguration('y_pose'),
                              'yaw': LaunchConfiguration('yaw')}.items()),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': robot_description}]),
    ])
