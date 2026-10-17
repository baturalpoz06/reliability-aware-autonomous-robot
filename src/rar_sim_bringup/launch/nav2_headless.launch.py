"""Headless simulation plus Nav2 (localization + navigation), no RViz, no GUI.

Starts sim_headless.launch.py at the Nav2 start pose (-2.0, -0.5, yaw 0) and nav2_bringup's bringup_launch.py with
this package's map (unchanged copy of nav2_bringup maps/tb3_sandbox) and params (upstream copy with 'RAR:' overrides).
Nodes run as separate processes (use_composition False) so command-path components can be observed individually;
respawn is off so a crash stays visible. Command path: controller_server -> cmd_vel_nav -> velocity_smoother
-> cmd_vel_smoothed -> collision_monitor -> /cmd_vel -> ros_gz_bridge -> DiffDrive.
Upstream docking_server publishes directly on /cmd_vel (a second, unbounded owner of the robot command); a
node-targeted remap sends it to cmd_vel_nav so every Nav2 command passes the smoother and the collision monitor.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap

START_POSE = ('-2.0', '-0.5', '0.0')  # must match amcl initial_pose in params/nav2_params.yaml


def _fastdds_profile(context):
    """Task 6.2: service reply-writer profile (config/fastdds_service_reply.xml) unless the user set their own file."""
    if os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        return []
    return [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(
        get_package_share_directory('rar_sim_bringup'), 'config', 'fastdds_service_reply.xml'))]


def generate_launch_description():
    pkg = get_package_share_directory('rar_sim_bringup')
    nav2 = get_package_share_directory('nav2_bringup')
    return LaunchDescription([
        OpaqueFunction(function=_fastdds_profile),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'tb3_sandbox.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'params', 'nav2_params.yaml')),
        DeclareLaunchArgument('ground_truth', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim_headless.launch.py')),
            launch_arguments={'x_pose': START_POSE[0], 'y_pose': START_POSE[1], 'yaw': START_POSE[2],
                              'ground_truth': LaunchConfiguration('ground_truth')}.items()),
        GroupAction([SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'), IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'),
                              'params_file': LaunchConfiguration('params_file'),
                              'use_sim_time': 'True', 'autostart': 'True', 'slam': 'False',
                              'use_composition': 'False', 'use_respawn': 'False',
                              'log_level': LaunchConfiguration('log_level')}.items())]),
    ])
