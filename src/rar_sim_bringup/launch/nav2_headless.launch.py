"""Headless simulation plus Nav2 (localization + navigation), no RViz, no GUI.

Starts sim_headless.launch.py at the Nav2 start pose (-2.0, -0.5, yaw 0) and nav2_bringup's bringup_launch.py with
this package's map (unchanged copy of nav2_bringup maps/tb3_sandbox) and params (upstream copy with 'RAR:' overrides).
Nodes run as separate processes (use_composition False) so command-path components can be observed individually;
respawn is off so a crash stays visible. Command path: controller_server -> cmd_vel_nav -> velocity_smoother
-> cmd_vel_smoothed -> collision_monitor -> /cmd_vel -> ros_gz_bridge -> DiffDrive.
Upstream docking_server publishes directly on /cmd_vel (a second, unbounded owner of the robot command); a
node-targeted remap sends it to cmd_vel_nav so every Nav2 command passes the smoother and the collision monitor.

Task 7: x_pose, y_pose and yaw (default START_POSE) set the spawn pose and AMCL's initial pose together. For a
non-default pose, a temporary copy of params_file is used in which only the AMCL `initial_pose:` line differs.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from rar_sim_bringup.nav2_checks import with_initial_pose

START_POSE = ('-2.0', '-0.5', '0.0')  # must match amcl initial_pose in params/nav2_params.yaml


def _nav2(context):
    pose = tuple(float(LaunchConfiguration(k).perform(context)) for k in ('x_pose', 'y_pose', 'yaw'))
    params = LaunchConfiguration('params_file').perform(context)
    actions = []
    if pose != tuple(float(v) for v in START_POSE):
        with open(params) as f:
            text = with_initial_pose(f.read(), *pose)
        fd, params = tempfile.mkstemp(prefix='rar_nav2_params_', suffix='.yaml')
        with os.fdopen(fd, 'w') as f:
            f.write(text)
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _, p=params: os.path.exists(p) and os.remove(p))])))
    nav2 = get_package_share_directory('nav2_bringup')
    actions.append(GroupAction([SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'), IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': LaunchConfiguration('map'),
                          'params_file': params,
                          'use_sim_time': 'True', 'autostart': 'True', 'slam': 'False',
                          'use_composition': 'False', 'use_respawn': 'False',
                          'log_level': LaunchConfiguration('log_level')}.items())]))
    return actions


def _fastdds_profile(context):
    """Task 6.2: service reply-writer profile (config/fastdds_service_reply.xml) unless the user set their own file."""
    if os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        return []
    return [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(
        get_package_share_directory('rar_sim_bringup'), 'config', 'fastdds_service_reply.xml'))]


def generate_launch_description():
    pkg = get_package_share_directory('rar_sim_bringup')
    return LaunchDescription([
        OpaqueFunction(function=_fastdds_profile),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'tb3_sandbox.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'params', 'nav2_params.yaml')),
        DeclareLaunchArgument('ground_truth', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('x_pose', default_value=START_POSE[0], description='Start x (m, map = world)'),
        DeclareLaunchArgument('y_pose', default_value=START_POSE[1], description='Start y (m, map = world)'),
        DeclareLaunchArgument('yaw', default_value=START_POSE[2], description='Start yaw (rad, map = world)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim_headless.launch.py')),
            launch_arguments={'x_pose': LaunchConfiguration('x_pose'), 'y_pose': LaunchConfiguration('y_pose'),
                              'yaw': LaunchConfiguration('yaw'),
                              'ground_truth': LaunchConfiguration('ground_truth')}.items()),
        OpaqueFunction(function=_nav2),
    ])
