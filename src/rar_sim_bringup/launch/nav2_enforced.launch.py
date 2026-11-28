"""Task 11B: OPT-IN reliability-aware velocity enforcement on top of the unchanged nav2_headless.launch.py.

Adds one stage to the command chain with a node-targeted remap of the Collision Monitor's input (nothing else is
remapped, no parameter file is changed):

  velocity_smoother -> /cmd_vel_smoothed -> rar_velocity_limiter -> /cmd_vel_limited -> collision_monitor -> /cmd_vel
  -> ros_gz_bridge -> CmdVelWatchdog (gz) -> /cmd_vel_guarded -> DiffDrive

With start_reliability_nodes:=true (default) it also starts the live sensor-health monitor (/diagnostics), the
shadow-mode supervisor on it and the limiter. Experiments that need to kill or replace them individually start them
themselves (start_reliability_nodes:=false). Simulation only; not a safety guarantee.

  ros2 launch rar_sim_bringup nav2_enforced.launch.py

Task 11B.1 (test infrastructure, opt-in): monitored_imu_topic / monitored_odom_topic (defaults /imu and /odom = the
live streams) select the IMU / odometry topic watched by BOTH the monitor and the supervisor, so an experiment can point
them at an isolated /rar_fault/* relay while Nav2 keeps the live sensors. At the defaults no parameter is passed and the
two nodes are started exactly as before (the monitor's own default is the relative name 'imu'/'odom', the supervisor's
'/imu'/'/odom'; both resolve to the live topics).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

PASS = ('x_pose', 'y_pose', 'yaw', 'log_level')
LIVE_DEFAULTS = {'imu_topic': ('monitored_imu_topic', '/imu'), 'odom_topic': ('monitored_odom_topic', '/odom')}


def _reliability_nodes(context):
    override = {}
    for param, (arg, default) in LIVE_DEFAULTS.items():
        value = LaunchConfiguration(arg).perform(context)
        if value != default:                      # at the live default nothing is passed (unchanged behaviour)
            override[param] = value
    start = IfCondition(LaunchConfiguration('start_reliability_nodes'))
    sup_params = {'mode': 'shadow', 'expected_prefix': 'sensor_health'}
    policy = LaunchConfiguration('supervisor_recovery_policy').perform(context)
    if policy != 'fixed':                         # Task 13 (V2, opt-in); at the default nothing is passed
        sup_params['recovery_policy'] = policy
    extra = []
    if LaunchConfiguration('start_mission_manager').perform(context).lower() in ('true', '1'):
        clock_mode = LaunchConfiguration('mission_clock_mode').perform(context)
        mm_params = {'policy': LaunchConfiguration('mission_policy').perform(context),
                     'attribution': LaunchConfiguration('mission_attribution').perform(context),
                     'clock_mode': clock_mode,
                     # Task 14: the sampled clock takes sim time from supervisor decisions; no full-rate /clock
                     'use_sim_time': clock_mode == 'subscription'}
        log = LaunchConfiguration('mission_event_log').perform(context)
        if log:
            mm_params['event_log_path'] = log
        extra.append(Node(package='rar_sim_bringup', executable='rar_mission_manager', name='rar_mission_manager',
                          output='screen', parameters=[mm_params], condition=start))
    return [
        Node(package='rar_sim_bringup', executable='rar_sensor_health', name='sensor_health_monitor', output='screen',
             parameters=[dict({'use_sim_time': True}, **override)], condition=start),
        Node(package='rar_sim_bringup', executable='rar_safety_supervisor', name='rar_safety_supervisor',
             output='screen', parameters=[dict(sup_params, **override)],
             condition=start),
        Node(package='rar_sim_bringup', executable='rar_velocity_limiter', name='rar_velocity_limiter', output='screen',
             condition=start),
    ] + extra


def generate_launch_description():
    pkg = get_package_share_directory('rar_sim_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('start_reliability_nodes', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('monitored_imu_topic', default_value='/imu'),
        DeclareLaunchArgument('monitored_odom_topic', default_value='/odom'),
        # Task 13 (V2, opt-in): adaptive supervisor recovery and the fault-aware mission manager
        DeclareLaunchArgument('supervisor_recovery_policy', default_value='fixed'),
        DeclareLaunchArgument('start_mission_manager', default_value='false'),
        DeclareLaunchArgument('mission_policy', default_value='fault_aware'),
        DeclareLaunchArgument('mission_event_log', default_value=''),
        DeclareLaunchArgument('mission_attribution', default_value='causal'),
        DeclareLaunchArgument('mission_clock_mode', default_value='sampled'),
        GroupAction([
            SetRemap(src='collision_monitor:cmd_vel_smoothed', dst='cmd_vel_limited'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'nav2_headless.launch.py')),
                launch_arguments={k: LaunchConfiguration(k) for k in PASS}.items())]),
        OpaqueFunction(function=_reliability_nodes),
    ])
