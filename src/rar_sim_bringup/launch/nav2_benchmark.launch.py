"""Task 12B: BENCHMARK-ONLY launch with real-stream fault injection (opt-in; the shipped launches are unchanged).

  ros2 launch rar_sim_bringup nav2_benchmark.launch.py arm:=baseline|proposed gate_dir:=<run dir> [x_pose:=...]

Both arms:
  * node-targeted remaps on the Gazebo bridge only: its ROS outputs /scan, /odom, /tf become /rar_raw/scan, /rar_raw/odom,
    /rar_raw/tf (the gz-side topics, /imu, /clock, /joint_states and the /cmd_vel route are untouched);
  * rar_stream_relay republishes them onto the real /scan, /odom and /tf (stream_faults.py), so it is the only
    publisher of /scan and /odom and the only source of odom -> base_footprint, and every consumer (AMCL, costmaps,
    controller, BT, Collision Monitor, reliability monitor) gets the same stream;
  * isolated_imu:=true (diagnostic-fault category) also starts the Task 11B.1 IMU relay /imu -> /rar_fault/imu
    (gate <gate_dir>/gate_isolated_imu) in BOTH arms; only the proposed monitor/supervisor read it.
arm:=baseline includes nav2_headless.launch.py, arm:=proposed nav2_enforced.launch.py (reliability nodes on). Everything
else (params, map, BT, Collision Monitor, watchdog, robot, world) is the shipped default. Simulation only.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap

BRIDGE_NODE = 'ros_gz_bridge'       # node name of nav2_minimal_tb3_sim's parameter_bridge
RAW = {'/scan': '/rar_raw/scan', '/odom': '/rar_raw/odom', '/tf': '/rar_raw/tf'}
PASS = ('x_pose', 'y_pose', 'yaw', 'log_level')
ARMS = {'baseline': 'nav2_headless.launch.py', 'proposed': 'nav2_enforced.launch.py',
        # Task 13 (V2): all on the V1 enforced stack; they differ only in the opt-in components
        'v2': 'nav2_enforced.launch.py', 'v2fixed': 'nav2_enforced.launch.py', 'retry': 'nav2_enforced.launch.py',
        'v2legacy': 'nav2_enforced.launch.py'}
# Task 14: 'v2' etc. use the current defaults (causal attribution, sampled clock); 'v2legacy' reproduces the Task 13 V2
# manager behaviour (window attribution, /clock subscription) as the historical reference arm.
V2_ARGS = {'v2': {'supervisor_recovery_policy': 'adaptive', 'start_mission_manager': 'true',
                  'mission_policy': 'fault_aware'},
           'v2fixed': {'supervisor_recovery_policy': 'fixed', 'start_mission_manager': 'true',
                       'mission_policy': 'fault_aware'},
           'retry': {'supervisor_recovery_policy': 'fixed', 'start_mission_manager': 'true',
                     'mission_policy': 'generic'},
           'v2legacy': {'supervisor_recovery_policy': 'adaptive', 'start_mission_manager': 'true',
                        'mission_policy': 'fault_aware', 'mission_attribution': 'window',
                        'mission_clock_mode': 'subscription'}}


def _setup(context):
    arm = LaunchConfiguration('arm').perform(context)
    if arm not in ARMS:
        raise RuntimeError('arm must be one of %s, got %r' % (sorted(ARMS), arm))
    gate_dir = LaunchConfiguration('gate_dir').perform(context)
    if not os.path.isdir(gate_dir):
        raise RuntimeError('gate_dir %s does not exist' % gate_dir)
    isolated = LaunchConfiguration('isolated_imu').perform(context).lower() in ('true', '1')
    pkg = get_package_share_directory('rar_sim_bringup')
    args = {k: LaunchConfiguration(k) for k in PASS}
    if arm != 'baseline' and isolated:
        args['monitored_imu_topic'] = '/rar_fault/imu'
    if arm in V2_ARGS:
        args.update(V2_ARGS[arm])
        args['mission_event_log'] = os.path.join(gate_dir, 'mission_events.jsonl')
    actions = [
        GroupAction([SetRemap(src='%s:%s' % (BRIDGE_NODE, a), dst=b) for a, b in RAW.items()] + [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', ARMS[arm])),
                                     launch_arguments=args.items())]),
        ExecuteProcess(cmd=[sys.executable, '-m', 'rar_sim_bringup.stream_relay', '--gate-dir', gate_dir],
                       name='rar_stream_relay', output='screen'),
    ]
    if isolated:
        actions.append(ExecuteProcess(
            cmd=[sys.executable, '-m', 'rar_sim_bringup.fault_relay', '--relay', 'imu',
                 '--gate-file', os.path.join(gate_dir, 'gate_isolated_imu'),
                 '--count-file', os.path.join(gate_dir, 'relay_imu_counts.json')],
            name='rar_fault_relay_imu', output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm', description='baseline | proposed | v2 | v2fixed | retry | v2legacy (required)'),
        DeclareLaunchArgument('gate_dir', description='existing run directory for gate and count files (required)'),
        DeclareLaunchArgument('isolated_imu', default_value='false'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_setup),
    ])
