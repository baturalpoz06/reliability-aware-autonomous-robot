"""Task 9 micro-experiment launch file: one child that exits by itself after `t` seconds, and an OnShutdown handler
that writes `marker` (stand-in for sim_headless.launch.py's world-file removal). No ROS nodes, no Gazebo."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration


def _mark(context):
    with open(LaunchConfiguration('marker').perform(context), 'w') as f:
        f.write('shutdown handled\n')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('t', default_value='1.0'),
        DeclareLaunchArgument('marker'),
        ExecuteProcess(cmd=['sleep', LaunchConfiguration('t')], output='screen'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_mark)])),
    ])
