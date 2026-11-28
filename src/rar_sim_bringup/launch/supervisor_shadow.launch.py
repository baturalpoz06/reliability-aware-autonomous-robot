"""Task 11A: the reliability-aware safety supervisor in SHADOW MODE (decides and reports; commands nothing).

Start a simulation and a sensor-health monitor separately (e.g. sim_headless.launch.py plus
sensor_health_demo.launch.py). Defaults watch the demo's live monitor:

  ros2 launch rar_sim_bringup supervisor_shadow.launch.py
  ros2 launch rar_sim_bringup supervisor_shadow.launch.py input_topic:=/rar_fault/diagnostics \\
      expected_prefix:=sensor_health_faulted lidar_topic:=/rar_fault/scan imu_topic:=/rar_fault/imu \\
      odom_topic:=/rar_fault/odom output_topic:=/rar_fault/supervisor name:=rar_safety_supervisor_faulted
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

ARGS = {'input_topic': '/diagnostics', 'expected_prefix': 'sensor_health_live',
        'output_topic': '/rar_supervisor/diagnostics',
        'lidar_topic': '/scan', 'imu_topic': '/imu', 'odom_topic': '/odom', 'name': 'rar_safety_supervisor'}


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [
        Node(package='rar_sim_bringup', executable='rar_safety_supervisor', name=LaunchConfiguration('name'),
             output='screen',
             parameters=[{'mode': 'shadow', **{k: LaunchConfiguration(k) for k in ARGS if k != 'name'}}])])
