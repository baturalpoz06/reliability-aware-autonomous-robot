"""Task 10A sensor-health fault demo (start a simulation separately, e.g. sim_headless.launch.py).

Starts, all with use_sim_time:=true:
  - sensor_health_live:   monitor on the live /scan, /imu, /odom (baseline; must stay HEALTHY)
  - three fault injectors: /scan, /imu, /odom -> /rar_fault/{scan,imu,odom} with deterministic schedules
  - sensor_health_faulted: monitor on the isolated /rar_fault/* topics, reporting on /rar_fault/diagnostics
Live topics are only read; nothing here publishes on a topic that Nav2, the bridge, the watchdog or DiffDrive consume.
The default schedules (simulation seconds) are the Task 10A smoke-test schedules; override with lidar_schedule:=...
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SCHEDULES = {
    'lidar': '[{"kind": "drop", "start_s": 20.0, "end_s": 23.0}, {"kind": "corrupt", "start_s": 34.0, "end_s": 36.0}]',
    'imu': '[{"kind": "drop", "start_s": 26.0, "end_s": 27.0}, {"kind": "corrupt", "start_s": 38.0, "end_s": 39.0}]',
    'odom': '[{"kind": "drop", "start_s": 30.0, "end_s": 31.5}, {"kind": "corrupt", "start_s": 41.0, "end_s": 42.0}]',
}
LIVE = {'lidar': '/scan', 'imu': '/imu', 'odom': '/odom'}


def generate_launch_description():
    args = [DeclareLaunchArgument('%s_schedule' % s, default_value=v) for s, v in SCHEDULES.items()]
    args.append(DeclareLaunchArgument('seed', default_value='10'))
    nodes = [Node(package='rar_sim_bringup', executable='rar_sensor_health', name='sensor_health_live', output='screen',
                  parameters=[{'use_sim_time': True, 'diagnostic_prefix': 'sensor_health_live'}])]
    for sensor, live in LIVE.items():
        nodes.append(Node(
            package='rar_sim_bringup', executable='rar_sensor_fault_injector', name='fault_injector_%s' % sensor,
            output='screen',
            parameters=[{'use_sim_time': True, 'sensor': sensor, 'input_topic': live,
                         'output_topic': '/rar_fault' + live,
                         # a JSON string: without value_type=str launch_ros would parse it as YAML (a list of
                         # dicts), which is not a valid parameter type (found in smoke run t10s_01)
                         'schedule': ParameterValue(LaunchConfiguration('%s_schedule' % sensor), value_type=str),
                         'seed': LaunchConfiguration('seed')}]))
    nodes.append(Node(package='rar_sim_bringup', executable='rar_sensor_health', name='sensor_health_faulted',
                      output='screen',
                      parameters=[{'use_sim_time': True, 'diagnostic_prefix': 'sensor_health_faulted',
                                   'lidar_topic': '/rar_fault/scan', 'imu_topic': '/rar_fault/imu',
                                   'odom_topic': '/rar_fault/odom',
                                   # injected faults must not reach the production /diagnostics (a future
                                   # supervisor would react to them); t10s_02 still used /diagnostics
                                   'diagnostics_topic': '/rar_fault/diagnostics'}]))
    return LaunchDescription(args + nodes)
