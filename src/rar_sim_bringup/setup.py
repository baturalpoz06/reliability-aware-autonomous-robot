from glob import glob

from setuptools import find_packages, setup

package_name = 'rar_sim_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.sdf.xacro')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/params', glob('params/*.yaml')),
        ('share/' + package_name + '/config', glob('config/*.xml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Baturalp Oz',
    maintainer_email='baturalpoz2606@gmail.com',
    description='Headless TurtleBot3 simulation baseline and smoke tests.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rar_imu_scenarios = rar_sim_bringup.scenario_probe:main',
            'rar_move = rar_sim_bringup.manual_motion:main',
            'rar_baseline_experiments = rar_sim_bringup.baseline_experiments:main',
            'rar_wheelsep_ab = rar_sim_bringup.wheel_separation_ab:main',
            'rar_nav2_experiment = rar_sim_bringup.nav2_experiment:main',
            'rar_watchdog_experiment = rar_sim_bringup.watchdog_experiment:main',
            'rar_sensor_health = rar_sim_bringup.sensor_health_monitor:main',
            'rar_sensor_fault_injector = rar_sim_bringup.sensor_fault_injector:main',
            'rar_safety_supervisor = rar_sim_bringup.safety_supervisor_node:main',
            'rar_velocity_limiter = rar_sim_bringup.velocity_limiter_node:main',
            'rar_benchmark = rar_sim_bringup.benchmark_harness:main',
            'rar_benchmark_campaign = rar_sim_bringup.benchmark_campaign:main',
            'rar_mission_manager = rar_sim_bringup.mission_manager_node:main',
        ],
    },
)
