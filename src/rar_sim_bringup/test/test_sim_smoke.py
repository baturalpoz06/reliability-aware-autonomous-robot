"""Simulation smoke tests: one bounded headless launch, scenarios A/C/B, then explicit shutdown checks.

RAR_SKIP_SIM=1 skips these tests (reported as skipped, never as passed).
RAR_SMOKE_VARIANT=original runs them against the unpatched upstream model; IMU checks must then fail.
"""

import glob
import os
import subprocess
import tempfile
import time

import pytest

from rar_sim_bringup import criteria
from rar_sim_bringup.scenario_probe import ORIGINAL_SDF, run_scenarios, sim_env
from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

DOMAIN_ID = 100 + os.getpid() % 100  # avoid collisions between concurrent runs


@pytest.fixture(scope='module')
def sim_run(tmp_path_factory):
    env = sim_env(DOMAIN_ID, 'rar_smoke_%d' % os.getpid())
    saved_env = dict(os.environ)
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py', 'ground_truth:=true']
    if os.environ.get('RAR_SMOKE_VARIANT') == 'original':
        cmd.append('robot_sdf:=' + ORIGINAL_SDF)
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    log = str(tmp_path_factory.mktemp('sim') / 'launch.log')
    sim = SimSession(cmd, env, log)
    sim.start()
    metrics, error = None, None
    try:
        time.sleep(5.0)
        metrics, _ = run_scenarios()
    except Exception as e:  # noqa: BLE001 - surfaced by test_simulation_startup
        error = repr(e)
    finally:
        stop_result = sim.stop()
        os.environ.clear()
        os.environ.update(saved_env)
    leftovers = '\n'.join(leftover_sim_processes())
    worlds_after = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    checks = {c['name']: c for c in criteria.evaluate(metrics)} if metrics else {}
    print('launch log:', log)
    return {'metrics': metrics, 'error': error, 'checks': checks, 'stop_result': stop_result,
            'group_alive': sim.group_alive(), 'leftovers': leftovers.strip(),
            'new_world_files': sorted(worlds_after - worlds_before)}


def _require(run, *names):
    assert run['metrics'] is not None, 'no metrics: %s' % run['error']
    failed = {n: run['checks'][n] for n in names if not run['checks'][n]['pass']}
    assert not failed, failed


def test_1_simulation_startup(sim_run):
    assert sim_run['error'] is None, sim_run['error']
    assert sim_run['metrics']['ready_after_s'] is not None


def test_2_clock_progression(sim_run):
    _require(sim_run, 'clock_advances_rtf')


def test_3_lidar_message_validity(sim_run):
    _require(sim_run, 'scan_valid')


def test_4_odometry_and_motion_response(sim_run):
    _require(sim_run, 'translation_gt_moved', 'translation_odom_vs_gt', 'translation_gt_heading',
             'rotation_odom_vs_cmd', 'rotation_gt_vs_cmd')


def test_5_imu_physical_response(sim_run):
    _require(sim_run, 'imu_stamps_increasing', 'imu_rate', 'stationary_specific_force_norm',
             'stationary_accel_matches_gt_attitude', 'stationary_gyro', 'stationary_imu_link_attached',
             'rotation_imu_vs_cmd', 'rotation_imu_vs_gt', 'rotation_imu_orientation_rate',
             'bridge_gz_vs_ros_imu', 'translation_gyro_z', 'translation_gravity_z',
             'translation_accel_x_bounded')


def test_6_tf_connectivity_and_frame_ids(sim_run):
    _require(sim_run, 'tf_connected', 'frame_ids')


def test_7_velocity_command_type(sim_run):
    _require(sim_run, 'cmd_vel_type')
    assert sim_run['metrics']['static']['cmd_vel_other_publishers'] == []


def test_8_clean_shutdown(sim_run):
    assert sim_run['stop_result'] == 'sigint', sim_run['stop_result']
    assert not sim_run['group_alive']
    assert sim_run['leftovers'] == '', sim_run['leftovers']
    assert sim_run['new_world_files'] == [], 'temporary world file not removed'
