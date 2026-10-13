"""Simulation regression tests: repeated clean startups and motion at a wrapping spawn yaw.

Each run is a separate process of `rar_baseline_experiments one` (own launch, own ROS domain, own process group)
and the JSON it writes is evaluated against the pre-defined criteria in rar_sim_bringup.criteria.
RAR_SKIP_SIM=1 skips them. RAR_REPEAT_N sets the number of startups (default 3; the Task 4 evidence used 6+6).
"""

import json
import os
import subprocess
import sys

import pytest

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

REPEAT_N = int(os.environ.get('RAR_REPEAT_N', '3'))
DOMAIN_BASE = 100 + os.getpid() % 100  # + at most 20 below: stays within the valid ROS domain range 0-232


def _run(tmp_path, kind, run_id, domain_id, yaw=0.0, helper=False, timeout=240):
    out, raw = str(tmp_path / 'out'), str(tmp_path / 'raw')
    cmd = [sys.executable, '-m', 'rar_sim_bringup.baseline_experiments', 'one', '--kind', kind, '--yaw', str(yaw),
           '--domain-id', str(domain_id), '--out', out, '--raw-out', raw, '--run-id', run_id]
    if helper:
        cmd.append('--helper')
    cp = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    path = os.path.join(out, run_id + '.json')
    assert os.path.exists(path), 'runner produced no result (rc=%s): %s' % (cp.returncode, cp.stderr[-500:])
    with open(path) as f:
        return json.load(f)


def _failed(result):
    return [(c['name'], c['value'], c['limit']) for c in (result.get('checks') or [])
            if not c['pass'] and not c.get('info')]


@pytest.mark.parametrize('i', range(REPEAT_N))
def test_startup_repeatability(tmp_path, i):
    res = _run(tmp_path, 'startup', 'pytest_startup_%d' % i, DOMAIN_BASE + i)
    assert res['error'] is None, res['error']
    assert res['checks'], 'no checks evaluated'
    assert _failed(res) == []
    assert res['shutdown']['stop_result'] == 'sigint'


def test_motion_wrapping_yaw_ground_truth_and_stop(tmp_path):
    res = _run(tmp_path, 'motion', 'pytest_motion_yaw3', DOMAIN_BASE + 20, yaw=3.0, helper=True, timeout=300)
    assert res['error'] is None, res['error']
    assert _failed(res) == []
    names = {c['name'] for c in res['checks']}
    # the assertions that matter for this test must actually have been evaluated
    for required in ('gt_wrap_observed', 'imu_wrap_observed', 'straight_gt_speed', 'arc_left_imu_vs_gt_yawrate',
                     'rotate_imu_cum_yaw_vs_gt', 'arc_right_settles', 'stays_stopped_after_release',
                     'helper_interrupt_stops', 'odom_path_vs_gt', 'forward_dir_gt_world'):
        assert required in names, required
