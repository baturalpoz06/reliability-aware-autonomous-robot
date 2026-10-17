"""Simulation regression for the default model: GT yaw rate equals the command for both rotation signs.

Runs one fresh launch of the Task 5 A/B config B (turtlebot3_waffle_imu_sep288, wheel_separation 0.288) and applies
the pre-registered rotation and regression tolerances (results/task5/PREREGISTRATION.md). Since Task 6.1 the launch
default is turtlebot3_waffle_rar.sdf.xacro = this model + the command watchdog only (test_model_override.py); the
default model's motion is exercised by test_baseline_regression.py and test_watchdog_sim.py.
RAR_SKIP_SIM=1 skips it.
"""

import json
import os
import subprocess
import sys

import pytest

from rar_sim_bringup import wheel_separation_ab as ab

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

DOMAIN_ID = 100 + os.getpid() % 100 + 30  # <= 229, disjoint from the other simulation tests (+0..+20)
PREREG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'results', 'task5',
                      'PREREGISTRATION.md')


def test_default_model_rotation_matches_command_in_both_directions(tmp_path):
    prereg = PREREG if os.path.exists(PREREG) else __file__  # hash only; the test does not depend on its content
    cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.wheel_separation_ab', 'one', '--config', 'B',
                         '--domain-id', str(DOMAIN_ID), '--run-id', 'pytest_ab_B', '--out', str(tmp_path / 'out'),
                         '--raw-out', str(tmp_path / 'raw'), '--prereg', prereg],
                        capture_output=True, text=True, timeout=300)
    path = tmp_path / 'out' / 'pytest_ab_B.json'
    assert path.exists(), 'no result (rc=%s): %s' % (cp.returncode, cp.stderr[-500:])
    r = json.loads(path.read_text())
    assert r['error'] is None, r['error']
    assert r['wheel_separation_plugin'] == 0.288
    # the model actually launched must be config B (the default model without the watchdog)
    assert r['model_file'].endswith('turtlebot3_waffle_imu_sep288.sdf.xacro')
    ph = r['phases']
    for p in ('rot_pos', 'rot_neg'):
        assert abs(ph[p]['rho'] - 1.0) <= ab.AB['rho_B'], (p, ph[p]['rho'])
        assert ph[p]['d_odom_gt'] <= ab.AB['d_odom_gt_B'], (p, ph[p]['d_odom_gt'])
    assert ph['rot_pos']['gt_w'] > 0 > ph['rot_neg']['gt_w']
    assert abs(ph['rot_pos']['rho'] - ph['rot_neg']['rho']) <= ab.AB['rho_sym']
    for name, p in ph.items():
        assert abs(p['imu_wz'] - p['gt_w']) <= ab.AB['imu_vs_gt'], name
        assert p['settle_s'] is not None and p['settle_s'] <= ab.AB['settle_s'], name
        assert p['rest_m'] <= ab.AB['rest_m'] and p['rest_rad'] <= ab.AB['rest_rad'], name
    assert r['shutdown_ok'] and r['log_errors'] == 0, (r['shutdown_ok'], r['stop_result'], r['log_errors'],
                                                       r['log_error_first'])
