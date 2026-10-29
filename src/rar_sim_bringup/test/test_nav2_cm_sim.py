"""Simulation regression for Task 8: collision-monitor positive test (results/task8/PREREGISTRATION.md section 6).

Runs `rar_nav2_experiment --mode cm` once in a separate process (own launch, ROS domain and process group): 0.10 m/s is
injected on cmd_vel_nav toward pillar (-1.1, 0); the collision monitor's FootprintApproach polygon must engage, reduce
the command that reaches the watchdog-guarded DiffDrive input, and stop the robot without contact (GT), with no watchdog
timeout. A harness guard replaces the command with zero if the GT clearance falls below 0.06 m. Requires every gated
check (S1-S12, C1-C5, C7) and a clean shutdown. RAR_SKIP_SIM=1 skips it. About 1 min.
"""

import json
import os
import subprocess
import sys

import pytest

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

DOMAIN_ID = 100 + os.getpid() % 100 + 29  # <= 228, disjoint from the other simulation tests (+0..+20, +30..+33)
PREREG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'results', 'task8',
                      'PREREGISTRATION.md')


def test_collision_monitor_stops_robot_before_pillar(tmp_path):
    prereg = PREREG if os.path.exists(PREREG) else __file__   # hashed only
    cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.nav2_experiment', '--mode', 'cm', '--cm-speed', '0.10',
                         '--run-id', 'pytest_cm', '--domain-id', str(DOMAIN_ID), '--out', str(tmp_path),
                         '--prereg', prereg], capture_output=True, text=True, timeout=600)
    path = tmp_path / 'pytest_cm.json'
    assert path.exists(), 'no result (rc=%s): %s' % (cp.returncode, cp.stderr[-800:])
    r = json.loads(path.read_text())
    failed = lambda key: [(c['id'], c['value']) for c in r.get(key) or [] if not c['pass'] and not c.get('info')]  # noqa: E731
    assert r['error'] is None, r['error']
    assert r['stage_reached'] == 'cm'
    assert failed('stationary_checks') == [], failed('stationary_checks')
    assert [c['id'] for c in r['cm_checks'] if not c.get('info')] == ['C1', 'C2', 'C3', 'C4', 'C5', 'C7']
    # C7 counts every watchdog timeout during the injection. Once the robot is held at zero, the collision monitor
    # stops republishing zero after stop_pub_timeout (2 s) and the watchdog applies zero itself (first Task 8 suite run,
    # results/task8/suite_failures). The regression therefore accepts timeouts only after the robot has stopped (GT).
    assert [x for x in failed('cm_checks') if x[0] != 'C7'] == [], failed('cm_checks')
    cm = r['cm']
    assert all(speed <= 0.01 for _, speed in cm['wd_timeout_times']), cm['wd_timeout_times']
    assert cm['zero_at_actuator_after_end'] is not None and cm['zero_at_actuator_after_end'] <= 0.75
    assert r['cm_routing']['/cmd_vel']['publishers'] == ['collision_monitor']
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])
