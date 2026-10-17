"""Simulation regression for the actuator-side command watchdog (Task 6.1).

Runs `watchdog_experiment run` in separate processes (own launch, ROS domain, gz partition and process group):
  plant     source SIGKILL at 0.2 m/s and +-1.0 rad/s, resume after a timeout, ros_gz_bridge SIGKILL
  smoother  Nav2 velocity_smoother SIGKILL while turning at 0.5 rad/s
and requires every pre-registered check of results/task6_1/PREREGISTRATION.md plus cleanup of all processes.
After the Nav2 crash, the deadlocked navigation lifecycle manager is ended explicitly (recorded); all other processes
must exit cleanly (Task 6.2).
RAR_SKIP_SIM=1 skips it. About 3 min.
"""

import json
import os
import subprocess
import sys

import pytest

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

DOMAIN_ID = 100 + os.getpid() % 100 + 32  # <= 231, disjoint from the other simulation tests
PREREG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'results', 'task6_1',
                      'PREREGISTRATION.md')


def _run(tmp_path, mode, domain):
    prereg = PREREG if os.path.exists(PREREG) else __file__   # hashed only
    cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.watchdog_experiment', 'run', '--mode', mode,
                         '--run-id', 'pytest_wd_' + mode, '--domain-id', str(domain), '--out', str(tmp_path),
                         '--prereg', prereg], capture_output=True, text=True, timeout=600)
    path = tmp_path / ('pytest_wd_%s.json' % mode)
    assert path.exists(), 'no result (rc=%s): %s' % (cp.returncode, cp.stderr[-800:])
    r = json.loads(path.read_text())
    failed = []
    for t in r['trials']:
        assert not t.get('error'), t
        for sub in (t, t.get('first') or {}, t.get('second') or {}):
            failed += [(sub.get('label'), c['id'], c['value']) for c in sub.get('checks') or [] if not c['pass']]
    failed += [('run', c['id'], c['value']) for c in r.get('run_checks') or [] if not c['pass']]
    return r, failed, cp.stdout[-3000:]


def test_plant_stale_command_stops_and_bridge_crash(tmp_path):
    r, failed, out = _run(tmp_path, 'plant', DOMAIN_ID)
    assert r['error'] is None, r['error']
    assert failed == [], out
    assert [t['label'] for t in r['trials']] == ['fwd', 'rot_pos', 'rot_neg', 'resume', 'bridge_kill']
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])


def test_nav2_velocity_smoother_crash_stops_the_robot(tmp_path):
    r, failed, out = _run(tmp_path, 'smoother', DOMAIN_ID)
    assert r['error'] is None, r['error']
    assert failed == [], out
    assert r['cleanup_ok'], r['shutdown']
    sd = r['shutdown']
    # Failure-injection shutdown (Task 6.2): Nav2 1.3.13's navigation lifecycle manager deadlocks on the killed node
    # (change_state without timeout, joined from its pre-shutdown hook). The harness ends exactly that process, by PID,
    # only if the log shows that state; every other process must then shut down cleanly on SIGINT.
    mc = r['manager_cleanup']
    assert mc and mc['deadlock'] and mc['last_transition'].endswith('Deactivating velocity_smoother'), mc
    assert sd['unexpected_exits'] == [], sd['unexpected_exits']
    assert sd['hang_lines'] == [], sd['hang_lines']
    assert r['stop_result'] == 'sigint' and r['shutdown_ok'], (r['stop_result'], sd)
