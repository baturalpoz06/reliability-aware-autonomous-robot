"""Simulation regression for the actuator-side command watchdog (Tasks 6.1, 6.7).

Runs `watchdog_experiment run` in separate processes (own launch, ROS domain, gz partition and process group):
  plant       source SIGKILL at 0.2 m/s and +-1.0 rad/s, resume after a timeout, ros_gz_bridge SIGKILL
  smoother    Nav2 velocity_smoother SIGKILL while turning at 0.5 rad/s
  chain       Nav2 input-source SIGKILL (the smoother stops), then collision_monitor SIGKILL while moving at 0.15 m/s
  failclosed  the watchdog model with one defect (invalid, malformed, oversized or missing <timeout>; input topic aliasing
              the output; missing plugin):
              a 0.2 m/s command must not move the robot; valid_control (unmodified model, same trial) must move it
  control     the no-watchdog model (negative control, its own time-bounded launch): the robot keeps the last command
and requires every pre-registered check (results/task6_1/PREREGISTRATION.md, results/task6_7/PREREGISTRATION.md) plus
cleanup of all processes. Motion is judged from Gazebo ground truth and wheel joint velocities over gz-transport.
After a Nav2 node crash, the deadlocked navigation lifecycle manager is ended explicitly (recorded); all other
processes must exit cleanly (Task 6.2). No retries: a failure is a failure.
RAR_SKIP_SIM=1 skips it. About 5 min.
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


def _run(tmp_path, mode, domain, variant=None, prereg_path=PREREG):
    prereg = prereg_path if os.path.exists(prereg_path) else __file__   # hashed only
    run_id = 'pytest_wd_' + mode + ('_' + variant if variant else '')
    cmd = [sys.executable, '-m', 'rar_sim_bringup.watchdog_experiment', 'run', '--mode', mode, '--run-id', run_id,
           '--domain-id', str(domain), '--out', str(tmp_path), '--prereg', prereg]
    cp = subprocess.run(cmd + (['--variant', variant] if variant else []), capture_output=True, text=True, timeout=600)
    path = tmp_path / ('%s.json' % run_id)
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


PREREG_67 = os.path.join(os.path.dirname(PREREG), '..', 'task6_7', 'PREREGISTRATION.md')


def _assert_nav2_crash_shutdown(r, killed):
    """Task 6.2 failure-injection shutdown: only the deadlocked manager may be ended (by PID); nothing else escalates."""
    sd = r['shutdown']
    mc = r['manager_cleanup']
    assert mc and mc['deadlock'] and mc['last_transition'].endswith('Deactivating ' + killed), mc
    assert sd['unexpected_exits'] == [], sd['unexpected_exits']
    assert sd['hang_lines'] == [], sd['hang_lines']
    assert r['stop_result'] == 'sigint' and r['shutdown_ok'], (r['stop_result'], sd)


def test_nav2_collision_monitor_crash_stops_the_robot(tmp_path):
    r, failed, out = _run(tmp_path, 'chain', DOMAIN_ID)
    assert r['error'] is None, r['error']
    assert failed == [], out
    assert [t['label'] for t in r['trials']] == ['nav_input_kill', 'collision_monitor_kill']
    assert r['cleanup_ok'], r['shutdown']
    _assert_nav2_crash_shutdown(r, 'collision_monitor')


@pytest.mark.parametrize('variant', ['invalid_config', 'malformed_timeout', 'oversized_timeout', 'missing_timeout',
                                     'aliased_topics', 'missing_plugin'])
def test_defective_watchdog_fails_closed(tmp_path, variant):
    r, failed, out = _run(tmp_path, 'failclosed', DOMAIN_ID, variant, PREREG_67)
    assert r['error'] is None, r['error']
    ids = sorted(c['id'] for c in r['trials'][0]['checks'] + r['run_checks'])
    assert ids == ['F0', 'F1', 'F2', 'F3', 'F4', 'O3'], ids
    assert failed == [], out
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])


def test_failclosed_trial_detects_motion_with_a_valid_watchdog(tmp_path):
    r, failed, out = _run(tmp_path, 'failclosed', DOMAIN_ID, 'valid_control', PREREG_67)
    assert r['error'] is None, r['error']
    assert sorted(c['id'] for c in r['trials'][0]['checks'] + r['run_checks']) == ['M0', 'M1', 'M2', 'O2', 'O3']
    assert failed == [], out
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])


def test_no_watchdog_negative_control_keeps_moving(tmp_path):
    # Intentionally unsafe model, only in this isolated, time-bounded launch: without the watchdog the plant keeps
    # the last command after the source dies (C1), and nothing zeroes it (C2).
    r, failed, out = _run(tmp_path, 'control', DOMAIN_ID)
    assert r['error'] is None, r['error']
    assert r['model'] == 'turtlebot3_waffle_imu_sep288.sdf.xacro', r['model']
    assert [c['id'] for c in r['trials'][0]['checks']] == ['C1', 'C2']
    assert failed == [], out
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])
