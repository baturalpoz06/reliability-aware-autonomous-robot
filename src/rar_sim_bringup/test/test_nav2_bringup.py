"""Simulation regression for the first Nav2 scenario (Task 6): stationary checks, command freshness, one goal.

Runs `rar_nav2_experiment --mode goal` once in a separate process (own launch, ROS domain and process group) and
requires the gated checks of results/task6/PREREGISTRATION.md (with Amendments 1-2) and a clean shutdown.
RAR_SKIP_SIM=1 skips it. About 2.5 min.
"""

import json
import os
import subprocess
import sys

import pytest

from rar_sim_bringup import nav2_checks as nc

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

DOMAIN_ID = 100 + os.getpid() % 100 + 31  # <= 230, disjoint from the other simulation tests
PREREG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'results', 'task6',
                      'PREREGISTRATION.md')


def test_nav2_stationary_freshness_and_first_goal(tmp_path):
    prereg = PREREG if os.path.exists(PREREG) else __file__   # hashed only
    cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.nav2_experiment', '--mode', 'goal',
                         '--run-id', 'pytest_nav2', '--domain-id', str(DOMAIN_ID), '--out', str(tmp_path),
                         '--prereg', prereg], capture_output=True, text=True, timeout=600)
    path = tmp_path / 'pytest_nav2.json'
    assert path.exists(), 'no result (rc=%s): %s' % (cp.returncode, cp.stderr[-800:])
    r = json.loads(path.read_text())
    failed = lambda key: [(c['id'], c['value']) for c in r.get(key) or [] if not c['pass'] and not c.get('info')]  # noqa: E731
    assert r['error'] is None, r['error']
    assert failed('stationary_checks') == [] and failed('watchdog_checks') == [] and failed('goal_checks') == []
    assert r['stage_reached'] == 'goal'
    ids = {c['id'] for k in ('stationary_checks', 'watchdog_checks', 'goal_checks') for c in r[k]}
    assert {'S1', 'S4', 'S6', 'S7', 'S8', 'S10', 'W1', 'W2', 'G1', 'G2', 'G4', 'G7'} <= ids
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])
    assert nc.gate_passes(r['goal_checks'])
    # Task 6.1: ordinary navigation passes through the actuator-side watchdog without a spurious timeout
    assert [c['id'] for c in r['actuator_checks'] if c['pass']] == ['N1', 'N2', 'N3'], r['actuator_checks']
