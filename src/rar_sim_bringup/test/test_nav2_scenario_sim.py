"""Simulation regression for Task 7: the `around` scenario (detour around pillar (-1.1, 0), results/task7).

Runs `rar_nav2_experiment --mode scenario --scenario around` once in a separate process (own launch, ROS domain and
process group) and requires every gated check: stationary S1-S12, scenario T1-T13 (ground-truth arrival, footprint
clearance, contact indicators, no recoveries, ...) and watchdog N1-N3, plus a clean shutdown. `around` is the scenario
that passed every check in all Task 7 runs (3 trials, 3 dev runs); `turn`, `start2` and `heldout` showed recoveries
(docs/NAV2_SCENARIOS.md) and are not regression-tested. RAR_SKIP_SIM=1 skips it. About 1 min.
"""

import json
import os
import subprocess
import sys

import pytest

pytestmark = [pytest.mark.sim,
              pytest.mark.skipif(os.environ.get('RAR_SKIP_SIM') == '1', reason='RAR_SKIP_SIM=1')]

DOMAIN_ID = 100 + os.getpid() % 100 + 33  # <= 232, disjoint from the other simulation tests
PREREG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'results', 'task7',
                      'PREREGISTRATION.md')


def test_nav2_scenario_around_reaches_goal_by_ground_truth(tmp_path):
    prereg = PREREG if os.path.exists(PREREG) else __file__   # hashed only
    cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.nav2_experiment', '--mode', 'scenario',
                         '--scenario', 'around', '--run-id', 'pytest_around', '--domain-id', str(DOMAIN_ID),
                         '--out', str(tmp_path), '--prereg', prereg], capture_output=True, text=True, timeout=600)
    path = tmp_path / 'pytest_around.json'
    assert path.exists(), 'no result (rc=%s): %s' % (cp.returncode, cp.stderr[-800:])
    r = json.loads(path.read_text())
    failed = lambda key: [(c['id'], c['value']) for c in r.get(key) or [] if not c['pass'] and not c.get('info')]  # noqa: E731
    assert r['error'] is None, r['error']
    assert r['stage_reached'] == 'goal'
    assert failed('stationary_checks') == [], failed('stationary_checks')
    assert failed('scenario_checks') == [], failed('scenario_checks')
    assert [c['id'] for c in r['scenario_checks'] if not c.get('info')] == [
        'T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7', 'T8', 'T9', 'T10', 'T11', 'T12', 'T13']
    # the actuator-side watchdog forwarded the commands and never timed out while the goal was active
    assert [c['id'] for c in r['actuator_checks'] if c['pass']] == ['N1', 'N2', 'N3'], r['actuator_checks']
    assert r['goal']['straight_line_blocked'] is True
    assert r['shutdown_ok'], (r['stop_result'], r['shutdown'])
