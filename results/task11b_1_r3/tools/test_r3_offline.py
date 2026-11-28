"""Task 11B.1 r3 offline checks (no ROS, no Gazebo): causal A5 pairing of the r3 scorer and the A1 window rule of the r3
harness.

  python3 -B -m pytest -p no:cacheprovider -q results/task11b_1_r3/tools/test_r3_offline.py
"""

import importlib.util
import json
import pathlib

import pytest

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


R3 = _load('ea_r3', HERE / 'enforcement_analysis_r3.py')
FROZEN = _load('ea_frozen', ROOT / 'src/rar_sim_bringup/rar_sim_bringup/enforcement_analysis.py')
W0 = 1000.0


def _run(limited, cmd, cm_states, clearance=0.24):
    """Synthetic CM approach from sim 0 to 4: limited/cmd rows are (wall offset, v); sim = wall offset."""
    rec = {k: [] for k in ('nav', 'smoothed', 'limited', 'cmd_vel', 'decision', 'limiter', 'monitor')}
    rec['limited'] = [[W0 + t, t, v, 0.0] for t, v in limited]
    rec['cmd_vel'] = [[W0 + t, t, v, 0.0] for t, v in cmd]
    rec['decision'] = [[W0 + t / 10, t / 10, 'rar_supervisor: decision', {'state': 'NORMAL'}] for t in range(0, 41)]
    ev = lambda name, t, **kw: dict(name=name, wall=W0 + t, sim=t, **kw)          # noqa: E731
    res = {'session': 'A', 'events': [ev('drive_start', 0.0, label='cm_approach'),
                                      ev('cm_drive_end', 4.0, min_clearance=clearance),
                                      ev('drive_end', 4.0, label='cm_approach')], 'failures': []}
    ser = {'rec': rec, 'gt': [], 'act': [], 'cm_states': cm_states, 'wd_status': [],
           'clock_series': [[W0 + t / 100, t / 100] for t in range(0, 401)]}
    return res, ser


def _a5(mod, res, ser):
    return mod.gate_a5(mod.Run(res, ser))


def _ramp_then_steady():
    """Limiter at 20 Hz: ramp 0.025 -> 0.100 (a06 restoration), then steady 0.100."""
    lim = [(0.05 * i, min(0.1, 0.025 * (i + 1))) for i in range(80)]
    return lim


def test_unchanged_output_during_ramp_is_not_a_reduction_but_frozen_scorer_counted_one():
    lim = _ramp_then_steady()
    # CM echoes each limiter sample 9 ms later; the NEXT limiter sample arrives 41 ms after that (a06: 9.8 ms window)
    cmd = [(t + 0.009, v) for t, v in lim]
    cmd[1] = (lim[2][0] - 0.0098, lim[1][1])          # a06 case: CM 0.050 received 9.8 ms before limited 0.075
    res, ser = _run(lim, cmd, [[2.0, 3, 'FootprintApproach']])
    new = _a5(R3, res, ser)['parts']['reduction']
    assert new['key']['reduced_samples'] == 0 and new['verdict'] == 'FAIL'      # no reduction exists here
    old = _a5(FROZEN, res, ser)['parts']['reduction']
    assert old['key']['reduced_samples'] >= 1                                     # the frozen pairing artefact


def test_genuine_reduction_after_reported_action_passes():
    lim = _ramp_then_steady()
    cmd = [(t + 0.009, v if t < 2.0 else max(0.0, v - 0.04 * (t - 2.0) / 0.05 * 0.2)) for t, v in lim]
    res, ser = _run(lim, cmd, [[1.95, 3, 'FootprintApproach']])
    g = _a5(R3, res, ser)
    assert g['parts']['reduction']['verdict'] == 'PASS'
    assert g['parts']['reduction']['key']['first_reduction']['sim'] >= 2.0
    assert g['parts']['cm_action_consistent']['verdict'] == 'PASS' and g['verdict'] == 'PASS'


def test_reduction_before_reported_action_fails():
    lim = _ramp_then_steady()
    cmd = [(t + 0.009, 0.05 if 1.0 <= t < 3.0 else v) for t, v in lim]
    res, ser = _run(lim, cmd, [[2.5, 3, 'FootprintApproach']])                    # reported 1.5 s after the reduction
    g = _a5(R3, res, ser)
    assert g['parts']['cm_action_consistent']['verdict'] == 'FAIL' and g['verdict'] == 'FAIL'


def test_missing_limiter_samples_leave_outputs_unpaired_not_reduced():
    lim = [x for x in _ramp_then_steady() if not 1.5 <= x[0] < 2.5]            # 1.0 s gap in the limiter stream
    gap = [(1.5 + 0.05 * i + 0.009, 0.1) for i in range(20)]                     # CM keeps forwarding 0.1
    cmd = [(t + 0.009, v) for t, v in lim if t < 1.5] + gap
    res, ser = _run(lim, cmd, [[3.0, 3, 'FootprintApproach']])
    k = _a5(R3, res, ser)['parts']['reduction']['key']
    assert k['reduced_samples'] == 0 and k['unpaired_outputs'] == 17          # outputs > 0.20 s after the last input (1.45 s)
    # a low output 0.15 s after the last limiter sample is still compared with that (causal) sample: a reduction
    cmd2 = [(t + 0.009, v) for t, v in lim if t < 1.5] + [(1.60, 0.02)]
    res, ser = _run(lim, cmd2, [[3.0, 3, 'FootprintApproach']])
    assert _a5(R3, res, ser)['parts']['reduction']['key']['reduced_samples'] == 1


def test_reordered_receipt_can_only_excuse_a_reduction():
    lim = [(0.05 * i, 0.1) for i in range(40)] + [(2.0, 0.06), (2.05, 0.06)]
    lim.sort()
    # limiter itself drops to 0.06 at 2.0; the CM output caused by it is received 5 ms BEFORE that limiter sample
    cmd = [(t + 0.009, v) for t, v in lim if t < 1.99] + [(1.995, 0.06), (2.059, 0.06)]
    res, ser = _run(lim, cmd, [[3.5, 3, 'FootprintApproach']])
    assert _a5(R3, res, ser)['parts']['reduction']['key']['reduced_samples'] == 0
    # the same low output with the excusing limiter sample 30 ms later (beyond align_tol) is a reduction
    lim2 = [x if x[0] != 2.0 else (2.03, 0.06) for x in lim]
    res, ser = _run(lim2, cmd, [[3.5, 3, 'FootprintApproach']])
    assert _a5(R3, res, ser)['parts']['reduction']['key']['reduced_samples'] >= 1


def test_thresholds_and_analysis_choices_are_unchanged():
    assert R3.P == FROZEN.P and R3.C == FROZEN.C


def test_a06_registered_verdict_is_preserved_and_r3_replay_is_diagnostic():
    reg = json.load(open(ROOT / 'results/task11b_1_r2/live/a06.analysis.json'))
    assert reg['verdicts']['A5_collision_monitor'] == 'FAIL' and reg['verdicts']['A1_normal'] == 'NOT EVALUABLE'


# ---- A1 window rule of the r3 harness ------------------------------------------------------------------------------

H3 = _load('ev_r3', HERE / 'enforcement_validation_r3.py')


def test_a1_window_rule_guarantees_a_scoreable_steady_window():
    need = R3.C['steady_settle_sim'] + R3.C['min_steady_points'] * R3.C['grid_sim']
    assert H3.A1_PRE_FAULT_SIM >= need
    assert H3.a1_window_ready(10.0 + H3.A1_PRE_FAULT_SIM + 1e-3, 10.0)
    assert not H3.a1_window_ready(10.0 + H3.A1_PRE_FAULT_SIM - 1e-3, 10.0)
    assert H3.A1_PRE_FAULT_SIM == 2.0                     # the rule the rotation phase already used


def test_a06_forward_fault_timing_is_rejected_by_the_window_rule():
    ev = {e['name'] + e.get('label', ''): e for e in
          (json.loads(x) for x in open(ROOT / 'results/task11b_1_r2/live/a06/events.jsonl'))}
    t0, tf = ev['drive_startforward_odom_fault']['sim'], ev['odom_fault_on']['sim']
    assert tf - t0 < 1.0 and not H3.a1_window_ready(tf, t0)
