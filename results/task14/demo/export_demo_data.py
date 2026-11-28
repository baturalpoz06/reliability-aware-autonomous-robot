#!/usr/bin/env python3
"""Task 14: export recorded evidence for the replay dashboard and the video (read-only over sealed run directories).

  python3 export_demo_data.py            # writes demo/data/demo_data.json and demo/dashboard/data.js

Every value comes from a sealed run (result.json, series.json, analysis.json, mission_events.jsonl) or from a generated
statistics summary (Task 12E summary.json, Task 13 benchmark summary.json, Task 14 summary.json). Time axis: simulation
seconds from fault onset (clean runs: from goal acceptance). Streams are downsampled for size (state streams keep every
change; continuous streams are resampled to 10-20 Hz); nothing is synthesised or interpolated beyond resampling.
"""
import hashlib
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'rar_sim_bringup'))
from rar_sim_bringup import benchmark_core as bc  # noqa: E402
from rar_sim_bringup import nav2_checks as nc  # noqa: E402

CAMPAIGNS = {'12D': 'results/task12d/campaign/runs', '13V': 'results/task13/validation/campaign/runs',
             '13B': 'results/task13/benchmark/campaign/runs', '14': 'results/task14/live/campaign/runs'}
ARM_LABEL = {'baseline': 'Standard Nav2', 'proposed': 'V1 reliability layer', 'v2': 'V2 fault-aware',
             'v2fixed': 'V2 fixed hold', 'retry': 'Plain retry control', 'v2legacy': 'V2 (Task 13 manager)'}


def load(p):
    with open(p) as f:
        return json.load(f)


def resample(rows, t_of, dt):
    out, last = [], -math.inf
    for r in rows:
        t = t_of(r)
        if t is None:
            continue
        if t - last >= dt - 1e-9:
            out.append(r)
            last = t
    return out


def changes(rows, key):
    out, prev = [], object()
    for r in rows:
        k = key(r)
        if k != prev:
            out.append(r)
            prev = k
    return out


def run_record(camp, run_id):
    d = os.path.join(REPO, CAMPAIGNS[camp], run_id)
    res, s, a = load(d + '/result.json'), load(d + '/series.json'), load(d + '/analysis.json')
    clock = [tuple(c) for c in s['clock']]
    g = res['goal']
    t0 = res.get('onset_sim') if res.get('onset_sim') is not None else g['accepted_sim']
    w2s = lambda w: bc.wall_to_sim(clock, w)

    def rel(t):
        return None if t is None else round(t - t0, 3)
    gt = resample([r for r in s['gt']], lambda r: r[0], 0.1)
    speed = []
    for p, q in zip(gt, gt[1:]):
        dt = q[0] - p[0]
        if dt > 0:
            speed.append([rel(q[0]), round(math.hypot(q[1] - p[1], q[2] - p[2]) / dt, 4)])
    tw = {}
    for k in ('smoothed', 'limited', 'cmd_vel'):
        rows = resample(s['twist'].get(k, []), lambda r: r[1], 0.05)
        tw[k] = [[rel(r[1]), round(r[2], 4), round(r[3], 4)] for r in rows if r[1] is not None]
    dec = changes([r for r in s['decision'] if r[1] is not None], lambda r: r[2])
    decision = [[rel(r[1]), r[2], (r[5] or {}).get('reasons', '')] for r in dec]
    # a stopped decision stream (e.g. supervisor killed) must not look like a persisting state: mark it as no data
    last_dec = max((r[1] for r in s['decision'] if r[1] is not None), default=None)
    t_stop = a.get('observation_end_sim') or g.get('result_sim')
    if last_dec is not None and t_stop is not None and t_stop - last_dec > 1.0:
        decision.append([rel(last_dec + 0.1), 'NO_DATA', 'decision stream stopped'])
    monitor = {}
    for name in ('lidar', 'odom', 'imu', 'yaw_rate_consistency', 'sim_clock'):
        rows = [r for r in s['monitor'] if r[3] == 'sensor_health: ' + name]
        rows = changes(rows, lambda r: r[2])
        monitor[name] = [[rel(r[1] if r[1] is not None else w2s(r[0])), r[2], (r[5] or {}).get('reasons', '')]
                         for r in rows if (r[1] is not None or w2s(r[0]) is not None)]
    mission = [[rel(m[1]), m[2], m[3].get('attempts'), m[3].get('wait_reasons')] for m in s.get('mission') or []
               if m[1] is not None]
    goals = [[rel(x[1]), x[3]] for x in s.get('goals') or [] if x[1] is not None]
    cm = [[rel(c[0]), c[2], c[3]] for c in s.get('cm_state') or []]
    wd, last = [], None
    for t, text in s.get('wd_status') or []:
        k = bc._counter(text, 'timeouts')
        if k is not None and last is not None and k > last:
            wd.append(rel(t))
        last = k if k is not None else last
    fw = [[rel(x), rel(y) if y is not None else rel(a.get('observation_end_sim'))]
          for x, y, _ in a.get('fault_windows_actual') or []]
    ev = []
    for e in res.get('events') or []:
        if e['name'] in ('fault_onset', 'kill_sent', 'goal_cancel_sent', 'goal_result', 'gates_cleared'):
            ev.append([rel(e.get('sim')), e['name']])
    mevents = []
    mp = os.path.join(d, 'mission_events.jsonl')
    if os.path.exists(mp):
        for line in open(mp):
            e = json.loads(line)
            mevents.append([rel(e.get('sim')), e['old'], e['new'], e['reason'][:90]])
    f = a.get('fault') or {}
    mdef = res['mission_def']
    return {
        'run_id': run_id, 'campaign': camp, 'evidence': CAMPAIGNS[camp] + '/' + run_id,
        'arm': res['spec']['arm'], 'arm_label': ARM_LABEL[res['spec']['arm']], 'scenario': res['spec']['scenario'],
        'scenario_purpose': res['scenario_def'].get('purpose'), 'mission': res['spec']['mission'],
        'source_fingerprint': res['source']['src_fingerprint'][:12],
        'manifest_sha256': hashlib.sha256(open(d + '/MANIFEST.sha256', 'rb').read()).hexdigest()[:12],
        't0_kind': 'fault onset' if res.get('onset_sim') is not None else 'goal accepted',
        'start': mdef['start'], 'goal': mdef['goal'],
        'outcome': g.get('mission_state') or {4: 'SUCCEEDED', 6: 'ABORTED', 5: 'CANCELED'}.get(g.get('status')),
        'outcome_reason': g.get('mission_reason'),
        'metrics': {'exposure_m': f.get('fault_exposed_travel_m'), 'stop_time_s': f.get('stopping_time_s'),
                    'stop_dist_m': f.get('stopping_distance_m'), 'motion_recovery_s': f.get('motion_recovery_s'),
                    'detection_s': a.get('detection_latency_wall_s'), 'detection_onset': a.get('detection_onset'),
                    'completion_s': a.get('completion_time_s'), 'attempts': g.get('attempts') or 1,
                    'min_clearance_m': (a.get('clearance') or {}).get('min_clearance_m'),
                    'cm_interventions': a.get('cm_interventions'), 'watchdog_timeouts': a.get('watchdog_timeouts'),
                    'false_stops': (a.get('stops') or {}).get('false_stop_count')},
        'gt': [[rel(r[0]), round(r[1], 3), round(r[2], 3), round(r[3], 3)] for r in gt],
        'speed': speed, 'twist': tw, 'decision': decision, 'monitor': monitor, 'mission_states': mission,
        'mission_events': mevents, 'goals': goals, 'cm': cm, 'watchdog_timeouts': wd, 'fault_windows': fw,
        'events': ev, 't_end': rel(a.get('observation_end_sim') or g.get('result_sim')),
    }


def pick(camp, cands):
    """First existing valid run among candidates (Task 14 runs are preferred when present)."""
    for c, rid in cands:
        d = os.path.join(REPO, CAMPAIGNS[c], rid)
        if os.path.exists(d + '/analysis.json'):
            return c, rid
    raise SystemExit('no candidate run found: %s' % cands)


COMPARISONS = [
    {'id': 'clean', 'title': 'Clean navigation: standard Nav2 vs V2',
     'caption': 'No fault: the reliability layer and the mission manager are transparent; both complete the route.',
     'runs': [[('13B', 'R0_M1_B_r00')], [('14', 'R0_M1_V_r00'), ('13B', 'R0_M1_V_r00')]]},
    {'id': 'odom_loss', 'title': 'Odometry-topic loss (TF kept): standard Nav2 vs V1',
     'caption': 'Nav2 keeps driving on stale odometry; V1 detects /odom staleness and stops.',
     'runs': [[('12D', 'R5_M1_B_r00')], [('12D', 'R5_M1_P_r00')]]},
    {'id': 'lidar_loss', 'title': 'Temporary LiDAR loss (3 s): V1 vs V2',
     'caption': 'Both stop early; Nav2 aborts the goal in both. V1 loses the mission; V2 waits for fresh evidence, '
                'resubmits once and completes.',
     'runs': [[('12D', 'R1_M1_P_r03')], [('14', 'R1_M1_V_r00'), ('13B', 'R1_M1_V_r00')]]},
    {'id': 'permanent', 'title': 'Permanent LiDAR loss: plain retry control vs V2',
     'caption': 'The retry control sends goals during the fault and exhausts its budget; V2 sends no further goal '
                'after the first and reports PERMANENT_FAULT. The V1 limiter holds the robot in both.',
     'runs': [[('13B', 'R4_M1_G_r00')], [('14', 'R4_M1_V_r00'), ('13B', 'R4_M1_V_r00')]]},
    {'id': 'recovery', 'title': 'Intermittent LiDAR loss: fixed vs adaptive recovery hold',
     'caption': 'After the isolated first gap the adaptive hold returns to NORMAL sooner; recurring gaps use the '
                'conservative 2.0 s hold in both.',
     'runs': [[('14', 'R3_M2_F_r00'), ('13B', 'R3_M2_F_r01')], [('14', 'R3_M2_V_r00'), ('13B', 'R3_M2_V_r00')]]},
    {'id': 'supervisor_loss', 'title': 'Supervisor loss (SIGKILL): fail-safe behaviour',
     'caption': 'The limiter treats the missing decision stream as stale and outputs zero velocity; V2 never '
                'resubmits; the mission is cancelled by the operator rule. The two runs use different missions '
                '(V1: M2, V2: M1); each goal is marked.',
     'runs': [[('12D', 'K1_M2_P_r00')], [('14', 'K1_M1_V_r00'), ('13V', 'K1_M1_V_r00')]]},
]


def summaries():
    """Comparative numbers from the generated statistics summaries (no hand-typed values)."""
    out = {}
    s12 = load(os.path.join(REPO, 'results/task12e/summary.json'))
    for sc in ('R1', 'R3', 'R5'):
        c = s12['cells'][sc]
        out['v1_exposure_' + sc] = {'B': c['baseline']['pooled']['exposure_m'].get('median'),
                                    'P': c['proposed']['pooled']['exposure_m'].get('median'),
                                    'nB': c['baseline']['pooled']['n_valid'], 'nP': c['proposed']['pooled']['n_valid']}
    out['v1_false_stops'] = s12['false_stops']['P_all']['false_stop']
    out['v1_overhead_ratio'] = {k: s12['r0_overhead']['pooled'][k] for k in ('ratio_p_over_b', 'ratio_ci95')}
    s13 = load(os.path.join(REPO, 'results/task13/benchmark/analysis/summary.json'))
    o1 = s13['comparisons']['O1_R1+R2']
    out['v2_continuity'] = {'V': o1['V'][:2], 'G': o1['G'][:2], 'P_hist': o1['P_hist'][:2], 'B_hist': o1['B_hist'][:2]}
    out['v2_fault_awareness'] = {sc: s13['comparisons']['O2_' + sc]['totals'] for sc in ('R1', 'R2', 'R4')}
    o4 = s13['comparisons']['O4_R5']['n2c_first']
    out['adaptive_R5'] = {'fixed': o4['median_a'], 'adaptive': o4['median_b'], 'diff': o4['diff'], 'ci95': o4['ci95']}
    o4 = s13['comparisons']['O4_R3']['n2c_first']
    out['adaptive_R3'] = {'fixed': o4['median_a'], 'adaptive': o4['median_b'], 'diff': o4['diff'], 'ci95': o4['ci95']}
    p14 = os.path.join(REPO, 'results/task14/live/analysis/summary.json')
    if os.path.exists(p14):
        out['task14'] = load(p14).get('headline', {})
    return out


CAMPAIGN_LABEL = {'12D': 'Task 12D V1 campaign', '13V': 'Task 13 validation', '13B': 'Task 13 benchmark',
                  '14': 'Task 14 validation'}


def cohort_note(runs):
    """Task 15: say whether the replayed runs come from one campaign (contemporaneous) or several (historical)."""
    camps = [r['campaign'] for r in runs]
    if len(set(camps)) == 1:
        return 'Both runs: %s (same campaign).' % CAMPAIGN_LABEL[camps[0]]
    return 'Runs from different campaigns (%s): an illustrative historical pairing, not a contemporaneous ' \
           'comparison.' % '; '.join('%s: %s' % ('AB'[k], CAMPAIGN_LABEL[c]) for k, c in enumerate(camps))


def main():
    pillars = [[x, y] for x, y in nc.PILLARS]
    comps = []
    for c in COMPARISONS:
        runs = []
        for cands in c['runs']:
            camp, rid = pick(None, cands)
            runs.append(run_record(camp, rid))
        comps.append(dict({k: v for k, v in c.items() if k != 'runs'}, runs=runs, cohort=cohort_note(runs)))
    data = {'generated_by': 'results/task14/demo/export_demo_data.py', 'mode': 'RECORDED REPLAY',
            'world': {'pillars': pillars, 'pillar_radius': nc.PILLAR_RADIUS, 'bounds': [-2.6, 2.6, -2.4, 2.4],
                      'note': 'Experiments ran in the TurtleBot3 sandbox world (Gazebo Harmonic). Any warehouse '
                              'styling in the dashboard is a visual skin only.'},
            'comparisons': comps, 'summary': summaries()}
    os.makedirs(os.path.join(HERE, 'data'), exist_ok=True)
    os.makedirs(os.path.join(HERE, 'dashboard'), exist_ok=True)
    txt = json.dumps(data, separators=(',', ':'))
    open(os.path.join(HERE, 'data', 'demo_data.json'), 'w').write(txt)
    open(os.path.join(HERE, 'dashboard', 'data.js'), 'w').write('window.RAR_DATA = ' + txt + ';\n')
    print('comparisons', [(c['id'], [r['run_id'] for r in c['runs']]) for c in comps], 'bytes', len(txt))


if __name__ == '__main__':
    main()
