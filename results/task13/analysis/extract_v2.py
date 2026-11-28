#!/usr/bin/env python3
"""Task 13: per-run extraction for V2 campaigns (validation and comparative benchmark); read-only over run dirs.

  python3 extract_v2.py <campaign_dir> <out.jsonl>

One record per run. Sealed analysis.json values (frozen harness analyzer, rules='v2') are copied; V2-specific metrics
are derived here from result.json / series.json / mission_events.jsonl (labelled 'derived'):

  start_sim            first Nav2 goal ACCEPTED/EXECUTING in navigate_to_pose/_action/status (all arms)
  end_sim              terminal status of the last goal (all arms)
  completion_s         end_sim - start_sim if the mission succeeded (uniform for mission and non-mission arms)
  attempts             Nav2 goals sent in the mission (goal-status stream)
  resubmit_latency_s   abort (terminal status) -> next goal accepted, per resubmission (sim)
  clear_to_resubmit_s  last confirmed clearance edge (wall) -> next goal accepted (wall)
  normal_after_clear_s confirmed clearance edge -> first NORMAL decision, per cleared window (wall)
  submit_non_normal    goal acceptances while the latest supervisor decision was not NORMAL (unsafe-recovery check)
  blind_motion_max     max GT speed inside confirmed stop-severity fault windows after a 1.0 s stopping allowance
  unsafe_events        submit_non_normal (fault-aware arm only) + windows with blind_motion > 0.05 m/s
"""
import json
import math
import os
import sys

ACTIVE = (1, 2)            # ACCEPTED, EXECUTING
TERMINAL = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}
STOP_ALLOWANCE_S = 1.0
BLIND_V = 0.05


def load(p):
    with open(p) as f:
        return json.load(f)


def speeds(gt):
    out = []
    for a, b in zip(gt, gt[1:]):
        dt = b[0] - a[0]
        if dt > 0:
            out.append((b[0], math.hypot(b[1] - a[1], b[2] - a[2]) / dt))
    return out


def goal_lifecycle(goals):
    """[(gid, accepted_sim, accepted_wall, end_sim, end_wall, status)] in acceptance order."""
    g = {}
    for wall, sim, gid, st in goals:
        d = g.setdefault(gid, {'gid': gid})
        if st in ACTIVE and 'acc_sim' not in d:
            d['acc_sim'], d['acc_wall'] = sim, wall
        if st in TERMINAL and 'end_sim' not in d:
            d['end_sim'], d['end_wall'], d['status'] = sim, wall, st
    return sorted([d for d in g.values() if 'acc_sim' in d], key=lambda d: d['acc_wall'])


def relay_edges(res):
    rc = (res.get('relay_counts') or {}).get('stream_relay_counts.json') or {}
    on, out = None, []
    for e in sorted(rc.get('edges') or [], key=lambda e: e['mono']):
        if e['mode'] != 'pass' and on is None:
            on = e['mono']
        elif e['mode'] == 'pass' and on is not None:
            out.append((on, e['mono']))
            on = None
    if on is not None:
        out.append((on, None))
    return out


def decision_at(dec, wall):
    last = None
    for r in dec:
        if r[0] > wall:
            break
        last = r
    return last


def extract(run_dir, row):
    res = load(os.path.join(run_dir, 'result.json'))
    rec = {'run_id': row['run_id'], 'order': row['order'], 'class': row['class'], 'valid': row['class'] == 'valid'}
    spec = res['spec']
    rec.update(scenario=spec['scenario'], mission=spec['mission'], arm=spec['arm'], rep=spec['rep'])
    ap = os.path.join(run_dir, 'analysis.json')
    if not os.path.exists(ap) or not os.path.exists(os.path.join(run_dir, 'series.json')):
        rec['missing_analysis'] = True
        return rec
    a = load(ap)
    s = load(os.path.join(run_dir, 'series.json'))
    g = res.get('goal') or {}
    for k in ('status', 'success', 'path_length_m', 'onset_sim', 'pre_fault_failure', 'fault_windows_actual',
              'masking_ok', 'detection_latency_wall_s', 'detection_onset', 'detected_state', 'rtf',
              'watchdog_timeouts', 'cm_interventions'):
        rec[k] = a.get(k)
    rec['harness_completion_s'] = a.get('completion_time_s')
    rec['fault'] = a.get('fault')
    rec['clearance'] = a.get('clearance')
    rec['stops'] = a.get('stops')
    rec['mission_state'] = g.get('mission_state')
    rec['mission_reason'] = g.get('mission_reason')
    rec['cancel_sent'] = g.get('cancel_sim') is not None
    # goal lifecycle (uniform for all arms)
    life = goal_lifecycle(s.get('goals') or [])
    rec['attempts'] = len(life)
    rec['goal_statuses'] = [TERMINAL.get(d.get('status'), 'open') for d in life]
    if life:
        rec['start_sim'] = life[0]['acc_sim']
        last = life[-1]
        rec['end_sim'] = last.get('end_sim')
        rec['completion_s'] = (last['end_sim'] - life[0]['acc_sim']) if (
            a.get('success') and last.get('status') == 4) else None
    rec['resubmit_latency_s'] = [life[i + 1]['acc_sim'] - life[i]['end_sim'] for i in range(len(life) - 1)
                                 if 'end_sim' in life[i]]
    edges = relay_edges(res)
    clears = [c for _, c in edges if c is not None]
    rec['n_fault_windows'] = len(edges)
    if clears and len(life) > 1:
        lc = max(clears)
        nxt = [d for d in life[1:] if d['acc_wall'] >= lc]
        rec['clear_to_resubmit_s'] = (nxt[0]['acc_wall'] - lc) if nxt else None
        early = [d for d in life[1:] if d['acc_wall'] < lc]
        rec['resubmits_before_last_clear'] = len(early)
    dec = [r for r in s.get('decision') or [] if r[0] is not None]
    rec['normal_after_clear_s'] = []
    for i, (on, cl) in enumerate(edges):
        if cl is None:
            continue
        nxt_on = edges[i + 1][0] if i + 1 < len(edges) else math.inf
        z = next((r for r in dec if cl <= r[0] < nxt_on and r[2] == 'NORMAL'), None)
        rec['normal_after_clear_s'].append(None if z is None else z[0] - cl)
    # hold actually used by the supervisor (adaptive arms publish it)
    holds = []
    for r in dec:
        kv = r[5] if len(r) > 5 and isinstance(r[5], dict) else {}
        if kv.get('recovery_hold_s'):
            holds.append(kv.get('recovery_hold_s'))
    rec['recovery_holds_seen'] = sorted(set(holds))
    # unsafe-recovery checks
    if s.get('decision'):
        sub_bad = 0
        for d in life[1:]:
            dd = decision_at(dec, d['acc_wall'])
            if dd is None or dd[2] != 'NORMAL':
                sub_bad += 1
        rec['submit_non_normal'] = sub_bad
    else:
        rec['submit_non_normal'] = None
    sev = (res.get('scenario_def') or {}).get('severity')
    gt = [tuple(x) for x in s.get('gt') or []]
    sp = speeds(gt)
    blind = []
    if sev == 'stop' and a.get('fault_windows_actual'):
        obs_end = a.get('observation_end_sim') or (gt[-1][0] if gt else None)
        for x, y, _ in a['fault_windows_actual']:
            y = y if y is not None else obs_end
            vals = [v for t, v in sp if x + STOP_ALLOWANCE_S <= t <= y]
            blind.append(max(vals) if vals else None)
    rec['blind_motion_max'] = blind
    rec['blind_motion_events'] = sum(1 for v in blind if v is not None and v > BLIND_V)
    rec['unsafe_events'] = rec['blind_motion_events'] + (
        (rec['submit_non_normal'] or 0) if spec['arm'] in ('v2', 'v2fixed') else 0)
    # resources over the mission window (first acceptance -> end)
    rs = [r for r in res.get('resources') or [] if r.get('wall') is not None]
    t0 = life[0]['acc_wall'] if life else g.get('accepted_wall')
    t1 = (life[-1].get('end_wall') if life else None) or g.get('result_wall')
    win = [r for r in rs if t0 and t1 and t0 <= r['wall'] <= t1]
    if len(win) >= 2:
        rec['cpu_cores'] = (win[-1]['cpu_s'] - win[0]['cpu_s']) / (win[-1]['wall'] - win[0]['wall'])
        rec['rss_med_mib'] = sorted(r['rss_mib'] for r in win)[len(win) // 2]
        rec['mem_avail_min_mib'] = min(r['mem_available_mib'] for r in rs)
    rec['source_fingerprint'] = (res.get('source') or {}).get('src_fingerprint')
    rec['analysis_rules'] = res.get('analysis_rules')
    rec['escalations'] = len(res.get('escalations') or [])
    rec['cleanup_ok'] = (res.get('cleanup') or {}).get('ok')
    return rec


def main(cdir, out):
    rows = [json.loads(x) for x in open(os.path.join(cdir, 'checkpoint.jsonl')) if x.strip()]
    recs = [extract(os.path.join(cdir, 'runs', r['run_id']), r) for r in rows]
    with open(out, 'w') as f:
        for r in recs:
            f.write(json.dumps(r, default=str) + '\n')
    return recs


if __name__ == '__main__':
    for r in main(sys.argv[1], sys.argv[2]):
        print(r['run_id'], r['class'], r.get('mission_state') or r.get('status'), 'att', r.get('attempts'),
              'comp', r.get('completion_s') and round(r['completion_s'], 2),
              'exp', (r.get('fault') or {}).get('fault_exposed_travel_m') and round(r['fault']['fault_exposed_travel_m'], 3),
              'resub', [round(x, 2) for x in r.get('resubmit_latency_s') or []],
              'n2c', [x and round(x, 2) for x in r.get('normal_after_clear_s') or []],
              'unsafe', r.get('unsafe_events'), 'holds', r.get('recovery_holds_seen'), r.get('mission_reason'))
