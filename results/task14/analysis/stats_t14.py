#!/usr/bin/env python3
"""Task 14: descriptive analysis of the 20-run targeted validation (docs/V2_TASK14_PREREGISTRATION.md).

  python3 stats_t14.py <runs.jsonl> <out_dir> [--host-log <jsonl>]

Unit = run; n = 1-3 per cell; everything is descriptive (medians, ranges, every run listed). CPU block A is a matched
comparison on one host (interleaved arms), not a causal estimate; runs that overlapped analyst activity on the host are
flagged from the host-activity log.
"""
import argparse
import json
import os
import statistics as st

ARM_CODE = {'baseline': 'B', 'proposed': 'P', 'v2': 'V', 'retry': 'G', 'v2fixed': 'F', 'v2legacy': 'L'}


def med(v):
    v = [x for x in v if x is not None]
    return None if not v else {'n': len(v), 'median': st.median(v), 'min': min(v), 'max': max(v), 'values': v}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs')
    ap.add_argument('out')
    ap.add_argument('--host-log', default=None)
    ap.add_argument('--campaign', default=None, help='campaign dir (run start times from sealed result.json)')
    a = ap.parse_args()
    R = [json.loads(l) for l in open(a.runs)]
    os.makedirs(a.out, exist_ok=True)
    overlap = {}
    if a.campaign:
        for r in R:
            rp = os.path.join(a.campaign, 'runs', r['run_id'], 'result.json')
            if os.path.exists(rp):
                r['started_epoch'] = json.load(open(rp)).get('started_epoch')
    if a.host_log and os.path.exists(a.host_log):
        acts = [json.loads(l) for l in open(a.host_log)]
        for r in R:
            t0 = r.get('started_epoch')
            for x in acts:
                if t0 and x['start_epoch'] <= t0 + 120 and x['end_epoch'] >= t0:
                    overlap.setdefault(r['run_id'], []).append(x['what'])
    S = {'n_attempted': len(R), 'n_valid': sum(1 for r in R if r.get('valid')), 'runs': [], 'checks': {}, 'cpu': {}}
    for r in R:
        S['runs'].append({k: r.get(k) for k in (
            'run_id', 'class', 'scenario', 'mission', 'arm', 'mission_state', 'mission_reason', 'attempts',
            'goal_statuses', 'completion_s', 'submit_non_normal', 'unsafe_events', 'blind_motion_events',
            'normal_after_clear_s', 'recovery_holds_seen', 'progress_failures', 'attempt_details', 'abort_log',
            'cpu_cores', 'rss_med_mib', 'rtf', 'clock_mode', 'attribution', 'detection_latency_wall_s')} |
            {'exposure_m': (r.get('fault') or {}).get('fault_exposed_travel_m'),
             'stop_time_s': (r.get('fault') or {}).get('stopping_time_s'),
             'motion_recovery_s': (r.get('fault') or {}).get('motion_recovery_s'),
             'contact': (r.get('clearance') or {}).get('contact'),
             'min_clearance_m': (r.get('clearance') or {}).get('min_clearance_m'),
             'false_stops': (r.get('stops') or {}).get('false_stop_count'),
             'host_overlap': overlap.get(r['run_id'], [])})
    V = [r for r in R if r.get('valid')]
    by = lambda sc, arm, m=None: [r for r in V if r['scenario'] == sc and r['arm'] == arm and (m is None or r['mission'] == m)]
    S['checks'] = {
        'unsafe_events_total': sum(r.get('unsafe_events') or 0 for r in V),
        'v2_submissions_while_not_normal': sum(r.get('submit_non_normal') or 0 for r in V if r['arm'] in ('v2', 'v2fixed', 'v2legacy')),
        'contacts': sum(1 for r in V if (r.get('clearance') or {}).get('contact')),
        'false_stops': sum((r.get('stops') or {}).get('false_stop_count') or 0 for r in V),
        'R4_V': [(r['mission_state'], r['mission_reason'], r['attempts']) for r in by('R4', 'v2')],
        'K1_V': [(r['mission_state'], r['mission_reason'], r['attempts']) for r in by('K1', 'v2')],
        'M3_V': [(r['mission_state'], r['mission_reason'], r['attempts'],
                  [d.get('attribution') for d in r.get('attempt_details') or []]) for r in by('R0', 'v2', 'M3')],
        'M3_G': [(r['mission_state'], r['mission_reason'], r['attempts']) for r in by('R0', 'retry', 'M3')],
        'all_aborts': [(r['run_id'], d.get('error_code'), d.get('class'), d.get('attribution'))
                       for r in V for d in r.get('attempt_details') or [] if d.get('status') == 'aborted'],
        'progress_failures': {r['run_id']: r.get('progress_failures') for r in V if r.get('progress_failures')},
    }
    for arm in ('proposed', 'v2legacy', 'v2'):
        rows = [r for r in by('R0', arm) if r['mission'] in ('M1', 'M2')]
        S['cpu'][ARM_CODE[arm]] = {'cpu_cores': med([r.get('cpu_cores') for r in rows]),
                                   'rss_med_mib': med([r.get('rss_med_mib') for r in rows]),
                                   'rtf': med([r.get('rtf') for r in rows]),
                                   'completion_s': med([r.get('completion_s') for r in rows]),
                                   'runs': [r['run_id'] for r in rows],
                                   'host_overlap': {r['run_id']: overlap.get(r['run_id'], []) for r in rows}}
    c = S['cpu']
    if c['L']['cpu_cores'] and c['V']['cpu_cores'] and c['P']['cpu_cores']:
        S['cpu']['V_minus_L_median'] = c['V']['cpu_cores']['median'] - c['L']['cpu_cores']['median']
        S['cpu']['V_minus_P_median'] = c['V']['cpu_cores']['median'] - c['P']['cpu_cores']['median']
        S['cpu']['L_minus_P_median'] = c['L']['cpu_cores']['median'] - c['P']['cpu_cores']['median']
    S['recovery_R3'] = {arm: {'first': med([(r.get('normal_after_clear_s') or [None])[0] for r in by('R3', arm)]),
                              'later': med([x for r in by('R3', arm) for x in (r.get('normal_after_clear_s') or [])[1:]])}
                        for arm in ('v2', 'v2fixed')}
    ok = S['checks']
    S['headline'] = {'line': '%d/%d runs valid; %d unsafe events, %d contacts, %d false stops; CPU V-L %s cores, V-P %s '
                             'cores (R0, n = 2 per arm, descriptive)' % (
                                 S['n_valid'], S['n_attempted'], ok['unsafe_events_total'], ok['contacts'],
                                 ok['false_stops'],
                                 '%+.2f' % S['cpu']['V_minus_L_median'] if 'V_minus_L_median' in S['cpu'] else 'n/a',
                                 '%+.2f' % S['cpu']['V_minus_P_median'] if 'V_minus_P_median' in S['cpu'] else 'n/a')}
    json.dump(S, open(os.path.join(a.out, 'summary.json'), 'w'), indent=1, default=str)
    L = ['# Task 14 live validation tables (generated by stats_t14.py)', '', S['headline']['line'], '',
         '| Run | Arm | Outcome | Goals | Abort codes / attribution | Exposure m | Stop s | Clear→NORMAL s | '
         'Completion s | CPU cores | Unsafe | Host overlap |', '|---|---|---|---|---|---|---|---|---|---|---|---|']
    f = lambda x, d=3: '–' if x is None else ('%.*f' % (d, x) if isinstance(x, float) else str(x))
    for r in S['runs']:
        ab = '; '.join('%s %s' % (d.get('error_code'), d.get('attribution')) for d in r.get('attempt_details') or []
                       if d.get('status') == 'aborted') or '–'
        L.append('| %s | %s | %s%s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            r['run_id'], ARM_CODE.get(r['arm'], r['arm']), r.get('mission_state') or r.get('class'),
            ' (%s)' % r['mission_reason'] if r.get('mission_state') == 'FAILED' else '', r.get('attempts'), ab,
            f(r['exposure_m']), f(r['stop_time_s'], 2),
            ', '.join(f(x, 2) for x in r.get('normal_after_clear_s') or []) or '–', f(r.get('completion_s'), 1),
            f(r.get('cpu_cores'), 2), r.get('unsafe_events'), ', '.join(r['host_overlap']) or '–'))
    L += ['', '## Matched clean overhead (R0, M1 + M2, n = 2 per arm)', '',
          '| Arm | CPU cores (median, runs) | RSS MiB | RTF | Completion s |', '|---|---|---|---|---|']
    for k in ('P', 'L', 'V'):
        x = S['cpu'][k]
        L.append('| %s | %s %s | %s | %s | %s |' % (
            k, f(x['cpu_cores']['median'], 2) if x['cpu_cores'] else '–',
            [round(v, 2) for v in (x['cpu_cores'] or {}).get('values', [])],
            f((x['rss_med_mib'] or {}).get('median'), 0), f((x['rtf'] or {}).get('median'), 3),
            f((x['completion_s'] or {}).get('median'), 1)))
    for k in ('V_minus_L_median', 'V_minus_P_median', 'L_minus_P_median'):
        if k in S['cpu']:
            L.append('- %s: %+.2f cores' % (k, S['cpu'][k]))
    L += ['', 'Every number is descriptive (n = 1-3); no equivalence is claimed from small differences.']
    open(os.path.join(a.out, 'tables.md'), 'w').write('\n'.join(L) + '\n')
    print(S['headline']['line'])


if __name__ == '__main__':
    main()
