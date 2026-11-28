#!/usr/bin/env python3
"""Task 13 Phase H: registered analysis of the V2 comparative benchmark (docs/V2_BENCHMARK_PREREGISTRATION.md).

  python3 stats_v2.py <runs.jsonl> <out_dir> [--historical results/task12e/runs.jsonl]

Unit = run. Bootstrap: stratified by mission within arm, 10 000 resamples, seed 13, 95 % percentile CI.
Proportions: Clopper-Pearson; two-arm success: Fisher exact (two-sided). Historical Task 12D values (V1 'proposed' =
P_hist, 'baseline' = B_hist) are labelled and never pooled with the new runs.
"""
import argparse
import json
import os

import numpy as np
from scipy import stats as sps

ARMS = ['baseline', 'proposed', 'v2', 'retry', 'v2fixed']
CODE = {'baseline': 'B', 'proposed': 'P', 'v2': 'V', 'retry': 'G', 'v2fixed': 'F'}
SCEN = ['R0', 'R1', 'R2', 'R3', 'R5', 'R4']
BOOT_N, SEED = 10000, 13


def cp(k, n):
    if n == 0:
        return [None, None]
    return [0.0 if k == 0 else float(sps.beta.ppf(0.025, k, n - k + 1)),
            1.0 if k == n else float(sps.beta.ppf(0.975, k + 1, n - k))]


def poisson(k, t):
    if t <= 0:
        return {'events': k, 'exposure_min': t, 'rate': None, 'ci95': [None, None]}
    lo = 0.0 if k == 0 else sps.chi2.ppf(0.025, 2 * k) / 2
    return {'events': k, 'exposure_min': t, 'rate': k / t,
            'ci95': [float(lo / t), float(sps.chi2.ppf(0.975, 2 * k + 2) / 2 / t)]}


def describe(vals):
    v = [float(x) for x in vals if x is not None]
    if not v:
        return {'n': 0, 'values': []}
    a = np.asarray(v)
    return {'n': len(v), 'median': float(np.median(a)), 'q1': float(np.percentile(a, 25)),
            'q3': float(np.percentile(a, 75)), 'min': float(a.min()), 'max': float(a.max()), 'values': v}


def boot_diff(rows_a, rows_b, get):
    """median(b) - median(a), stratified by mission; returns dict (b is the treatment)."""
    sa = {m: np.asarray([get(r) for r in rows_a if r['mission'] == m and get(r) is not None], float) for m in ('M1', 'M2')}
    sb = {m: np.asarray([get(r) for r in rows_b if r['mission'] == m and get(r) is not None], float) for m in ('M1', 'M2')}
    keys = [m for m in ('M1', 'M2') if len(sa[m]) and len(sb[m])]
    if not keys:
        return {'evaluable': False}
    a_all = np.concatenate([sa[k] for k in keys])
    b_all = np.concatenate([sb[k] for k in keys])
    rng = np.random.default_rng(SEED)
    ba = np.concatenate([rng.choice(sa[k], (BOOT_N, len(sa[k]))) for k in keys], axis=1)
    bb = np.concatenate([rng.choice(sb[k], (BOOT_N, len(sb[k]))) for k in keys], axis=1)
    d = np.median(bb, axis=1) - np.median(ba, axis=1)
    ma, mb = float(np.median(a_all)), float(np.median(b_all))
    return {'evaluable': True, 'strata': keys, 'n_a': int(len(a_all)), 'n_b': int(len(b_all)), 'median_a': ma,
            'median_b': mb, 'diff': mb - ma, 'ci95': [float(np.percentile(d, 2.5)), float(np.percentile(d, 97.5))],
            'rel': (mb - ma) / ma if ma else None}


def fisher(k1, n1, k2, n2):
    if n1 == 0 or n2 == 0:
        return None
    return float(sps.fisher_exact([[k1, n1 - k1], [k2, n2 - k2]])[1])


G = {
    'exposure': lambda r: (r.get('fault') or {}).get('fault_exposed_travel_m'),
    'stop_time': lambda r: (r.get('fault') or {}).get('stopping_time_s'),
    'stop_dist': lambda r: (r.get('fault') or {}).get('stopping_distance_m'),
    'motion_rec': lambda r: (r.get('fault') or {}).get('motion_recovery_s'),
    'detect': lambda r: r.get('detection_latency_wall_s'),
    'n2c_first': lambda r: (r.get('normal_after_clear_s') or [None])[0],
    'n2c_later': None,
    'completion': lambda r: r.get('completion_s'),
    'min_clear': lambda r: (r.get('clearance') or {}).get('min_clearance_m'),
    'cpu': lambda r: r.get('cpu_cores'),
    'rss': lambda r: r.get('rss_med_mib'),
    'rtf': lambda r: r.get('rtf'),
    'attempts': lambda r: r.get('attempts'),
    'wasted': lambda r: sum(1 for s in (r.get('goal_statuses') or []) if s == 'aborted'),
    'submit_nn': lambda r: r.get('submit_non_normal'),
    'resub_lat': lambda r: (r.get('resubmit_latency_s') or [None])[0],
    'clear_resub': lambda r: r.get('clear_to_resubmit_s'),
}


def cell(rows):
    n = len(rows)
    ok = sum(1 for r in rows if r.get('success'))
    reasons = {}
    for r in rows:
        k = r.get('mission_state') or {4: 'SUCCEEDED', 6: 'ABORTED', 5: 'CANCELED'}.get(r.get('status'), str(r.get('status')))
        if r.get('mission_reason') and k == 'FAILED':
            k = 'FAILED:' + r['mission_reason']
        reasons[k] = reasons.get(k, 0) + 1
    out = {'n': n, 'success': {'k': ok, 'n': n, 'ci95': cp(ok, n)}, 'outcomes': reasons,
           'contacts': sum(1 for r in rows if (r.get('clearance') or {}).get('contact')),
           'unsafe_events': sum(r.get('unsafe_events') or 0 for r in rows),
           'blind_motion_events': sum(r.get('blind_motion_events') or 0 for r in rows),
           'submit_non_normal_total': sum(r.get('submit_non_normal') or 0 for r in rows),
           'cancel_sent': sum(1 for r in rows if r.get('cancel_sent'))}
    for k, f in G.items():
        if f is not None:
            out[k] = describe([f(r) for r in rows])
    later = [x for r in rows for x in (r.get('normal_after_clear_s') or [])[1:]]
    out['n2c_later'] = describe(later)
    out['n2c_censored'] = sum(1 for r in rows for x in (r.get('normal_after_clear_s') or []) if x is None)
    st = [r['stops'] for r in rows if r.get('stops') and r['stops'].get('evaluable')]
    fs = sum(s['false_stop_count'] for s in st)
    hh = sum(s['false_stop_count'] + s['cm_stop_count'] + s['unattributed_halt_count'] for s in st)
    tmin = sum(s['healthy_observed_s'] for s in st) / 60.0
    out['false_stops'] = poisson(fs, tmin)
    out['healthy_halts'] = poisson(hh, tmin)
    return out


def hist_rows(path):
    if not path or not os.path.exists(path):
        return []
    out = []
    for l in open(path):
        r = json.loads(l)
        if not r.get('valid'):
            continue
        out.append({'scenario': r['scenario'], 'mission': r['mission'], 'arm': r['arm'] + '_hist',
                    'success': r.get('success'), 'status': r.get('status'), 'fault': r.get('fault'),
                    'clearance': r.get('clearance'),
                    'detection_latency_wall_s': (r.get('derived') or {}).get('detect_latency_confirmed_wall_s'),
                    'completion_s': r.get('completion_time_s') if r.get('success') else None,
                    'normal_after_clear_s': [w.get('normal_after_clear_wall_s') for w in
                                             (r.get('derived') or {}).get('normal_recovery') or [] if w.get('cleared')],
                    'cpu_cores': ((r.get('derived') or {}).get('resources') or {}).get('cpu_cores_wall'),
                    'rss_med_mib': ((r.get('derived') or {}).get('resources') or {}).get('rss_median_mib'),
                    'rtf': r.get('rtf'), 'stops': r.get('stops')})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs')
    ap.add_argument('out')
    ap.add_argument('--historical', default=None)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    allr = [json.loads(l) for l in open(a.runs)]
    valid = [r for r in allr if r.get('valid')]
    hist = hist_rows(a.historical)
    S = {'n_attempted': len(allr), 'n_valid': len(valid),
         'excluded': [{'run_id': r['run_id'], 'class': r['class']} for r in allr if not r.get('valid')],
         'cells': {}, 'historical_cells': {}, 'comparisons': {}}

    def rows(sc, arm, src=valid, mission=None):
        return [r for r in src if r['scenario'] == sc and r['arm'] == arm and (mission is None or r['mission'] == mission)]
    for sc in SCEN:
        S['cells'][sc] = {}
        for arm in ARMS:
            rr = rows(sc, arm)
            if rr:
                S['cells'][sc][arm] = {'pooled': cell(rr), 'M1': cell(rows(sc, arm, mission='M1')),
                                       'M2': cell(rows(sc, arm, mission='M2'))}
        S['historical_cells'][sc] = {}
        for arm in ('baseline_hist', 'proposed_hist'):
            rr = rows(sc, arm, hist)
            if rr:
                S['historical_cells'][sc][arm] = cell(rr)
    C = S['comparisons']
    # O1 mission continuity
    for sc in ('R1', 'R2', 'R1+R2'):
        scs = ['R1', 'R2'] if sc == 'R1+R2' else [sc]
        v = [r for s in scs for r in rows(s, 'v2')]
        g = [r for s in scs for r in rows(s, 'retry')]
        ph = [r for s in scs for r in rows(s, 'proposed_hist', hist)]
        bh = [r for s in scs for r in rows(s, 'baseline_hist', hist)]
        k = lambda rr: sum(1 for r in rr if r.get('success'))
        C['O1_' + sc] = {'V': [k(v), len(v), cp(k(v), len(v))], 'G': [k(g), len(g), cp(k(g), len(g))],
                         'P_hist': [k(ph), len(ph), cp(k(ph), len(ph))], 'B_hist': [k(bh), len(bh), cp(k(bh), len(bh))],
                         'fisher_V_vs_G': fisher(k(v), len(v), k(g), len(g)),
                         'fisher_V_vs_P_hist (historical)': fisher(k(v), len(v), k(ph), len(ph))}
    # O2 fault awareness V vs G
    for sc in ('R1', 'R2', 'R4'):
        v, g = rows(sc, 'v2'), rows(sc, 'retry')
        C['O2_' + sc] = {m: boot_diff(g, v, G[m]) for m in ('attempts', 'wasted', 'submit_nn')}
        C['O2_' + sc]['totals'] = {'V': {m: sum(G[m](r) or 0 for r in v) for m in ('attempts', 'wasted', 'submit_nn')},
                                   'G': {m: sum(G[m](r) or 0 for r in g) for m in ('attempts', 'wasted', 'submit_nn')}}
    # O3 safety non-regression V vs P (concurrent) and vs P_hist
    for sc in ('R1', 'R2', 'R3', 'R5', 'R4'):
        C['O3_' + sc] = {}
        for m in ('exposure', 'stop_time', 'stop_dist', 'detect'):
            C['O3_' + sc][m] = {'V_vs_P_concurrent': boot_diff(rows(sc, 'proposed'), rows(sc, 'v2'), G[m]),
                                'V_vs_P_hist': boot_diff(rows(sc, 'proposed_hist', hist), rows(sc, 'v2'), G[m])}
    # O4 recovery adaptation V vs F
    for sc in ('R5', 'R3'):
        C['O4_' + sc] = {m: boot_diff(rows(sc, 'v2fixed'), rows(sc, 'v2'), G[m])
                         for m in ('n2c_first', 'motion_rec', 'completion')}
    # secondary: completion vs concurrent P / B and G; resources R0
    for sc in ('R0', 'R1', 'R2', 'R3', 'R5'):
        C['completion_' + sc] = {
            'V_vs_P': boot_diff(rows(sc, 'proposed'), rows(sc, 'v2'), G['completion']),
            'V_vs_B': boot_diff(rows(sc, 'baseline'), rows(sc, 'v2'), G['completion']),
            'V_vs_G': boot_diff(rows(sc, 'retry'), rows(sc, 'v2'), G['completion']),
            'V_vs_P_hist': boot_diff(rows(sc, 'proposed_hist', hist), rows(sc, 'v2'), G['completion']),
            'V_vs_B_hist': boot_diff(rows(sc, 'baseline_hist', hist), rows(sc, 'v2'), G['completion'])}
    C['resources_R0'] = {m: {'V_vs_P': boot_diff(rows('R0', 'proposed'), rows('R0', 'v2'), G[m]),
                             'V_vs_B': boot_diff(rows('R0', 'baseline'), rows('R0', 'v2'), G[m]),
                             'P_vs_B': boot_diff(rows('R0', 'baseline'), rows('R0', 'proposed'), G[m])}
                         for m in ('cpu', 'rss', 'rtf')}
    allv = [r for r in valid if r['arm'] in ('v2', 'v2fixed')]
    st = [r['stops'] for r in allv if r.get('stops') and r['stops'].get('evaluable')]
    S['false_stops_V2_arms'] = poisson(sum(s['false_stop_count'] for s in st),
                                       sum(s['healthy_observed_s'] for s in st) / 60.0)
    S['unsafe_events_total'] = {arm: sum(r.get('unsafe_events') or 0 for r in valid if r['arm'] == arm) for arm in ARMS}
    S['contacts_total'] = sum(1 for r in valid if (r.get('clearance') or {}).get('contact'))
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(S, f, indent=1, default=str)
    write_tables(S, a.out)
    print('valid %d/%d' % (len(valid), len(allr)))


def fmt(x, nd=3):
    return '–' if x is None else (('%.' + str(nd) + 'f') % x if isinstance(x, float) else str(x))


def mi(d, nd=3):
    return '–' if not d or not d.get('n') else '%s [%s, %s]' % (fmt(d['median'], nd), fmt(d['q1'], nd), fmt(d['q3'], nd))


def bd(x, nd=3):
    if not x or not x.get('evaluable'):
        return 'n/a'
    return '%s → %s: %+.*f [%+.*f, %+.*f] (n %d/%d)' % (fmt(x['median_a'], nd), fmt(x['median_b'], nd), nd, x['diff'],
                                                       nd, x['ci95'][0], nd, x['ci95'][1], x['n_a'], x['n_b'])


def write_tables(S, out):
    L = ['# Task 13 V2 benchmark tables (generated by stats_v2.py)', '',
         'Medians [IQR]; CIs 95 %. Codes: B standard Nav2, P V1, V V2, G generic retry, F V2 fixed hold; *_hist = '
         'Task 12D historical (labelled, not pooled).', '',
         '## Outcomes per scenario and arm (missions pooled)', '',
         '| Scenario | Arm | n | Success [CP] | Outcomes | Attempts | Aborted goals | Submits not NORMAL | '
         'Exposure m | Stop s | Clear→NORMAL 1st s | Clear→NORMAL later s | Motion rec s | Completion s | Unsafe | Contacts |',
         '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for sc, arms in S['cells'].items():
        for arm, c in arms.items():
            p = c['pooled']
            L.append('| %s | %s | %d | %d/%d [%.0f, %.0f %%] | %s | %s | %s | %d | %s | %s | %s | %s | %s | %s | %d | %d |' % (
                sc, CODE[arm], p['n'], p['success']['k'], p['n'], 100 * p['success']['ci95'][0],
                100 * p['success']['ci95'][1], ', '.join('%s %d' % kv for kv in sorted(p['outcomes'].items())),
                mi(p['attempts'], 0), mi(p['wasted'], 0), p['submit_non_normal_total'], mi(p['exposure']),
                mi(p['stop_time']), mi(p['n2c_first'], 2), mi(p['n2c_later'], 2), mi(p['motion_rec'], 2),
                mi(p['completion'], 1), p['unsafe_events'], p['contacts']))
        for arm, p in S['historical_cells'].get(sc, {}).items():
            L.append('| %s | %s | %d | %d/%d [%.0f, %.0f %%] | (historical) | 1 | – | – | %s | %s | %s | %s | %s | %s | – | %d |' % (
                sc, CODE[arm.replace('_hist', '')] + '_hist', p['n'], p['success']['k'], p['n'],
                100 * p['success']['ci95'][0], 100 * p['success']['ci95'][1], mi(p['exposure']), mi(p['stop_time']),
                mi(p['n2c_first'], 2), mi(p['n2c_later'], 2), mi(p['motion_rec'], 2), mi(p['completion'], 1),
                p['contacts']))
    C = S['comparisons']
    L += ['', '## O1 mission continuity (success k/n [CP 95 %])', '',
          '| Set | V | G | P_hist | B_hist | Fisher V vs G | Fisher V vs P_hist |', '|---|---|---|---|---|---|---|']
    for k in ('O1_R1', 'O1_R2', 'O1_R1+R2'):
        x = C[k]
        f = lambda t: '%d/%d [%.0f, %.0f %%]' % (t[0], t[1], 100 * (t[2][0] or 0), 100 * (t[2][1] or 0)) if t[1] else '–'
        L.append('| %s | %s | %s | %s | %s | %s | %s |' % (k[3:], f(x['V']), f(x['G']), f(x['P_hist']), f(x['B_hist']),
                                                          fmt(x['fisher_V_vs_G'], 4),
                                                          fmt(x['fisher_V_vs_P_hist (historical)'], 6)))
    L += ['', '## O2 fault awareness, V vs G (median G → median V: V − G [95 % CI])', '']
    for sc in ('R1', 'R2', 'R4'):
        x = C['O2_' + sc]
        L.append('- %s: attempts %s; aborted goals %s; submissions while not NORMAL %s; totals V %s, G %s' % (
            sc, bd(x['attempts'], 1), bd(x['wasted'], 1), bd(x['submit_nn'], 1), x['totals']['V'], x['totals']['G']))
    L += ['', '## O3 safety non-regression (P → V)', '']
    for sc in ('R1', 'R2', 'R3', 'R5', 'R4'):
        x = C['O3_' + sc]
        L.append('- %s exposure m: concurrent %s; historical %s' % (sc, bd(x['exposure']['V_vs_P_concurrent']),
                                                                  bd(x['exposure']['V_vs_P_hist'])))
        L.append('  - stop time s: concurrent %s; historical %s' % (bd(x['stop_time']['V_vs_P_concurrent']),
                                                                   bd(x['stop_time']['V_vs_P_hist'])))
        L.append('  - detection s (confirmed edge): concurrent %s; historical %s' % (
            bd(x['detect']['V_vs_P_concurrent']), bd(x['detect']['V_vs_P_hist'])))
    L += ['', 'Unsafe events by arm: %s. Contacts: %d.' % (S['unsafe_events_total'], S['contacts_total']),
          'False stops, V2 arms: %d in %.1f healthy min, rate upper 95 %% %s /min.' % (
              S['false_stops_V2_arms']['events'], S['false_stops_V2_arms']['exposure_min'],
              fmt(S['false_stops_V2_arms']['ci95'][1])), '',
          '## O4 recovery adaptation (F fixed → V adaptive)', '']
    for sc in ('R5', 'R3'):
        x = C['O4_' + sc]
        L.append('- %s: clear→NORMAL first window s %s; motion recovery s %s; completion s %s' % (
            sc, bd(x['n2c_first']), bd(x['motion_rec']), bd(x['completion'], 2)))
    L += ['', '## Completion time (successful missions; first goal accepted → successful terminal status, sim s)', '']
    for sc in ('R0', 'R1', 'R2', 'R3', 'R5'):
        x = C['completion_' + sc]
        L.append('- %s: V vs P %s; V vs B %s; V vs G %s; V vs P_hist %s; V vs B_hist %s' % (
            sc, bd(x['V_vs_P'], 2), bd(x['V_vs_B'], 2), bd(x['V_vs_G'], 2), bd(x['V_vs_P_hist'], 2),
            bd(x['V_vs_B_hist'], 2)))
    L += ['', '## Resources, R0 (concurrent)', '']
    for m in ('cpu', 'rss', 'rtf'):
        x = C['resources_R0'][m]
        L.append('- %s: V vs P %s; V vs B %s; P vs B %s' % (m, bd(x['V_vs_P']), bd(x['V_vs_B']), bd(x['P_vs_B'])))
    L += ['', 'With n = 1–4 per arm and cell every comparison is low-powered: a CI that includes 0 or a '
          'non-significant test is inconclusive, never evidence of equivalence.', '']
    with open(os.path.join(out, 'tables.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
