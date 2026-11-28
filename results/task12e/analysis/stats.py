#!/usr/bin/env python3
"""Task 12E stage 2: registered statistical analysis (docs/BENCHMARK_PREREGISTRATION.md §3, design §4.5).

Unit of analysis = run (one value per run per metric). Primary dataset = the 149 runs classified 'valid' by the
campaign; R3_M1_P_r02 (classified infrastructure_failure) is excluded from the primary dataset and appears only in the
labelled sensitivity analysis (hostcond.py).

Statistics:
  - continuous: n, median, IQR, min/max, raw values; B vs P difference of medians (P - B) with a stratified bootstrap
    95 % percentile CI (10 000 resamples, seed 12, runs resampled within each arm x mission stratum);
  - R0 completion-time ratio of medians P/B per mission and pooled, same bootstrap;
  - proportions: Clopper-Pearson exact 95 %; rates: exact Poisson 95 % (chi-square form).
  - R1, R2, R4 are registered as "magnitudes only": their bootstrap intervals are emitted but flagged exploratory.
Outputs: results/task12e/summary.json, tables/*.csv, tables/*.md.
"""
import csv
import math
import os

import numpy as np
from scipy import stats as sps

import common as C

MAGNITUDE_ONLY = {'R1', 'R2', 'R4'}


# ----------------------------------------------------------------------------- statistics helpers
def cp(k, n):
    if n == 0:
        return [None, None]
    lo = 0.0 if k == 0 else sps.beta.ppf(0.025, k, n - k + 1)
    hi = 1.0 if k == n else sps.beta.ppf(0.975, k + 1, n - k)
    return [float(lo), float(hi)]


def poisson_rate(k, t):
    if t <= 0:
        return {'events': k, 'exposure': t, 'rate': None, 'ci95': [None, None]}
    lo = 0.0 if k == 0 else sps.chi2.ppf(0.025, 2 * k) / 2
    hi = sps.chi2.ppf(0.975, 2 * k + 2) / 2
    return {'events': k, 'exposure': t, 'rate': k / t, 'ci95': [float(lo / t), float(hi / t)]}


def describe(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return {'n': 0}
    a = np.asarray(v, float)
    return {'n': len(v), 'median': float(np.median(a)), 'q1': float(np.percentile(a, 25)),
            'q3': float(np.percentile(a, 75)), 'min': float(a.min()), 'max': float(a.max()),
            'mean': float(a.mean()), 'values': [float(x) for x in v]}


def _boot(strata_b, strata_p, stat, n=C.BOOT_N, seed=C.BOOT_SEED):
    """strata_*: {mission: np.array}. Resamples runs within each (arm, mission) stratum, pools strata per arm."""
    rng = np.random.default_rng(seed)
    keys = sorted(set(strata_b) & set(strata_p))
    if not keys or any(len(strata_b[k]) == 0 or len(strata_p[k]) == 0 for k in keys):
        return None
    b = np.concatenate([rng.choice(strata_b[k], (n, len(strata_b[k]))) for k in keys], axis=1)
    p = np.concatenate([rng.choice(strata_p[k], (n, len(strata_p[k]))) for k in keys], axis=1)
    mb, mp = np.median(b, axis=1), np.median(p, axis=1)
    with np.errstate(divide='ignore', invalid='ignore'):
        return stat(mb, mp)


def compare(rows_b, rows_p, getter, missions=C.MISSIONS, ratio=False):
    """Difference (or ratio) of medians P vs B, pooled over the given mission strata."""
    sb = {m: np.asarray([getter(r) for r in rows_b if r['mission'] == m and getter(r) is not None], float)
          for m in missions}
    spp = {m: np.asarray([getter(r) for r in rows_p if r['mission'] == m and getter(r) is not None], float)
           for m in missions}
    sb = {m: v for m, v in sb.items() if len(v)}
    spp = {m: v for m, v in spp.items() if len(v)}
    keys = sorted(set(sb) & set(spp))
    if not keys:
        return {'evaluable': False, 'reason': 'no observations in a common mission stratum'}
    b_all = np.concatenate([sb[k] for k in keys])
    p_all = np.concatenate([spp[k] for k in keys])
    mb, mp = float(np.median(b_all)), float(np.median(p_all))
    res = {'evaluable': True, 'strata': keys, 'n_b': int(len(b_all)), 'n_p': int(len(p_all)),
           'median_b': mb, 'median_p': mp, 'diff_p_minus_b': mp - mb,
           'rel_diff': (mp - mb) / mb if mb else None}
    bd = _boot({k: sb[k] for k in keys}, {k: spp[k] for k in keys}, lambda b, p: p - b)
    res['diff_ci95'] = [float(np.percentile(bd, 2.5)), float(np.percentile(bd, 97.5))]
    if ratio or mb > 0:
        br = _boot({k: sb[k] for k in keys}, {k: spp[k] for k in keys},
                   lambda b, p: np.where(b != 0, p / np.where(b != 0, b, 1.0), np.nan))
        res['ratio_p_over_b'] = mp / mb if mb else None
        res['ratio_ci95'] = [float(np.nanpercentile(br, 2.5)), float(np.nanpercentile(br, 97.5))]
    res['ci_includes_zero'] = res['diff_ci95'][0] <= 0 <= res['diff_ci95'][1]
    return res


# ----------------------------------------------------------------------------- metric getters
def g(path):
    def f(r):
        x = r
        for k in path:
            if x is None:
                return None
            x = x.get(k) if isinstance(x, dict) else None
        return x
    return f


G = {
    'exposure_m': g(['fault', 'fault_exposed_travel_m']),
    'stop_time_s': g(['fault', 'stopping_time_s']),
    'stop_dist_m': g(['fault', 'stopping_distance_m']),
    'motion_recovery_s': g(['fault', 'motion_recovery_s']),
    'completion_s': lambda r: r.get('completion_time_s') if r.get('success') else None,
    'min_clear_m': g(['clearance', 'min_clearance_m']),
    'rtf': g(['rtf']),
    'cpu_cores': g(['derived', 'resources', 'cpu_cores_wall']),
    'cpu_per_sim': g(['derived', 'resources', 'cpu_s_per_sim_s']),
    'rss_med_mib': g(['derived', 'resources', 'rss_median_mib']),
    'rss_peak_mib': g(['derived', 'resources', 'rss_peak_mib']),
    'mem_avail_min_mib': g(['derived', 'resources', 'mem_avail_min_mib']),
    'load1': g(['derived', 'resources', 'load1_median']),
    'path_m': g(['path_length_m']),
    'wall_s': g(['wall_s']),
    'detect_gate_s': g(['detection_latency_wall_s']),
    'detect_confirmed_s': g(['derived', 'detect_latency_confirmed_wall_s']),
    'gate_to_edge_s': g(['derived', 'gate_to_confirmed_edge_wall_s']),
    'normal_recovery_s': lambda r: ((r.get('derived') or {}).get('normal_recovery') or [{}])[0].get(
        'normal_after_clear_wall_s'),
    'k1_limiter_s': g(['derived', 'k1_limiter_stale_latency_wall_s']),
    'healthy_min': lambda r: (r['stops']['healthy_observed_s'] / 60.0) if r.get('stops') else None,
}


def fault_evaluable(r):
    return r['scenario'] != 'R0' and r.get('onset_sim') is not None and not r.get('pre_fault_failure') and \
        (r.get('fault') or {}).get('evaluable')


def cell_summary(rows):
    n = len(rows)
    st = {}
    for r in rows:
        st[r.get('status')] = st.get(r.get('status'), 0) + 1
    k_s = sum(1 for r in rows if r.get('success'))
    k_a = sum(1 for r in rows if r.get('status') == 6)
    k_c = sum(1 for r in rows if r.get('status') == 5)
    fe = [r for r in rows if fault_evaluable(r)]
    stopped = [r for r in fe if (r['fault'] or {}).get('stopped_before_clear')]
    rec_obs = [r for r in fe if G['motion_recovery_s'](r) is not None]
    rec_cens = [r for r in fe if (r['fault'] or {}).get('recovery_censored')]
    out = {
        'n_valid': n, 'status_counts': {str(k): v for k, v in sorted(st.items(), key=lambda x: str(x[0]))},
        'success': {'k': k_s, 'n': n, 'rate': k_s / n if n else None, 'ci95': cp(k_s, n)},
        'nav2_abort': {'k': k_a, 'n': n, 'rate': k_a / n if n else None, 'ci95': cp(k_a, n)},
        'canceled': {'k': k_c, 'n': n},
        'pre_fault_failures': sum(1 for r in rows if r.get('pre_fault_failure')),
        'fault_evaluable': len(fe),
        'exposure_incomplete': sum(1 for r in fe if not (r['fault'] or {}).get('exposure_complete')),
        'stopped_before_clear': {'k': len(stopped), 'n': len(fe)},
        'motion_recovery_observed': len(rec_obs), 'motion_recovery_censored': len(rec_cens),
        'recovery_censor_reasons': {},
        'contact': sum(1 for r in rows if (r.get('clearance') or {}).get('contact')),
        'near_contact': sum(1 for r in rows if (r.get('clearance') or {}).get('near_contact')),
        'clearance_not_evaluable': sum(1 for r in rows if not (r.get('clearance') or {}).get('evaluable')),
        'watchdog_timeouts_total': sum((r.get('watchdog_timeouts') or 0) for r in rows),
        'cm_interventions_total': sum((r.get('cm_interventions') or 0) for r in rows),
        'cm_intervention_runs': sum(1 for r in rows if (r.get('cm_interventions') or 0) > 0),
        'masking_not_ok': sum(1 for r in rows if r.get('masking_ok') is False),
        'fault_ended_before_schedule': sum(1 for r in rows if r.get('fault_ended_before_schedule')),
    }
    for r in rec_cens:
        why = (r.get('derived') or {}).get('recovery_censor_reason') or 'unknown'
        out['recovery_censor_reasons'][why] = out['recovery_censor_reasons'].get(why, 0) + 1
    for name in ('exposure_m', 'stop_time_s', 'stop_dist_m', 'motion_recovery_s'):
        out[name] = describe([G[name](r) for r in fe])
    for name in ('completion_s', 'min_clear_m', 'rtf', 'cpu_cores', 'cpu_per_sim', 'rss_med_mib', 'rss_peak_mib',
                 'mem_avail_min_mib', 'load1', 'path_m', 'wall_s', 'detect_gate_s', 'detect_confirmed_s',
                 'gate_to_edge_s', 'normal_recovery_s', 'k1_limiter_s'):
        out[name] = describe([G[name](r) for r in rows])
    # NORMAL-recovery censoring (P), all windows
    nr = [w for r in rows for w in ((r.get('derived') or {}).get('normal_recovery') or []) if w.get('cleared')]
    out['normal_recovery_windows'] = {'n': len(nr), 'censored': sum(1 for w in nr if w['censored']),
                                      'values_all_windows': [w['normal_after_clear_wall_s'] for w in nr]}
    # detection outcome counts (P)
    det = [r for r in rows if r['arm'] == 'proposed' and r['scenario'] not in ('R0', 'K1')]
    out['detected'] = {'k': sum(1 for r in det if G['detect_confirmed_s'](r) is not None), 'n': len(det),
                       'states': sorted({str((r.get('derived') or {}).get('detect_state')) for r in det})}
    # stops / halts
    ev = [r for r in rows if r.get('stops') and r['stops'].get('evaluable')]
    fs = sum(r['stops']['false_stop_count'] for r in ev)
    hh = sum(r['stops']['false_stop_count'] + r['stops']['cm_stop_count'] + r['stops']['unattributed_halt_count']
             for r in ev)
    tmin = sum(r['stops']['healthy_observed_s'] for r in ev) / 60.0
    out['stops'] = {
        'evaluable_runs': len(ev), 'not_evaluable_runs': len(rows) - len(ev),
        'false_stop': poisson_rate(fs, tmin),
        'runs_with_false_stop': {'k': sum(1 for r in ev if r['stops']['false_stop_count'] > 0), 'n': len(ev),
                                 'ci95': cp(sum(1 for r in ev if r['stops']['false_stop_count'] > 0), len(ev))},
        'healthy_halts': poisson_rate(hh, tmin),
        'cm_stop_count': sum(r['stops']['cm_stop_count'] for r in ev),
        'unattributed_halt_count': sum(r['stops']['unattributed_halt_count'] for r in ev),
        'over_response_count': sum(r['stops']['over_response_count'] for r in ev),
        'over_response_runs': sum(1 for r in ev if r['stops']['over_response_count'] > 0),
        'intended_stop_count': sum(r['stops']['intended_stop_count'] for r in ev),
        'intended_overrun_s_total': sum(r['stops']['intended_overrun_s'] for r in ev),
        'healthy_observed_min_total': tmin,
        'healthy_observed_min_per_run': describe([r['stops']['healthy_observed_s'] / 60.0 for r in ev]),
        'false_stop_structural_zero': all(r['stops'].get('false_stop_structural_zero') for r in ev) if ev else None,
    }
    return out


COMPARE_METRICS = {   # metric: (row filter, registered?)
    'exposure_m': (fault_evaluable, True),
    'stop_time_s': (fault_evaluable, True),
    'stop_dist_m': (fault_evaluable, True),
    'motion_recovery_s': (fault_evaluable, True),
    'completion_s': (lambda r: True, True),
    'min_clear_m': (lambda r: True, False),
    'cpu_cores': (lambda r: True, False),
    'rss_med_mib': (lambda r: True, False),
    'rtf': (lambda r: True, False),
}


def censor_note(rb, rp, metric):
    """Stopping/recovery comparisons are only computed when no run in either arm is censored."""
    if metric in ('stop_time_s', 'stop_dist_m'):
        cb = sum(1 for r in rb if fault_evaluable(r) and G[metric](r) is None)
        cpp = sum(1 for r in rp if fault_evaluable(r) and G[metric](r) is None)
        return cb, cpp
    if metric == 'motion_recovery_s':
        cb = sum(1 for r in rb if fault_evaluable(r) and G[metric](r) is None)
        cpp = sum(1 for r in rp if fault_evaluable(r) and G[metric](r) is None)
        return cb, cpp
    if metric == 'completion_s':
        return sum(1 for r in rb if not r.get('success')), sum(1 for r in rp if not r.get('success'))
    return 0, 0


def comparisons(valid, scen):
    out = {}
    rb = [r for r in valid if r['scenario'] == scen and r['arm'] == 'baseline']
    rp = [r for r in valid if r['scenario'] == scen and r['arm'] == 'proposed']
    if not rb or not rp:
        return {'evaluable': False, 'reason': 'single-arm scenario'}
    for m, (flt, reg) in COMPARE_METRICS.items():
        if scen == 'R0' and m in ('exposure_m', 'stop_time_s', 'stop_dist_m', 'motion_recovery_s'):
            continue
        b = [r for r in rb if flt(r)]
        p = [r for r in rp if flt(r)]
        cb, cpp = censor_note(b, p, m)
        entry = {'censored_or_missing_b': cb, 'censored_or_missing_p': cpp,
                 'status': 'exploratory (registered: magnitudes only)' if scen in MAGNITUDE_ONLY and reg else
                 ('registered' if reg else 'descriptive')}
        if m in ('stop_time_s', 'stop_dist_m', 'motion_recovery_s') and (cb or cpp):
            entry.update({'evaluable': False, 'reason': 'censored observations (no stop / no recovery) in at least '
                                                        'one arm; medians of censored data not compared'})
            out[m] = entry
            continue
        per = {}
        for mis in C.MISSIONS:
            per[mis] = compare([r for r in b if r['mission'] == mis], [r for r in p if r['mission'] == mis],
                               G[m], missions=[mis])
        entry['pooled'] = compare(b, p, G[m])
        entry['per_mission'] = per
        out[m] = entry
    return out


def main():
    runs = C.load_runs()
    valid = [r for r in runs if r['valid']]
    excluded = [{'run_id': r['run_id'], 'class': r['class'], 'order': r['order']} for r in runs if not r['valid']]
    summary = {'n_attempted': len(runs), 'n_valid': len(valid), 'excluded': excluded, 'cells': {},
               'comparisons': {}, 'r0_overhead': {}, 'false_stops': {}}
    for sc in C.SCEN_ORDER:
        summary['cells'][sc] = {}
        for arm in C.ARMS:
            rows = [r for r in valid if r['scenario'] == sc and r['arm'] == arm]
            if not rows:
                continue
            att = [r for r in runs if r['scenario'] == sc and r['arm'] == arm]
            summary['cells'][sc][arm] = {'pooled': dict(cell_summary(rows), n_attempted=len(att))}
            for mis in C.MISSIONS:
                mr = [r for r in rows if r['mission'] == mis]
                summary['cells'][sc][arm][mis] = dict(cell_summary(mr), n_attempted=sum(
                    1 for r in att if r['mission'] == mis))
        summary['comparisons'][sc] = comparisons(valid, sc)
    # registered clean mission-time overhead: ratio of medians P/B in R0
    r0b = [r for r in valid if r['scenario'] == 'R0' and r['arm'] == 'baseline' and r.get('success')]
    r0p = [r for r in valid if r['scenario'] == 'R0' and r['arm'] == 'proposed' and r.get('success')]
    summary['r0_overhead'] = {'pooled': compare(r0b, r0p, G['completion_s'], ratio=True),
                              'M1': compare(r0b, r0p, G['completion_s'], missions=['M1'], ratio=True),
                              'M2': compare(r0b, r0p, G['completion_s'], missions=['M2'], ratio=True),
                              'note': 'A CI that includes 1.0 is not evidence of equivalence.'}
    for k in ('path_m', 'cpu_cores', 'cpu_per_sim', 'rss_med_mib', 'rss_peak_mib', 'rtf'):
        summary['r0_overhead'][k] = compare([r for r in valid if r['scenario'] == 'R0' and r['arm'] == 'baseline'],
                                            [r for r in valid if r['scenario'] == 'R0' and r['arm'] == 'proposed'],
                                            G[k])
    # registered false-stop outcome: P, all scenarios pooled
    pv = [r for r in valid if r['arm'] == 'proposed']
    bv = [r for r in valid if r['arm'] == 'baseline']
    summary['false_stops'] = {'P_all': cell_summary(pv)['stops'], 'B_all': cell_summary(bv)['stops'],
                              'P_R0': cell_summary([r for r in pv if r['scenario'] == 'R0'])['stops'],
                              'B_R0': cell_summary([r for r in bv if r['scenario'] == 'R0'])['stops'],
                              'note': 'Poisson CI assumes independent events at a constant rate; healthy exposure '
                                      'is short; a zero-event bound applies to this setup only.'}
    # all-scenario arm-level resource summary (descriptive)
    summary['arm_resources'] = {arm: {k: describe([G[k](r) for r in valid if r['arm'] == arm])
                                      for k in ('cpu_cores', 'cpu_per_sim', 'rss_med_mib', 'rss_peak_mib', 'rtf',
                                                'mem_avail_min_mib')} for arm in C.ARMS}
    C.dump(os.path.join(C.OUT, 'summary.json'), summary)
    write_tables(summary)
    print('ok', len(valid))


# ----------------------------------------------------------------------------- tables
def fmt(x, nd=3):
    if x is None:
        return '–'
    if isinstance(x, float):
        return ('%.' + str(nd) + 'f') % x
    return str(x)


def med_iqr(d, nd=3):
    if not d or d.get('n', 0) == 0:
        return '–'
    return '%s [%s, %s]' % (fmt(d['median'], nd), fmt(d['q1'], nd), fmt(d['q3'], nd))


def ci(c, nd=3, pct=False):
    if not c or c[0] is None:
        return '–'
    if pct:
        return '[%.0f %%, %.0f %%]' % (100 * c[0], 100 * c[1])
    return '[%s, %s]' % (fmt(c[0], nd), fmt(c[1], nd))


def write_tables(s):
    T = os.path.join(C.OUT, 'tables')
    os.makedirs(T, exist_ok=True)
    # Table 1: outcomes per scenario x arm x mission
    hdr = ['scenario', 'arm', 'mission', 'n_attempted', 'n_valid', 'succeeded', 'success_rate', 'success_ci_lo',
           'success_ci_hi', 'nav2_aborted', 'canceled', 'fault_evaluable', 'exposure_med_m', 'exposure_q1',
           'exposure_q3', 'stopped', 'stop_time_med_s', 'stop_dist_med_m', 'detect_confirmed_med_s',
           'detect_gate_med_s', 'motion_rec_obs', 'motion_rec_censored', 'motion_rec_med_s', 'normal_rec_med_s',
           'normal_rec_windows', 'normal_rec_censored', 'completion_med_s', 'completion_q1', 'completion_q3',
           'min_clear_min_m', 'contact', 'near_contact', 'false_stops', 'healthy_min', 'cm_stops',
           'unattributed_halts', 'over_response', 'rtf_med', 'cpu_cores_med', 'rss_med_mib']
    rows = []
    for sc, arms in s['cells'].items():
        for arm, cells in arms.items():
            for mis in ('M1', 'M2', 'pooled'):
                c = cells.get(mis)
                if not c:
                    continue
                rows.append([sc, C.ARM_SHORT[arm], mis, c['n_attempted'], c['n_valid'], c['success']['k'],
                             c['success']['rate'], *c['success']['ci95'], c['nav2_abort']['k'], c['canceled']['k'],
                             c['fault_evaluable'], c['exposure_m'].get('median'), c['exposure_m'].get('q1'),
                             c['exposure_m'].get('q3'), c['stopped_before_clear']['k'],
                             c['stop_time_s'].get('median'), c['stop_dist_m'].get('median'),
                             c['detect_confirmed_s'].get('median'), c['detect_gate_s'].get('median'),
                             c['motion_recovery_observed'], c['motion_recovery_censored'],
                             c['motion_recovery_s'].get('median'), c['normal_recovery_s'].get('median'),
                             c['normal_recovery_windows']['n'], c['normal_recovery_windows']['censored'],
                             c['completion_s'].get('median'), c['completion_s'].get('q1'),
                             c['completion_s'].get('q3'), c['min_clear_m'].get('min'), c['contact'],
                             c['near_contact'], c['stops']['false_stop']['events'],
                             c['stops']['healthy_observed_min_total'], c['stops']['cm_stop_count'],
                             c['stops']['unattributed_halt_count'], c['stops']['over_response_count'],
                             c['rtf'].get('median'), c['cpu_cores'].get('median'), c['rss_med_mib'].get('median')])
    with open(os.path.join(T, 'cells.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(hdr)
        w.writerows(rows)
    # Table 2: comparisons
    hdr2 = ['scenario', 'metric', 'status', 'stratum', 'n_b', 'n_p', 'median_b', 'median_p', 'diff_p_minus_b',
            'diff_ci_lo', 'diff_ci_hi', 'rel_diff', 'ratio', 'ratio_ci_lo', 'ratio_ci_hi', 'censored_b',
            'censored_p', 'note']
    rows2 = []
    for sc, comp in s['comparisons'].items():
        if not comp or comp.get('evaluable') is False:
            continue
        for m, e in comp.items():
            if e.get('evaluable') is False:
                rows2.append([sc, m, e['status'], 'pooled', '', '', '', '', '', '', '', '', '', '', '',
                              e['censored_or_missing_b'], e['censored_or_missing_p'], e['reason']])
                continue
            for stratum, x in [('pooled', e['pooled'])] + list(e['per_mission'].items()):
                if not x.get('evaluable'):
                    continue
                rows2.append([sc, m, e['status'], stratum, x['n_b'], x['n_p'], x['median_b'], x['median_p'],
                              x['diff_p_minus_b'], *x['diff_ci95'], x['rel_diff'], x.get('ratio_p_over_b'),
                              *(x.get('ratio_ci95') or [None, None]), e['censored_or_missing_b'],
                              e['censored_or_missing_p'], ''])
    with open(os.path.join(T, 'comparisons.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(hdr2)
        w.writerows(rows2)
    # Markdown key tables
    md = ['# Task 12E key tables (generated by analysis/stats.py; do not edit by hand)', '',
          'Medians with [IQR]; CIs are 95 %. B = baseline (nav2_headless), P = proposed (nav2_enforced). '
          'Sim time for kinematics, uncalibrated guest wall time (≈9 % slow) for latencies.', '',
          '## Mission outcome and fault exposure (missions pooled)', '',
          '| Scenario | Arm | n | Succeeded (CP 95 %) | Nav2 aborted | Canceled | Fault-exposed travel m | '
          'Stopped / evaluable | Stop time s | Stop distance m |', '|---|---|---|---|---|---|---|---|---|---|']
    for sc, arms in s['cells'].items():
        for arm, cells in arms.items():
            c = cells['pooled']
            md.append('| %s | %s | %d | %d/%d %s | %d | %d | %s | %d/%d | %s | %s |' % (
                sc, C.ARM_SHORT[arm], c['n_valid'], c['success']['k'], c['n_valid'], ci(c['success']['ci95'], pct=True),
                c['nav2_abort']['k'], c['canceled']['k'], med_iqr(c['exposure_m']),
                c['stopped_before_clear']['k'], c['fault_evaluable'], med_iqr(c['stop_time_s']),
                med_iqr(c['stop_dist_m'])))
    md += ['', '## B vs P difference of medians (P − B), stratified bootstrap 95 % CI, missions pooled', '',
           '| Scenario | Metric | Status | median B | median P | P − B [95 % CI] | relative | censored B/P |',
           '|---|---|---|---|---|---|---|---|']
    for sc, comp in s['comparisons'].items():
        if not comp or comp.get('evaluable') is False:
            continue
        for m in ('exposure_m', 'stop_time_s', 'stop_dist_m', 'motion_recovery_s', 'completion_s', 'min_clear_m'):
            e = comp.get(m)
            if not e:
                continue
            if e.get('evaluable') is False:
                md.append('| %s | %s | %s | – | – | not compared (censored) | – | %d/%d |' % (
                    sc, m, e['status'], e['censored_or_missing_b'], e['censored_or_missing_p']))
                continue
            x = e['pooled']
            if not x.get('evaluable'):
                continue
            md.append('| %s | %s | %s | %s | %s | %s %s | %s | %d/%d |' % (
                sc, m, e['status'], fmt(x['median_b']), fmt(x['median_p']), fmt(x['diff_p_minus_b']),
                ci(x['diff_ci95']), ('%+.0f %%' % (100 * x['rel_diff'])) if x['rel_diff'] is not None else '–',
                e['censored_or_missing_b'], e['censored_or_missing_p']))
    o = s['r0_overhead']
    md += ['', '## Clean (R0) mission-time overhead, ratio of medians P/B (registered estimand)', '',
           '| Stratum | n B | n P | median B s | median P s | ratio P/B [95 % CI] | P − B s [95 % CI] |',
           '|---|---|---|---|---|---|---|']
    for k in ('M1', 'M2', 'pooled'):
        x = o[k]
        md.append('| %s | %d | %d | %s | %s | %s %s | %s %s |' % (
            k, x['n_b'], x['n_p'], fmt(x['median_b'], 2), fmt(x['median_p'], 2), fmt(x['ratio_p_over_b']),
            ci(x['ratio_ci95']), fmt(x['diff_p_minus_b'], 2), ci(x['diff_ci95'], 2)))
    md += ['', 'A CI that includes 1.0 is not evidence of equivalence.', '',
           '## Clean (R0) resource overhead (descriptive), missions pooled', '',
           '| Metric | median B | median P | P − B [95 % CI] | relative |', '|---|---|---|---|---|']
    for k, lab in (('cpu_cores', 'CPU cores (sim tree, guest wall)'), ('cpu_per_sim', 'CPU-s per sim-s'),
                   ('rss_med_mib', 'RSS median MiB'), ('rss_peak_mib', 'RSS peak MiB'), ('rtf', 'RTF'),
                   ('path_m', 'Path length m')):
        x = o[k]
        md.append('| %s | %s | %s | %s %s | %s |' % (lab, fmt(x['median_b']), fmt(x['median_p']),
                                                    fmt(x['diff_p_minus_b']), ci(x['diff_ci95']),
                                                    ('%+.1f %%' % (100 * x['rel_diff'])) if x['rel_diff'] else '–'))
    fsd = s['false_stops']
    md += ['', '## False stops and healthy halts', '',
           '| Set | Evaluable runs | Healthy observed min | False stops | Rate /min [exact Poisson 95 %] | '
           'Runs with ≥1 false stop [CP] | Healthy halts (false+CM+unattributed) | Halt rate /min [95 %] |',
           '|---|---|---|---|---|---|---|---|']
    for k in ('P_all', 'B_all', 'P_R0', 'B_R0'):
        x = fsd[k]
        md.append('| %s | %d | %.2f | %d | %s %s | %d/%d %s | %d | %s %s |' % (
            k, x['evaluable_runs'], x['healthy_observed_min_total'], x['false_stop']['events'],
            fmt(x['false_stop']['rate']), ci(x['false_stop']['ci95']), x['runs_with_false_stop']['k'],
            x['runs_with_false_stop']['n'], ci(x['runs_with_false_stop']['ci95'], pct=True),
            x['healthy_halts']['events'], fmt(x['healthy_halts']['rate']), ci(x['healthy_halts']['ci95'])))
    md += ['', 'B false stops are structurally 0 (no enforcement layer); compare arms with healthy halts.', '',
           '## Detection and recovery (P; wall latencies are uncalibrated guest time)', '',
           '| Scenario | detected/n | latency from confirmed relay edge s | latency from gate write s (frozen '
           'analyzer) | NORMAL after first clearance s | NORMAL windows censored | motion recovery s (sim) | '
           'motion recovery censored (reasons) |', '|---|---|---|---|---|---|---|---|']
    for sc in C.SCEN_ORDER:
        c = s['cells'][sc].get('proposed', {}).get('pooled')
        if not c or sc == 'R0':
            continue
        md.append('| %s | %d/%d | %s | %s | %s | %d/%d | %s | %d %s |' % (
            sc, c['detected']['k'], c['detected']['n'], med_iqr(c['detect_confirmed_s']), med_iqr(c['detect_gate_s']),
            med_iqr(c['normal_recovery_s']), c['normal_recovery_windows']['censored'],
            c['normal_recovery_windows']['n'], med_iqr(c['motion_recovery_s']), c['motion_recovery_censored'],
            c['recovery_censor_reasons'] or ''))
    md += ['', 'K1 (supervisor SIGKILL): kill → first limiter DECISION_STALE status %s s (wall, n=%d).' % (
        med_iqr(s['cells']['K1']['proposed']['pooled']['k1_limiter_s']),
        s['cells']['K1']['proposed']['pooled']['k1_limiter_s']['n']), '']
    with open(os.path.join(T, 'key_tables.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')


if __name__ == '__main__':
    main()
