#!/usr/bin/env python3
"""Task 12E stage 3: host conditions (orders 0-83 on 26 Nov vs 84-149 on 27 Nov) and sensitivity analyses.

The segment is not a design factor: the matrix composition differs between segments (blocks 0-1 and part of block 2
ran first; blocks 3-9 hold only R0, R3, R5, R1 and R6 cells). Raw segment medians are therefore confounded by scenario,
mission and arm. The primary comparison here is *within cell* (scenario x mission x arm): median(segment 1) -
median(segment 0) for each cell that has runs in both segments, summarised across cells.
Segment 0 also overlapped the orphaned Task 12C.3 harness process (alive until 16:11 on 26 Nov) and segment 1 the
concurrent edge-ai job (~2.3 GB RSS, ~1.1 cores); the two host differences cannot be separated.

Outputs: results/task12e/hostcond.json, tables/host_segments.md
"""
import json
import os

import numpy as np

import common as C
from stats import G, compare, describe, poisson_rate, cp

METRICS = ['wall_s', 'rtf', 'mem_avail_min_mib', 'rss_peak_mib', 'cpu_cores', 'load1', 'completion_s',
           'detect_confirmed_s', 'exposure_m', 'stop_time_s', 'normal_recovery_s', 'motion_recovery_s']


def cells(rows):
    out = {}
    for r in rows:
        out.setdefault((r['scenario'], r['mission'], r['arm']), []).append(r)
    return out


def within_cell(valid, metric):
    diffs, detail = [], []
    for key, rs in sorted(cells(valid).items()):
        a = [G[metric](r) for r in rs if r['segment'] == 0 and G[metric](r) is not None]
        b = [G[metric](r) for r in rs if r['segment'] == 1 and G[metric](r) is not None]
        if a and b:
            d = float(np.median(b) - np.median(a))
            diffs.append(d)
            detail.append({'cell': '_'.join(key), 'n0': len(a), 'n1': len(b), 'median0': float(np.median(a)),
                           'median1': float(np.median(b)), 'diff': d,
                           'rel': d / float(np.median(a)) if np.median(a) else None})
    rng = np.random.default_rng(C.BOOT_SEED)
    ci = None
    if len(diffs) >= 3:
        bs = [np.median(rng.choice(diffs, len(diffs))) for _ in range(C.BOOT_N)]
        ci = [float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))]
    rels = [x['rel'] for x in detail if x['rel'] is not None]
    return {'n_cells': len(diffs), 'median_within_cell_diff': float(np.median(diffs)) if diffs else None,
            'ci95_over_cells': ci, 'median_within_cell_rel': float(np.median(rels)) if rels else None,
            'cells_positive': sum(1 for d in diffs if d > 0), 'detail': detail,
            'note': 'CI resamples cells (each cell median is one observation); descriptive.'}


def key_outcomes(rows, label):
    """Registered key outcomes recomputed on a subset (sensitivity)."""
    out = {'label': label, 'n': len(rows)}

    def sub(sc, arm):
        return [r for r in rows if r['scenario'] == sc and r['arm'] == arm]

    r0b = [r for r in sub('R0', 'baseline') if r.get('success')]
    r0p = [r for r in sub('R0', 'proposed') if r.get('success')]
    out['R0_completion_ratio'] = compare(r0b, r0p, G['completion_s'], ratio=True)
    for k in ('cpu_cores', 'rss_med_mib'):
        out['R0_' + k] = compare(sub('R0', 'baseline'), sub('R0', 'proposed'), G[k])
    for sc in ('R3', 'R5', 'R6', 'R1'):
        out[sc + '_exposure'] = compare([r for r in sub(sc, 'baseline') if r.get('fault')],
                                        [r for r in sub(sc, 'proposed') if r.get('fault')], G['exposure_m'])
    for sc in ('R3', 'R5'):
        b = [r for r in sub(sc, 'baseline') if r.get('success')]
        p = [r for r in sub(sc, 'proposed') if r.get('success')]
        out[sc + '_completion'] = compare(b, p, G['completion_s'])
        out[sc + '_success'] = {'B': [len(b), len(sub(sc, 'baseline'))], 'P': [len(p), len(sub(sc, 'proposed'))]}
    pv = [r for r in rows if r['arm'] == 'proposed' and r.get('stops') and r['stops']['evaluable']]
    k = sum(r['stops']['false_stop_count'] for r in pv)
    t = sum(r['stops']['healthy_observed_s'] for r in pv) / 60.0
    out['P_false_stops'] = poisson_rate(k, t)
    out['P_detect_confirmed_R5'] = describe([G['detect_confirmed_s'](r) for r in sub('R5', 'proposed')])
    out['P_detect_confirmed_R3'] = describe([G['detect_confirmed_s'](r) for r in sub('R3', 'proposed')])
    return out


def brief(x):
    if not x or not x.get('evaluable'):
        return 'n/a'
    s = 'B %.3f, P %.3f, P−B %+.3f [%.3f, %.3f]' % (x['median_b'], x['median_p'], x['diff_p_minus_b'],
                                                  *x['diff_ci95'])
    if x.get('ratio_p_over_b') is not None and 'ratio_ci95' in x:
        s += '; ratio %.3f [%.3f, %.3f]' % (x['ratio_p_over_b'], *x['ratio_ci95'])
    return s + ' (n %d/%d)' % (x['n_b'], x['n_p'])


def main():
    runs = C.load_runs()
    valid = [r for r in runs if r['valid']]
    res = {'boundary_order': C.SEGMENT_BOUNDARY_ORDER, 'composition': {}, 'raw_by_segment': {}, 'within_cell': {},
           'sensitivity': {}, 'resume_host_sampler': {}, 'escalations_by_segment': {}, 'invalid_by_segment': {}}
    for seg in (0, 1):
        rs = [r for r in runs if r['segment'] == seg]
        comp = {}
        for r in rs:
            comp['%s_%s' % (r['scenario'], C.ARM_SHORT[r['arm']])] = comp.get(
                '%s_%s' % (r['scenario'], C.ARM_SHORT[r['arm']]), 0) + 1
        res['composition'][seg] = {'n': len(rs), 'cells': dict(sorted(comp.items())),
                                   'orders': [min(r['order'] for r in rs), max(r['order'] for r in rs)]}
        res['raw_by_segment'][seg] = {m: describe([G[m](r) for r in rs if r['valid']]) for m in METRICS}
        for m in METRICS:
            res['raw_by_segment'][seg][m].pop('values', None)
        res['invalid_by_segment'][seg] = {'k': sum(1 for r in rs if not r['valid']), 'n': len(rs),
                                          'ci95': cp(sum(1 for r in rs if not r['valid']), len(rs))}
    audit = C.load_json(os.path.join(C.OUT, 'audit.json'))
    esc = set(audit['escalations'])
    for seg in (0, 1):
        rs = [r for r in runs if r['segment'] == seg]
        k = sum(1 for r in rs if r['run_id'] in esc)
        res['escalations_by_segment'][seg] = {'k': k, 'n': len(rs), 'ci95': cp(k, len(rs))}
    for m in METRICS:
        res['within_cell'][m] = within_cell(valid, m)
    seg0 = [r for r in valid if r['segment'] == 0]
    seg1 = [r for r in valid if r['segment'] == 1]
    res['sensitivity']['pooled_primary'] = key_outcomes(valid, 'all 149 valid runs (primary)')
    res['sensitivity']['segment0_only'] = key_outcomes(seg0, 'orders 0-83 only')
    res['sensitivity']['segment1_only'] = key_outcomes(seg1, 'orders 84-149 only')
    diag = [r for r in runs if not r['valid']]
    res['sensitivity']['with_R3_M1_P_r02_diagnostic'] = key_outcomes(
        valid + diag, 'primary + R3_M1_P_r02 (DIAGNOSTIC re-analysis, pre-/clock rx rows removed)')
    hs = C.load_jsonl(os.path.join(C.REPO, 'results', 'task12d', 'resume_20261127_host_samples.jsonl'))
    res['resume_host_sampler'] = {'n': len(hs), 't_span_s': [hs[0]['t'], hs[-1]['t']] if hs else None,
                                  'avail_mib': describe([h['avail_mib'] for h in hs]),
                                  'swap_used_mib': describe([h['swap_used_mib'] for h in hs]),
                                  'note': 'covers only order 84 (one run); see HOST_CONDITIONS_RESUME.md'}
    for k in ('avail_mib', 'swap_used_mib'):
        res['resume_host_sampler'][k].pop('values', None)
    C.dump(os.path.join(C.OUT, 'hostcond.json'), res)

    md = ['# Host conditions by campaign segment (generated by analysis/hostcond.py)', '',
          'Segment 0 = orders 0–83 (26 Nov 2026), segment 1 = orders 84–149 (27 Nov 2026, resumed with a concurrent '
          '~2.3 GB / ~1.1-core job). Wall times are uncalibrated guest time (≈9 % slow vs NTP) in both segments.', '',
          '## Composition', '']
    for seg in (0, 1):
        c = res['composition'][seg]
        md.append('- Segment %d: %d runs (orders %d–%d): %s' % (seg, c['n'], *c['orders'], ', '.join(
            '%s %d' % kv for kv in c['cells'].items())))
    md += ['', '## Raw medians by segment (confounded by composition)', '',
           '| Metric | segment 0 median [IQR] (n) | segment 1 median [IQR] (n) |', '|---|---|---|']
    for m in METRICS:
        a, b = res['raw_by_segment'][0][m], res['raw_by_segment'][1][m]

        def f(d):
            return '%.3f [%.3f, %.3f] (%d)' % (d['median'], d['q1'], d['q3'], d['n']) if d.get('n') else '–'
        md.append('| %s | %s | %s |' % (m, f(a), f(b)))
    md += ['', '## Within-cell segment difference (segment 1 − segment 0), cells with runs in both segments', '',
           '| Metric | cells | median within-cell diff [95 % CI over cells] | median relative | cells with diff > 0 |',
           '|---|---|---|---|---|']
    for m in METRICS:
        w = res['within_cell'][m]
        if not w['n_cells']:
            md.append('| %s | 0 | – | – | – |' % m)
            continue
        md.append('| %s | %d | %+.4f %s | %s | %d/%d |' % (
            m, w['n_cells'], w['median_within_cell_diff'],
            '[%+.4f, %+.4f]' % tuple(w['ci95_over_cells']) if w['ci95_over_cells'] else '',
            '%+.1f %%' % (100 * w['median_within_cell_rel']) if w['median_within_cell_rel'] is not None else '–',
            w['cells_positive'], w['n_cells']))
    md += ['', 'Invalid runs: segment 0 %d/%d, segment 1 %d/%d. Launch teardown escalations: segment 0 %d/%d, '
           'segment 1 %d/%d.' % (res['invalid_by_segment'][0]['k'], res['invalid_by_segment'][0]['n'],
                                 res['invalid_by_segment'][1]['k'], res['invalid_by_segment'][1]['n'],
                                 res['escalations_by_segment'][0]['k'], res['escalations_by_segment'][0]['n'],
                                 res['escalations_by_segment'][1]['k'], res['escalations_by_segment'][1]['n']),
           '', '## Sensitivity of key outcomes', '']
    for key, s in res['sensitivity'].items():
        md.append('### %s (n = %d)' % (s['label'], s['n']))
        md.append('')
        for k in ('R0_completion_ratio', 'R0_cpu_cores', 'R0_rss_med_mib', 'R1_exposure', 'R3_exposure',
                  'R5_exposure', 'R6_exposure', 'R3_completion', 'R5_completion'):
            md.append('- %s: %s' % (k, brief(s.get(k))))
        fs = s['P_false_stops']
        md.append('- P false stops: %d in %.2f healthy min, upper 95 %% %.3f /min' % (
            fs['events'], fs['exposure'], fs['ci95'][1]))
        md.append('- R3/R5 success B, P: %s / %s' % (s['R3_success'], s['R5_success']))
        md.append('')
    with open(os.path.join(C.OUT, 'tables', 'host_segments.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
