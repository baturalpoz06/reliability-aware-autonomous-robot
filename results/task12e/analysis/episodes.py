#!/usr/bin/env python3
"""Task 12E stage 2b: halt episodes with their times (derived, in memory, read-only).

The frozen scorer (benchmark_scoring.score) classifies every Collision-Monitor-caused halt as 'cm_stop' before it
checks the expected-response windows, so the registered arm-equivalent metric `healthy_halts_per_min` puts CM stops
that happen *inside* fault windows over *healthy* minutes. This script re-runs the frozen analyzer with a wrapper that
captures the Score object, and reports each episode's start relative to the windows. The registered values are not
changed; the window-restricted count is a labelled derived metric.

Output: results/task12e/episodes.jsonl, results/task12e/episodes_summary.json
"""
import json
import os

import common as C
from stats import poisson_rate, cp

bc, _, nc, _ = C.import_frozen()
bs = bc.bs


def main():
    occ = nc.OccupancyMap(C.MAP_YAML).occupied_points()
    runs = C.load_runs()
    captured = {}
    orig = bs.score

    def wrapper(rec, params=None):
        s = orig(rec, params)
        captured['s'] = s
        return s

    bc.bs.score = wrapper
    out = []
    try:
        for r in runs:
            rd = os.path.join(C.RUNS, r['run_id'])
            res = C.load_json(os.path.join(rd, 'result.json'))
            series = C.load_json(os.path.join(rd, 'series.json'))
            if not r['valid']:   # diagnostic only: pre-/clock rx rows removed (they do not enter the scorer)
                series['rx'] = {k: [x for x in v if x[0] is not None] for k, v in series['rx'].items()}
            captured.clear()
            bc.analyze(res, series, occ)
            s = captured.get('s')
            eps = []
            if s is not None:
                for e in s.episodes:
                    inside = [w for w in s.windows if w[0] <= e.start < w[1]]
                    eps.append({'cls': e.cls, 'cause': e.cause, 'start': e.start, 'end': e.end,
                                'dur': e.end - e.start, 'samples': e.samples,
                                'in_window': bool(inside), 'window_severity': inside[0][3] if inside else None,
                                'rel_onset_wall': (e.start - res['onset_wall']) if res.get('onset_wall') else None})
            out.append({'run_id': r['run_id'], 'valid': r['valid'], 'scenario': r['scenario'], 'arm': r['arm'],
                        'mission': r['mission'], 'healthy_observed_s': s.healthy_observed_s if s else None,
                        'evaluable': s.evaluable if s else None,
                        'windows': [list(w) for w in s.windows] if s else [], 'episodes': eps})
    finally:
        bc.bs.score = orig
    with open(os.path.join(C.OUT, 'episodes.jsonl'), 'w') as f:
        for x in out:
            f.write(json.dumps(x) + '\n')
    summ = {'note': 'DERIVED. healthy_halts_outside_windows counts cm_stop + unattributed_halt + false_stop episodes '
                    'whose start lies outside every expected-response window; registered healthy_halts_per_min is '
                    'unchanged in summary.json.', 'by_arm': {}, 'by_cell': {}}
    for arm in C.ARMS:
        for scope, pred in (('all', lambda x: True), ('R0', lambda x: x['scenario'] == 'R0'),
                            ('faulted', lambda x: x['scenario'] != 'R0')):
            rows = [x for x in out if x['valid'] and x['arm'] == arm and x['evaluable'] and pred(x)]
            k = sum(1 for x in rows for e in x['episodes']
                    if e['cls'] in ('cm_stop', 'unattributed_halt', 'false_stop') and not e['in_window'])
            kin = sum(1 for x in rows for e in x['episodes'] if e['cls'] == 'cm_stop' and e['in_window'])
            runs_k = sum(1 for x in rows if any(e['cls'] in ('cm_stop', 'unattributed_halt', 'false_stop') and
                                                not e['in_window'] for e in x['episodes']))
            tmin = sum(x['healthy_observed_s'] for x in rows) / 60.0
            summ['by_arm']['%s_%s' % (C.ARM_SHORT[arm], scope)] = {
                'runs': len(rows), 'healthy_min': tmin, 'halts_outside_windows': poisson_rate(k, tmin),
                'runs_with_halt_outside': {'k': runs_k, 'n': len(rows), 'ci95': cp(runs_k, len(rows))},
                'cm_stops_inside_windows': kin}
    for sc in C.SCEN_ORDER:
        for arm in C.ARMS:
            rows = [x for x in out if x['valid'] and x['arm'] == arm and x['scenario'] == sc]
            if not rows:
                continue
            summ['by_cell']['%s_%s' % (sc, C.ARM_SHORT[arm])] = {
                cls: {'inside': sum(1 for x in rows for e in x['episodes'] if e['cls'] == cls and e['in_window']),
                      'outside': sum(1 for x in rows for e in x['episodes'] if e['cls'] == cls and not e['in_window'])}
                for cls in ('intended_stop', 'cm_stop', 'unattributed_halt', 'false_stop', 'over_response')}
            summ['by_cell']['%s_%s' % (sc, C.ARM_SHORT[arm])]['outside_detail'] = [
                {'run_id': x['run_id'], 'cls': e['cls'], 'cause': e['cause'], 'dur': e['dur'],
                 'rel_onset_wall': e['rel_onset_wall']}
                for x in rows for e in x['episodes']
                if e['cls'] in ('cm_stop', 'unattributed_halt', 'false_stop') and not e['in_window']]
    C.dump(os.path.join(C.OUT, 'episodes_summary.json'), summ)
    print(json.dumps(summ['by_arm'], indent=0))
    for k, v in summ['by_cell'].items():
        if v['outside_detail']:
            print(k, v['outside_detail'])


if __name__ == '__main__':
    main()
