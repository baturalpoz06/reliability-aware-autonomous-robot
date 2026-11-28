"""Task 10C (after review M1): wall-time gaps between changes of the simulation clock, as received by the Task 10B.1
recorder (its `raw.clock_series` keeps every fifth /clock message), and the /clock step in simulation time from session
t10c_p01 (every message). Output: results/task10c/analysis/clock_gaps.json.

  python3 results/task10c/tools/clock_gaps.py
"""

import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
RECORDER_BLOCKS = {'t10b1_r01': (11184.6, 11186.1), 't10b1_r02': (11399.5, 11401.8)}   # queued bursts, docs §4


def gap_stats(gaps):
    g = np.asarray(gaps)
    return {'n': int(g.size), 'p50': float(np.median(g)), 'p99': float(np.percentile(g, 99)),
            'p99.9': float(np.percentile(g, 99.9)), 'max': float(g.max())}


def main():
    out = {'note': 'gap = recorder wall time between two retained /clock samples with different values '
                   '(every 5th message retained, so short gaps are overstated by up to 4 messages)'}
    for run in ('t10b1_r01', 't10b1_r02'):
        d = json.load(open(os.path.join(ROOT, 'results', 'task10b_1', 'run', run + '.json')))
        cs = np.array(d['raw']['clock_series'])
        w, s = cs[:, 0], cs[:, 1]
        idx = np.r_[0, np.where(np.diff(s) != 0)[0] + 1]
        starts, gaps = w[idx[:-1]], np.diff(w[idx])
        a, b = RECORDER_BLOCKS[run]
        outside = [(st, g) for st, g in zip(starts, gaps) if not (a - 0.1 <= st <= b + 0.1)]
        imu_w = np.sort(np.array([x[2] for x in d['raw']['imu']]))
        imu_gaps = [(float(x), float(y - x)) for x, y in zip(imu_w, imu_w[1:]) if y - x > 0.2]
        big = []
        for st, g in zip(starts, gaps):
            if g > 0.2:
                ov = [ig for ig in imu_gaps if ig[0] <= st + 0.05 and ig[0] + ig[1] >= st + g - 0.05]
                big.append({'wall_start': round(float(st), 3), 'gap_s': round(float(g), 3),
                            'in_recorder_block': bool(a - 0.1 <= st <= b + 0.1),
                            'imu_receipt_gap_covers_it': [round(x, 3) for x in ov[0]] if ov else None})
        out[run] = {'all': gap_stats(gaps), 'outside_recorder_blocks': gap_stats([g for _, g in outside]),
                    'gaps_over_0.2s': big}
    d = json.load(open(os.path.join(ROOT, 'results', 'task10c', 'run', 't10c_p01.json')))
    v = np.array([c[1] for c in d['clock']])
    steps = np.diff(v)
    steps = steps[steps > 0]
    out['t10c_p01_clock_step_sim_s'] = {'median': float(np.median(steps)), 'min': float(steps.min()),
                                        'max': float(steps.max())}
    path = os.path.join(ROOT, 'results', 'task10c', 'analysis', 'clock_gaps.json')
    with open(path, 'w') as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
