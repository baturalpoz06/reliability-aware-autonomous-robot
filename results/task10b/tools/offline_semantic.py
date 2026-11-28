"""Task 10B offline semantic-fault experiments (PREREGISTRATION.md Amendment 1): replay recorded /imu and /odom of an
integration run through the consistency core with data-level faults. Deterministic (seed 11 for S8).

  python3 results/task10b/tools/offline_semantic.py results/task10b/run/t10b_i01.json > results/task10b/offline/summary.md
"""

import json
import os
import random
import statistics
import sys

from rar_sim_bringup import sensor_consistency as sc

OUT = os.path.join(os.path.dirname(__file__), '..', 'offline')
EVAL_DT = 0.05


def run(imu, odom, cfg=None, imu_f=None, odom_f=None):
    """imu/odom: [(stamp, wz)]; imu_f/odom_f(t, wz, state) -> wz apply the fault. Returns (transitions, statuses)."""
    c = sc.YawRateConsistency(cfg or sc.ConsistencyConfig())
    ev = [(t, 0, w) for t, w in imu] + [(t, 1, w) for t, w in odom]
    t_first, t_last = min(e[0] for e in ev), max(e[0] for e in ev)
    k = int(t_first / EVAL_DT) + 1
    while k * EVAL_DT <= t_last:
        ev.append((round(k * EVAL_DT, 6), 2, None))
        k += 1
    ev.sort(key=lambda e: (e[0], e[1]))
    st_imu, st_odom, stats = {}, {}, []
    for t, kind, w in ev:
        if kind == 0:
            c.add_imu(t, imu_f(t, w, st_imu) if imu_f else w)
        elif kind == 1:
            c.add_odom(t, odom_f(t, w, st_odom) if odom_f else w)
        else:
            stats.append((t, c.evaluate(t, True, True)))
    return c.transitions, stats


def episodes(stats, state):
    eps, cur = [], None
    for t, s in stats:
        if s.state == state and cur is None:
            cur = [t, None, list(s.reasons)]
        elif s.state != state and cur is not None:
            cur[1] = t
            eps.append(cur)
            cur = None
    if cur is not None:
        eps.append(cur)
    return eps


def bias(start, end, value):
    return lambda t, w, st: w + value if start <= t < end else w


def stuck(start, end):
    def f(t, w, st):
        if start <= t < end:
            st.setdefault('held', w)
            return st['held']
        st.pop('held', None)
        return w
    return f


def spikes(times, value, tol=1e-6):
    return lambda t, w, st: w + (value(t) if callable(value) else value) if any(abs(t - s) < tol for s in times) else w


def main(path):
    os.makedirs(OUT, exist_ok=True)
    d = json.load(open(path))
    imu = [(t, w) for t, w in d['raw']['imu']]
    odom = [(t, w) for t, w, _ in d['raw']['odom']]
    imu.sort()
    odom.sort()
    # S8: 20 seeded spike times chosen among actual IMU stamps after startup
    rng = random.Random(11)
    cand = [t for t, _ in imu if t > 10.0]
    s8_times = sorted(rng.sample(cand, 20))
    s8_sign = {t: rng.choice((-2.0, 2.0)) for t in s8_times}
    s7_imu = [min((t for t, _ in imu), key=lambda x: abs(x - 15.0))]
    s7_odom = [min((t for t, _ in odom), key=lambda x: abs(x - 22.0))]
    scen = [
        ('S0', 'clean', None, None, None, None),
        ('S1', 'IMU bias +0.02 (below tolerance)', (13.0, 17.0), bias(13.0, 17.0, 0.02), None, None),
        ('S2', 'IMU bias +0.06', (13.0, 17.0), bias(13.0, 17.0, 0.06), None, None),
        ('S3', 'IMU bias +0.10 at rest', (6.0, 9.0), bias(6.0, 9.0, 0.10), None, None),
        ('S4', 'odometry offset -0.10', (21.0, 24.0), None, bias(21.0, 24.0, -0.10), None),
        ('S5', 'IMU stuck while turning', (14.0, 16.0), stuck(14.0, 16.0), None, None),
        ('S6', 'IMU stuck at rest', (6.0, 8.0), stuck(6.0, 8.0), None, None),
        ('S6b', 'IMU stuck at rest, frozen check disabled', (6.0, 8.0), stuck(6.0, 8.0), None,
         sc.ConsistencyConfig(imu_frozen_count=0)),
        ('S7', 'single spikes (IMU +5 at 15.0, odom +1 at 22.0)', None, spikes(s7_imu, 5.0), spikes(s7_odom, 1.0), None),
        ('S8', '20 seeded single-sample IMU spikes of +-2 rad/s', None, spikes(s8_times, lambda t: s8_sign[t]), None, None),
    ]
    rows = []
    for sid, desc, win, fi, fo, cfg in scen:
        tr, stats = run(imu, odom, cfg, fi, fo)
        sus = episodes(stats, sc.SUSPECT)
        first_ok = next((t for t, s in stats if s.state == sc.CONSISTENT), None)
        row = {'id': sid, 'fault': desc, 'window': win, 'suspect_episodes': [[round(a, 3), b and round(b, 3), r] for a, b, r in sus]}
        if win:
            s0, e0 = win
            inside = [e for e in sus if s0 <= e[0] < e0 + 1.0]
            outside = [e for e in sus if not (s0 <= e[0] < e0 + 1.0)]
            det = inside[0] if inside else None
            rec = next((t for t, s in stats if t >= e0 and s.state == sc.CONSISTENT), None)
            row.update({'detected': det is not None, 'latency_s': det and round(det[0] - s0, 3),
                        'reasons': det and det[2], 'recovery_s': rec and round(rec - e0, 3),
                        'false_positive_episodes': len(outside)})
        else:
            row.update({'false_positive_episodes': len([e for e in sus if first_ok is None or e[0] >= first_ok])})
        rows.append(row)
    # S0 residual statistics per motion phase (stamps of the integration run's motion and pause events)
    tr, stats = run(imu, odom)
    c = sc.YawRateConsistency()
    res = []
    orig = c._decide
    c._decide = lambda r, dt: (res.append((r.t, r.r, r.odom)), orig(r, dt))
    run_feed = sorted([(t, 0, w) for t, w in imu] + [(t, 1, w) for t, w in odom], key=lambda e: (e[0], e[1]))
    for t, k, w in run_feed:
        (c.add_imu if k == 0 else c.add_odom)(t, w)
    phases = {'rest (|odom wz| < 0.01)': [r for t, r, o in res if abs(o) < 0.01],
              'turning (|odom wz| >= 0.01)': [r for t, r, o in res if abs(o) >= 0.01]}
    pstats = {}
    for k, v in phases.items():
        a = sorted(abs(x) for x in v)
        pstats[k] = {'n': len(v), 'mean': round(statistics.fmean(v), 6) if v else None,
                     'p50_abs': a and round(a[len(a) // 2], 6), 'p99_abs': a and round(a[int(0.99 * (len(a) - 1))], 6),
                     'max_abs': a and round(a[-1], 6), 'over_tolerance': sum(1 for x in a if x > 0.05)}
    json.dump({'source_run': d['run_id'], 'eval_dt': EVAL_DT, 'config': vars(sc.ConsistencyConfig()), 'scenarios': rows,
               'residual_stats_clean': pstats, 's8_spike_times': s8_times}, open(os.path.join(OUT, 'offline_results.json'), 'w'),
              indent=1)
    print('| ID | Fault | Window | Detected | Latency (s) | Reasons | Recovery (s) | False-positive episodes |')
    print('|---|---|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %s | %s | %s | %s | %s | %d |' % (
            r['id'], r['fault'], r['window'] or '–', r.get('detected', '–'), r.get('latency_s', '–'),
            ','.join(r.get('reasons') or []) or '–', r.get('recovery_s', '–'), r['false_positive_episodes']))
    print()
    print('Clean-replay residual r = imu - odom (rad/s):')
    for k, v in pstats.items():
        print('- %s: %s' % (k, v))


if __name__ == '__main__':
    main(sys.argv[1])
