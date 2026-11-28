"""Task 10A offline replay: deterministic detection/recovery latencies per sensor and fault kind (no Gazebo, no node).

Uses the same replay() and message factories as test_sensor_faults.py. Evaluation period 0.01 s, k = 2, default
thresholds; the dropout and corruption windows start between messages (3.03 s) so phase effects are visible.

  python3 results/task10/tools/offline_latency_table.py > results/task10/offline/latency_table.md
"""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'rar_sim_bringup', 'test'))
from test_sensor_faults import MAKE, RATES, E, cfg  # noqa: E402  (reuse the exact test fixtures)

from rar_sim_bringup import sensor_faults as sf  # noqa: E402
from rar_sim_bringup import sensor_health as sh  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), '..', 'offline')


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = []
    for sensor in ('lidar', 'imu', 'odom'):
        S, P = sh.DEFAULT_STALE_AFTER[sensor], 1.0 / RATES[sensor]
        for kind, expect in (('drop', sh.STALE), ('corrupt', sh.INVALID)):
            start, end = 3.03, 5.03
            mon, ev = sf.replay(sensor, MAKE[sensor], RATES[sensor], 8.0, sf.FaultSchedule([sf.FaultWindow(kind, start, end)]),
                                cfg(sensor), eval_period_s=E, t0=1.0)
            det = sf.first_transition(mon, expect, start)
            rec = sf.first_transition(mon, sh.HEALTHY, end)
            last = max(t for t, a in ev if a != 'drop' and t < start)
            rows.append({'sensor': sensor, 'fault': kind, 'expected': expect, 'S': S, 'P': round(P, 4), 'E': E,
                         'window': [start, end], 'detected_at': round(det.t, 4), 'reasons': det.reasons,
                         'latency_from_window_start': round(det.t - start, 4),
                         'latency_from_last_good_message': round(det.t - last, 4) if kind == 'drop' else None,
                         'recovered_at': round(rec.t, 4), 'recovery_latency': round(rec.t - end, 4),
                         'transitions': [(round(tr.t, 4), tr.new) for tr in mon.transitions]})
    with open(os.path.join(OUT, 'latency_table.json'), 'w') as f:
        json.dump(rows, f, indent=1)
    print('| Sensor | Fault | S (s) | P (s) | Detected | Latency from window start (s) | From last good msg (s) | Recovery latency (s) |')
    print('|---|---|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %.3f | %.4f | %s (%s) | %.3f | %s | %.3f |' % (
            r['sensor'], r['fault'], r['S'], r['P'], r['expected'], ','.join(r['reasons']),
            r['latency_from_window_start'],
            '' if r['latency_from_last_good_message'] is None else '%.3f' % r['latency_from_last_good_message'],
            r['recovery_latency']))


if __name__ == '__main__':
    main()
