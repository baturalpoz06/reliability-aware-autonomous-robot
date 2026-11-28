"""Task 11B post-hoc figures for session A (NOT pre-registered; added after the data was seen, review M3).

  python3 results/task11b/tools/posthoc_a01.py   -> results/task11b/analysis/t11b_a01_posthoc.json
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyze as A                                                     # noqa: E402


def main():
    d = json.load(open(os.path.join(HERE, '..', 'run', 't11b_a01.json')))
    R = A.Run(d)
    T0 = d['T0']
    n = R.first_decision(R.wall_at_sim(T0 + 14.0), 'NORMAL')
    fast = next((t / 100.0 for t in range(int((T0 + 14.0) * 100), int((n[1] + 1.0) * 100))
                 if R.speed(t / 100.0) and R.speed(t / 100.0)[1] > 0.28), None)
    cons = next(((w, s) for w, s, nm, kv in R.rec['monitor'] if nm == 'sensor_health_faulted: yaw_rate_consistency'
                 and s >= T0 + 10.0 and kv['state'] == 'SUSPECT'), None)
    deg = R.first_decision(R.wall_at_sim(T0 + 10.0), 'DEGRADED')
    out = {'note': 'post hoc, not pre-registered',
           'normal_after_bias_end_sim': n[1],
           'max_gt_speed_and_yaw_rate_bias_end_to_normal': R.max_speed(T0 + 14.0, n[1]),
           'first_gt_yaw_rate_above_0.28_after_bias_end_sim': fast,
           'first_gt_yaw_rate_above_0.28_minus_normal_s': fast and fast - n[1],
           'gt_yaw_rate_after_normal': {'%.1f' % dt: R.speed(n[1] + dt)[1] for dt in (0.0, 0.1, 0.2, 0.3, 0.4, 0.5)},
           'imu_bias_start_sim': T0 + 10.0, 'consistency_suspect_sim': cons and cons[1],
           'consistency_detection_sim_s': cons and cons[1] - T0 - 10.0,
           'suspect_record_to_degraded_decision_wall_s': cons and deg and deg[0] - cons[0]}
    p = os.path.join(HERE, '..', 'analysis', 't11b_a01_posthoc.json')
    if os.path.exists(p):
        sys.exit('refusing to overwrite %s' % p)
    json.dump(out, open(p, 'w'), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
