"""Task 11B baseline (copy of results/task11a/tools/replay_t10c.py; only the output directory differs): the recorded Task 10C pause-session diagnostics through the supervisor engine.

Reads results/task10c/run/t10c_p01.json (unchanged); writes results/task11a/analysis/replay_t10c_p01.json.

  python3 results/task11a/tools/replay_t10c.py [output name, default replay_t10c_p01.json]
"""

import json
import os
import sys

from rar_sim_bringup import safety_supervisor as ss
from rar_sim_bringup.provenance import source_identity
from rar_sim_bringup.safety_supervisor_node import topic_name

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
A1, RESUMED = 15568.01873, 15572.01855            # results/task10c/analysis/t10c_p01_analysis.json
TOPICS = {'lidar': '/scan', 'imu': '/imu', 'odom': '/odom'}


def to_report(x):
    st = {}
    for k, kv in x['status'].items():
        if k in ss.INPUTS and (k not in TOPICS or topic_name(str(kv.get('topic', ''))) == TOPICS[k]):
            st[k] = {a: str(b) for a, b in kv.items()}
    return ss.Report(x['t'], st)


def clean(x):
    s = x['status']
    return (s.get('sim_clock', {}).get('state') == 'RUNNING' and all(s.get(n, {}).get('state') == 'HEALTHY'
                                                                      for n in ('lidar', 'imu', 'odom'))
            and s.get('yaw_rate_consistency', {}).get('state') == 'CONSISTENT')


def main():
    d = json.load(open(os.path.join(ROOT, 'results', 'task10c', 'run', 't10c_p01.json')))
    diag = sorted(d['diagnostics'], key=lambda x: x['wall'])
    sup = ss.SafetySupervisor()
    w, i, dec = diag[0]['wall'], 0, []
    while w <= diag[-1]['wall'] + 1.0:
        while i < len(diag) and diag[i]['wall'] <= w:
            sup.receive(to_report(diag[i]), diag[i]['wall'])
            i += 1
        r = sup.evaluate(w)
        dec.append((round(w, 4), r.state, r.reasons, r.triggers))
        w += 0.05
    first_clean = next(x['wall'] for x in diag if clean(x))
    first_normal = next(t for t, s, _, _ in dec if s == ss.NORMAL)
    pre = [s for t, s, _, _ in dec if first_normal <= t < A1]
    first_stop = next((t, r) for t, s, r, _ in dec if t >= A1 and s == ss.STOP_REQUIRED)
    during = [s for t, s, _, _ in dec if first_stop[0] <= t < RESUMED]
    normal_after = next((t for t, s, _, _ in dec if t > RESUMED and s == ss.NORMAL), None)
    # R5: every NORMAL decision must rest on a clean latest report
    latest_clean, j, bad = {}, 0, 0
    for t, s, _, _ in dec:
        while j < len(diag) and diag[j]['wall'] <= t:
            latest_clean['v'] = clean(diag[j])
            j += 1
        if s == ss.NORMAL and not latest_clean.get('v', False):
            bad += 1
    to_normal = [x for x in sup.transitions if x.new == ss.NORMAL]
    rep = {'source': source_identity(), 'config': vars(ss.SupervisorConfig()), 'arrays': len(diag),
           'R1_first_normal_after_first_clean_s': first_normal - first_clean,
           'R1_pass': 2.0 <= first_normal - first_clean <= 2.6,
           'R2_non_normal_before_pause': sum(1 for s in pre if s != ss.NORMAL), 'R2_pass': all(s == ss.NORMAL for s in pre),
           'R3_stop_after_A1_s': first_stop[0] - A1, 'R3_reasons': first_stop[1],
           'R3_all_stop_until_resume': all(s == ss.STOP_REQUIRED for s in during),
           'R3_pass': first_stop[0] - A1 <= 0.70 and all(s == ss.STOP_REQUIRED for s in during),
           'R4_normal_after_resume_s': None if normal_after is None else normal_after - RESUMED,
           'R4_pass': normal_after is not None and 2.0 <= normal_after - RESUMED <= 4.0,
           'R5_normal_on_unclean_report': bad, 'R5_transitions_to_normal': len(to_normal),
           'R5_pass': bad == 0 and len(to_normal) == 2,
           'transitions': [[round(x.wall, 3), x.old, x.new, x.reasons] for x in sup.transitions],
           'counters': vars(sup.counters)}
    out = os.path.join(ROOT, 'results', 'task11b', 'baseline')
    os.makedirs(out, exist_ok=True)
    name = sys.argv[1] if len(sys.argv) > 1 else 'replay_t10c_p01.json'
    if os.path.exists(os.path.join(out, name)):
        sys.exit('refusing to overwrite %s' % name)
    with open(os.path.join(out, name), 'w') as f:
        json.dump(rep, f, indent=1, default=str)
    print(json.dumps({k: v for k, v in rep.items() if k not in ('source', 'config')}, indent=1, default=str))


if __name__ == '__main__':
    main()
