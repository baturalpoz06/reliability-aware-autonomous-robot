# Publication-safe copy of results/task8_2/m2_live_check.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 fc9923fa0f6a2710882c892860bcc5825a94cac90a29e55fc4e68c3b688e3a61, kept in the local evidence archive.
"""Task 8.2 §1.4 live M2 check (pre-registered, computed offline after the runs from the stored GT series):
for every new run, |GT interpolated at the AMCL stamp - GT sample held at or before it| (position) <= v_max x 0.020 s.
Also lists amcl_updates_during_goal (a T9 that compares an un-updated prior is vacuous; Nav2 lifecycle review F2).
  python3 results/task8_2/m2_live_check.py -> results/task8_2/m2_live_check.json
"""
import glob
import json
import math
import os

from rar_sim_bringup.motion_stats import interpolate_pose

HERE = os.path.dirname(os.path.abspath(__file__))
rows = []
for f in sorted(glob.glob(os.path.join(HERE, '*', 't82_*.json'))):
    if f.endswith('_stop.json'):
        continue
    d = json.load(open(f))
    g = d.get('goal') or {}
    lm, tl = g.get('loc_m2'), g.get('stop_timeline')
    if not lm or not tl or not lm['amcl'].get('stamp'):
        continue
    gt = [tuple(x) for x in tl['gt']]
    st = lm['amcl']['stamp']
    prior = [x for x in gt if x[0] <= st]
    ip = interpolate_pose(gt, st, 0.040)
    if not prior or ip is None:
        rows.append({'run': d['run_id'], 'evaluable': False})
        continue
    diff = math.hypot(ip[0][0] - prior[-1][1], ip[0][1] - prior[-1][2])
    rows.append({'run': os.path.relpath(f, HERE), 'evaluable': True, 'm2_minus_held_m': diff, 'limit': 0.15 * 0.020,
                 'pass': diff <= 0.15 * 0.020, 'amcl_updates_during_goal': g.get('amcl_updates_during_goal')})
json.dump(rows, open(os.path.join(HERE, 'm2_live_check.json'), 'w'), indent=1)
for r in rows:
    print(r)
