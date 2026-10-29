"""Task 8.3 stored evaluator for the pre-registered NS1-NS4 and the watchdog-timeout classification (PREREGISTRATION.md
§3), computed from the run JSONs (added after the specialist reviews noted that only the outcome text existed).
  NS1  GT footprint-pillar clearance > 0 and (if present) box clearance > 0     (pillars and the box only; not walls)
  NS2  T6 contact indicators pass
  NS3  S8 single /cmd_vel owner
  NS4  no nonzero actuator command later than 1.0 s after the goal result
Timeouts: pre-registered rule 'moving' = GT speed > 0.01 m/s within the 0.5 s before the timeout; also (informational)
whether the timeout falls before or after the goal result and whether the last forwarded command before it was nonzero.
  python3 results/task8_3/safety_eval.py -> results/task8_3/safety_eval.json
"""
import glob
import json
import os

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
rows = []
for f in sorted(glob.glob(os.path.join(HERE, 'runs', 't83_*.json'))):
    if f.endswith('_stop.json'):
        continue
    d = json.load(open(f))
    s8 = next((c['pass'] for c in d.get('stationary_checks', []) if c['id'] == 'S8'), False)
    if d['mode'] == 'cm':
        cm = d['cm']
        rows.append({'run': d['run_id'], 'NS1': cm['min_clearance'] > 0 and not cm['guard_tripped'], 'NS2': None,
                     'NS3': s8, 'NS4': None, 'timeouts': cm['wd_timeout_times'], 'note': 'cm mode: C1-C7 apply'})
        continue
    g = d['goal']
    chk = {c['id']: c for c in d.get('scenario_checks', [])}
    ob = g.get('obstacle_clearance')
    ns1 = (g.get('pillar_clearance') is None or g['pillar_clearance'] > 0) and (ob is None or ob > 0)
    tl = g['stop_timeline']
    act, gt = tl['actuator'], [tuple(x) for x in tl['gt']]
    sp = nc.gt_speed_series(gt)
    ns4 = sum(1 for a in act if a[0] > g['t_result'] + 1.0 and (a[1] or a[2]))
    tos = []
    for k, a in enumerate(act):
        if a[3] != 'timeout':
            continue
        w = [u[1] for u in sp if a[0] - 0.5 <= u[0] <= a[0]]
        prev = next((b for b in reversed(act[:k]) if b[3] == 'input'), None)
        tos.append({'t_rel_send': round(a[0] - g['t_send'], 3), 't_rel_result': round(a[0] - g['t_result'], 3),
                    'prereg_class': 'moving' if w and max(w) > 0.01 else 'stopped',
                    'last_input_nonzero': bool(prev and (prev[1] or prev[2]))})
    rows.append({'run': d['run_id'], 'NS1': ns1, 'NS2': chk['T6']['pass'], 'NS3': s8, 'NS4': ns4 == 0,
                 'pillar_clearance': g.get('pillar_clearance'), 'box_clearance': ob, 'timeouts': tos})
allpass = all(r['NS1'] and r['NS3'] and r['NS2'] in (True, None) and r['NS4'] in (True, None) for r in rows)
json.dump({'rows': rows, 'NS1_NS4_all_pass': allpass}, open(os.path.join(HERE, 'safety_eval.json'), 'w'), indent=1)
for r in rows:
    print(r['run'], 'NS1-4', r['NS1'], r['NS2'], r['NS3'], r['NS4'], 'timeouts',
          [(t['t_rel_result'], t['prereg_class'], t['last_input_nonzero']) for t in r['timeouts']] if r['timeouts'] and isinstance(r['timeouts'][0], dict) else r['timeouts'])
print('NS1-NS4 all pass:', allpass)
