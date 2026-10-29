"""Task 8.3 G3 discrimination control (PREREGISTRATION.md §2): the G3 analysis (live_check.analyse, unchanged) applied
read-only to the stored Task 8.2 live costmaps (results/task8_2/footprint/live_costmap.json; C25 = robot_radius 0.25, C27
= 0.27). G3 is discriminating if C25 shows at least one negative worst clearance on an observed view.
  python3 results/task8_3/footprint/g3_control.py -> footprint/g3_control.json
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from live_check import analyse, obstacle_surfaces  # noqa: E402

d = json.load(open(os.path.join(HERE, '..', '..', 'task8_2', 'footprint', 'live_costmap.json')))
surf = {k: v for k, v in obstacle_surfaces().items() if k != 'box'}
out = {}
for run in d['runs']:
    g3 = analyse(run['costmap'], run['odom'][1:4], run['gt'][1:4], surf)
    obs = [g for g in g3 if g['observed'] and g['worst_clearance'] is not None]
    out.setdefault(run['config'], []).append({'pose': run['pose'], 'observed': [(g['obstacle'], g['worst_clearance'])
                                                                                for g in obs]})
summ = {}
for cfg, rs in out.items():
    v = [w for r in rs for _, w in r['observed']]
    summ[cfg] = {'n_observed_views': len(v), 'min': min(v), 'n_negative': sum(1 for x in v if x < 0)}
summ['G3_discriminating'] = summ['C25']['n_negative'] > 0
json.dump({'per_run': out, 'summary': summ}, open(os.path.join(HERE, 'g3_control.json'), 'w'), indent=1)
print(json.dumps(summ, indent=1))
