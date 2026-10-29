"""Task 8.2 F2x EXPLORATORY post-hoc analysis (written after seeing live_costmap.json; NOT pre-registered).
The pre-registered F2x mixes two effects: grid discretization and sensor coverage (pillar surface never marked from
the single viewpoint: occluded, outside the 3 x 3 m window, or grazing). This analysis isolates discretization:
the worst clearance of each admitted cell (0-98) is taken only against pillar-surface points that lie in a lethal (100)
cell, i.e. the obstacle as the costmap knows it. Pillars with no marked surface point are reported as unobserved.
Also reported: per admitted cell, the fraction of pillar surface marked.
  python3 results/task8_2/footprint/live_costmap_marked_exploratory.py -> footprint/live_costmap_marked_exploratory.json
"""
import json
import math
import os

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
R_FAR = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))
d = json.load(open(os.path.join(HERE, 'live_costmap.json')))
out = {'runs': []}
for run in d['runs']:
    cm = run['costmap']
    ox_, oy_, oyaw = run['odom'][1:4]
    gx, gy, gyaw = run['gt'][1:4]
    yaw = gyaw - oyaw
    c, s = math.cos(yaw), math.sin(yaw)
    tx, ty = gx - (c * ox_ - s * oy_), gy - (s * ox_ + c * oy_)
    w, h, res = cm['width'], cm['height'], cm['resolution']
    x0, y0 = cm['origin']
    rows = []
    for pc in nc.PILLARS:
        dx, dy = pc[0] - tx, pc[1] - ty
        po = (c * dx + s * dy, -s * dx + c * dy)                 # pillar centre in odom
        marked = []
        for k in range(720):
            a = k * math.pi / 360
            px, py = po[0] + nc.PILLAR_RADIUS * math.cos(a), po[1] + nc.PILLAR_RADIUS * math.sin(a)
            i, j = int(math.floor((px - x0) / res)), int(math.floor((py - y0) / res))
            if 0 <= i < w and 0 <= j < h and cm['data'][j * w + i] == 100:
                marked.append((px, py))
        if not marked:
            rows.append({'pillar': pc, 'observed': False})
            continue
        best = None
        for j in range(h):
            for i in range(w):
                v = cm['data'][j * w + i]
                if not 0 <= v <= 98:
                    continue
                ccx, ccy = x0 + (i + 0.5) * res, y0 + (j + 0.5) * res
                if math.hypot(ccx - po[0], ccy - po[1]) > 0.70:
                    continue
                dmin = min(math.hypot(max(abs(ccx - mx) - res / 2, 0.0), max(abs(ccy - my) - res / 2, 0.0))
                           for mx, my in marked)
                wc = dmin - R_FAR
                if best is None or wc < best[0]:
                    best = (wc, round(math.hypot(ccx - po[0], ccy - po[1]), 4), v)
        rows.append({'pillar': pc, 'observed': True, 'marked_surface_fraction': len(marked) / 720.0,
                     'worst_admitted_clearance_to_marked_surface': best[0] if best else None,
                     'at_centre_dist': best[1] if best else None, 'cell_value': best[2] if best else None})
    out['runs'].append({'config': run['config'], 'pose': run['pose'], 'pillars': rows})
    for r in rows:
        if r['observed']:
            print('%s %-24s pillar %-12s marked %.2f worst-to-marked %+.4f at %.3f (v %s)' % (
                run['config'], run['pose'], r['pillar'], r['marked_surface_fraction'],
                r['worst_admitted_clearance_to_marked_surface'], r['at_centre_dist'], r['cell_value']))
        else:
            print('%s %-24s pillar %-12s UNOBSERVED' % (run['config'], run['pose'], r['pillar']))
for cfg in ('C25', 'C27'):
    v = [r['worst_admitted_clearance_to_marked_surface'] for run in out['runs'] if run['config'] == cfg
         for r in run['pillars'] if r['observed'] and r['worst_admitted_clearance_to_marked_surface'] is not None]
    out[cfg] = {'n_observed_views': len(v), 'min': min(v), 'n_negative': sum(1 for x in v if x < 0)}
    print(cfg, out[cfg])
json.dump(out, open(os.path.join(HERE, 'live_costmap_marked_exploratory.json'), 'w'), indent=1)
