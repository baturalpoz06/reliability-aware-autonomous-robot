"""Task 8.2 F2x EXPLORATORY post-hoc analysis 2 (after live_costmap.json and live_costmap_marked_exploratory.json; NOT
pre-registered). Only discretization is tested: an admitted cell (0-98) is evaluated only if its whole potential contact
arc lies inside the contiguous marked arc of the pillar (the part of the surface the costmap has observed).
  marked arc   contiguous run of marked surface samples (0.5 deg; a sample is marked if its cell is lethal) around the
               scanner direction, bridging gaps <= 3 deg (corner-clipped cells)
  contact arc  surface points a robot centred anywhere in the cell, any heading, could touch: half-angle
               acos((D^2 + R^2 - R_far^2) / (2 D R)) at D = centre distance - half cell diagonal (conservative);
               cells with D - R >= R_far + 0.02 (cannot come within 2 cm) are always evaluated
Worst clearance as pre-registered: distance(pillar centre, cell square) - R_far - R.
  python3 results/task8_2/footprint/live_costmap_arc_exploratory.py -> footprint/live_costmap_arc_exploratory.json
"""
import json
import math
import os

from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup.motion_stats import angle_diff

HERE = os.path.dirname(os.path.abspath(__file__))
R = nc.PILLAR_RADIUS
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
    sx, sy = gx + nc.SCAN_OFFSET_X * math.cos(gyaw), gy + nc.SCAN_OFFSET_X * math.sin(gyaw)
    w, h, res = cm['width'], cm['height'], cm['resolution']
    x0, y0 = cm['origin']
    rows = []
    for pc in nc.PILLARS:
        dx, dy = pc[0] - tx, pc[1] - ty
        po = (c * dx + s * dy, -s * dx + c * dy)
        u_sc = math.atan2(sy - pc[1], sx - pc[0]) - yaw          # scanner direction from the pillar, odom frame
        mk = []
        for k in range(720):
            a = u_sc + (k - 360) * math.pi / 360                  # sample angles relative to the scanner direction
            px, py = po[0] + R * math.cos(a), po[1] + R * math.sin(a)
            i, j = int(math.floor((px - x0) / res)), int(math.floor((py - y0) / res))
            mk.append(0 <= i < w and 0 <= j < h and cm['data'][j * w + i] == 100)
        if not mk[360] and not any(mk[354:367]):
            rows.append({'pillar': pc, 'observed': False})
            continue
        lo = hi = 360
        while lo > 0 and any(mk[max(lo - 6, 0):lo]):
            lo -= 1
        while hi < 719 and any(mk[hi + 1:hi + 7]):
            hi += 1
        a_lo, a_hi = (lo - 360) * math.pi / 360, (hi - 360) * math.pi / 360
        best, n_eval = None, 0
        for j in range(h):
            for i in range(w):
                v = cm['data'][j * w + i]
                if not 0 <= v <= 98:
                    continue
                ccx, ccy = x0 + (i + 0.5) * res, y0 + (j + 0.5) * res
                dc = math.hypot(ccx - po[0], ccy - po[1])
                if dc > 0.70:
                    continue
                dmin = dc - res / math.sqrt(2)
                if dmin - R < R_FAR + 0.02:
                    cosv = (dmin ** 2 + R ** 2 - R_FAR ** 2) / (2 * dmin * R) if dmin > 0 else -1.0
                    alpha = math.acos(max(-1.0, min(1.0, cosv)))
                    th = angle_diff(math.atan2(ccy - po[1], ccx - po[0]), u_sc)
                    if not (a_lo <= th - alpha and th + alpha <= a_hi):
                        continue
                n_eval += 1
                wc = math.hypot(max(abs(ccx - po[0]) - res / 2, 0.0), max(abs(ccy - po[1]) - res / 2, 0.0)) - R_FAR - R
                if best is None or wc < best[0]:
                    best = (wc, round(dc, 4), v)
        rows.append({'pillar': pc, 'observed': True, 'marked_arc_deg': [math.degrees(a_lo), math.degrees(a_hi)],
                     'cells_evaluated': n_eval, 'worst_admitted_clearance': best[0] if best else None,
                     'at_centre_dist': best[1] if best else None, 'cell_value': best[2] if best else None})
    out['runs'].append({'config': run['config'], 'pose': run['pose'], 'pillars': rows})
    for r in rows:
        if r['observed']:
            print('%s %-24s pillar %-12s arc [%+.0f, %+.0f] eval %3d worst %+.4f at %.3f (v %s)' % (
                run['config'], run['pose'], r['pillar'], r['marked_arc_deg'][0], r['marked_arc_deg'][1],
                r['cells_evaluated'], r['worst_admitted_clearance'], r['at_centre_dist'], r['cell_value']))
for cfg in ('C25', 'C27'):
    v = [r['worst_admitted_clearance'] for run in out['runs'] if run['config'] == cfg for r in run['pillars']
         if r['observed'] and r['worst_admitted_clearance'] is not None]
    out[cfg] = {'n_observed_views': len(v), 'min': min(v), 'n_negative': sum(1 for x in v if x < 0)}
    print(cfg, out[cfg])
json.dump(out, open(os.path.join(HERE, 'live_costmap_arc_exploratory.json'), 'w'), indent=1)
