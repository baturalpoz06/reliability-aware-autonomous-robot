# Publication-safe copy of results/task8_3/footprint/g3_reach_marked_exploratory.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 cfc9016e946a8caaa965edf951b2f4d84cc1c105482dee88f408794788c36dce, kept in the local evidence archive.
"""Task 8.3 EXPLORATORY, post hoc (Gazebo safety review M3): G3 restricted to evaluated cells whose reach set (surface
points within R_far of the cell square) contains at least one visible, *marked* surface point, i.e. cells where the
costmap could have known the obstacle. Applied to the 0.30 data (live_check.json) and to the Task 8.2 0.25 / 0.27 data.
  python3 results/task8_3/footprint/g3_reach_marked_exploratory.py -> footprint/g3_reach_marked_exploratory.json
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from live_check import R_FAR, obstacle_surfaces  # noqa: E402


def analyse2(cm, odom_pose, gt_pose, surfaces, margin_deg=10.0, completeness=0.90):
    from rar_sim_bringup import nav2_checks as nc
    ox, oy, oyaw = odom_pose
    gx, gy, gyaw = gt_pose
    yaw = gyaw - oyaw
    c, s = math.cos(yaw), math.sin(yaw)
    tx, ty = gx - (c * ox - s * oy), gy - (s * ox + c * oy)
    sx, sy = gx + nc.SCAN_OFFSET_X * math.cos(gyaw), gy + nc.SCAN_OFFSET_X * math.sin(gyaw)
    w, h, res = cm['width'], cm['height'], cm['resolution']
    x0, y0 = cm['origin']
    cos_m = math.cos(math.radians(90.0 - margin_deg))
    out = []
    for name, samples in surfaces.items():
        pts = []
        for p, n in samples:
            vx, vy = sx - p[0], sy - p[1]
            vis = (n[0] * vx + n[1] * vy) / math.hypot(vx, vy) > cos_m
            dx, dy = p[0] - tx, p[1] - ty
            po = (c * dx + s * dy, -s * dx + c * dy)
            i, j = int(math.floor((po[0] - x0) / res)), int(math.floor((po[1] - y0) / res))
            mk = 0 <= i < w and 0 <= j < h and cm['data'][j * w + i] == 100
            pts.append((po, vis, mk))
        vis_pts = [q for q in pts if q[1]]
        if not vis_pts or sum(1 for q in vis_pts if q[2]) / len(vis_pts) < completeness:
            continue
        cen = (sum(q[0][0] for q in pts) / len(pts), sum(q[0][1] for q in pts) / len(pts))
        best, n = None, 0
        for j in range(h):
            for i in range(w):
                v = cm['data'][j * w + i]
                if not 0 <= v <= 98:
                    continue
                ccx, ccy = x0 + (i + 0.5) * res, y0 + (j + 0.5) * res
                if math.hypot(ccx - cen[0], ccy - cen[1]) > 0.95:
                    continue
                reach = [(math.hypot(max(abs(po[0] - ccx) - res / 2, 0), max(abs(po[1] - ccy) - res / 2, 0)), vis, mk)
                         for po, vis, mk in pts]
                inr = [r for r in reach if r[0] <= R_FAR]
                if not inr or not all(r[1] for r in inr) or not any(r[1] and r[2] for r in inr):
                    continue
                n += 1
                wc = min(r[0] for r in reach) - R_FAR
                best = wc if best is None else min(best, wc)
        out.append((name, n, best))
    return out


res = {}
d30 = json.load(open(os.path.join(HERE, 'live_check.json')))
res['C30'] = [x for r in d30['runs'] for x in analyse2(r['costmap'], r['odom'][1:4], r['gt'][1:4], obstacle_surfaces())]
d82 = json.load(open(os.path.join(HERE, '..', '..', 'task8_2', 'footprint', 'live_costmap.json')))
surf = {k: v for k, v in obstacle_surfaces().items() if k != 'box'}
for r in d82['runs']:
    res.setdefault(r['config'], []).extend(analyse2(r['costmap'], r['odom'][1:4], r['gt'][1:4], surf))
summ = {k: {'views_with_cells': sum(1 for x in v if x[2] is not None),
            'min': min((x[2] for x in v if x[2] is not None), default=None),
            'n_negative': sum(1 for x in v if x[2] is not None and x[2] < 0)} for k, v in res.items()}
json.dump({'per_view': res, 'summary': summ}, open(os.path.join(HERE, 'g3_reach_marked_exploratory.json'), 'w'), indent=1)
print(json.dumps(summ, indent=1))
