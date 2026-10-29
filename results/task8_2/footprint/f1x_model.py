"""Task 8.2 F1x (PREREGISTRATION.md §2): exact centre-cell model at robot_radius 0.25 / 0.27, plus per-face variants.

(a) All headings: the Task 8.1 refinement (results/task8_1/footprint_grid_refine.py, imported unchanged): worst admitted
    clearance over 2,500 grid alignments (1 mm), exact in heading and in-cell position (rear corner dominates).
(b) Per face, robot_radius 0.27: robot centre sampled on a 6 x 6 grid inside each admitted cell, heading within +-10 deg
    (1 deg steps) of facing the pillar (front) or facing away (rear), and side-on (+-90 deg +-10); 100 alignments (5 mm).
  python3 results/task8_2/footprint/f1x_model.py -> footprint/f1x_model.json
"""
import json
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'results', 'task8_1'))
from footprint_grid_analysis import inscribed, nav2_polygon  # noqa: E402
from footprint_grid_refine import worst, R_FAR, RES, PR  # noqa: E402
from rar_sim_bringup import nav2_checks as nc  # noqa: E402


def admitted(r_ins, ox, oy):
    obst = {(math.floor((PR * math.cos(a * math.pi / 3600) - ox) / RES), math.floor((PR * math.sin(a * math.pi / 3600) - oy) / RES))
            for a in range(7200)}
    oc = [(ox + (i + 0.5) * RES, oy + (j + 0.5) * RES) for i, j in obst]
    out = []
    for i in range(-14, 15):
        for j in range(-14, 15):
            cx, cy = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if min(math.hypot(cx - a, cy - b) for a, b in oc) <= r_ins:
                continue
            if math.hypot(max(abs(cx) - RES / 2, 0), max(abs(cy) - RES / 2, 0)) <= R_FAR + PR + 0.06:
                out.append((cx, cy))
    return out


def per_face(r_ins, ox, oy):
    best = {'front': float('inf'), 'rear': float('inf'), 'side': float('inf')}
    for cx, cy in admitted(r_ins, ox, oy):
        for a in range(6):
            for b in range(6):
                px, py = cx - RES / 2 + (a + 0.5) * RES / 6, cy - RES / 2 + (b + 0.5) * RES / 6
                toward = math.atan2(-py, -px)
                for face, base in (('front', 0.0), ('rear', math.pi), ('side', math.pi / 2), ('side', -math.pi / 2)):
                    for d in range(-10, 11):
                        yaw = toward + base + math.radians(d)
                        v = nc.footprint_distance((px, py, yaw), (0.0, 0.0)) - PR
                        if v < best[face]:
                            best[face] = v
    return best


def main():
    out = {'R_far': R_FAR, 'all_headings': [], 'per_face_r027': None}
    for r in (0.25, 0.27):
        r_ins = inscribed(nav2_polygon(r))
        vals = [(worst(r_ins, ox * 0.001, oy * 0.001), ox * 0.001, oy * 0.001) for ox in range(50) for oy in range(50)]
        w = min(vals)
        out['all_headings'].append({'robot_radius': r, 'nav2_inscribed': r_ins, 'worst_clearance_m': w[0],
                                    'at_grid_offset': w[1:], 'alignments_with_contact': sum(1 for v in vals if v[0] <= 0),
                                    'alignments': len(vals)})
        print('all headings r %.2f inscribed %.4f worst %+.4f at %s; contact in %d/%d alignments' % (
            r, r_ins, w[0], w[1:], out['all_headings'][-1]['alignments_with_contact'], len(vals)), flush=True)
    r_ins = inscribed(nav2_polygon(0.27))
    agg = {'front': float('inf'), 'rear': float('inf'), 'side': float('inf')}
    for ox in range(10):
        for oy in range(10):
            b = per_face(r_ins, ox * 0.005, oy * 0.005)
            for k in agg:
                agg[k] = min(agg[k], b[k])
    out['per_face_r027'] = agg
    out['F1x_pass'] = out['all_headings'][1]['worst_clearance_m'] >= 0.0
    print('per face r 0.27 (min over 100 alignments):', {k: round(v, 4) for k, v in agg.items()}, 'F1x pass', out['F1x_pass'])
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'f1x_model.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
