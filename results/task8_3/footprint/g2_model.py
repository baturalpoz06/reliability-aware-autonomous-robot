"""Task 8.3 G1/G2 (PREREGISTRATION.md §2), offline: containment and the centre-cell model at robot_radius 0.30.
G2p pillar: results/task8_1/footprint_grid_refine.worst (2,500 alignments at 1 mm). G2w/G2c wall and box corner:
results/task8_2/footprint/wall_corner_model.worst (same sweeps as Task 8.2). G2g: two pillars 1.1 m apart (0.8 m gap);
obstacle cells = cells containing pillar-surface samples; admitted = centre farther than the inscribed radius from every
obstacle-cell centre; passable if admitted cells connect x = c - 0.5 to x = c + 0.5 through the gap (4-connected BFS)
for 100 alignments (5 mm); also the admitted width (cells) in the column at the gap centre.
  python3 results/task8_3/footprint/g2_model.py -> footprint/g2_model.json
"""
import json
import math
import os
import sys
from collections import deque

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'results', 'task8_1'))
sys.path.insert(0, os.path.join(ROOT, 'results', 'task8_2', 'footprint'))
from footprint_grid_analysis import inscribed, nav2_polygon  # noqa: E402
from footprint_grid_refine import worst as pillar_worst, R_FAR, RES, PR  # noqa: E402
import wall_corner_model as wc  # noqa: E402


def gap(r_ins, ox, oy):
    cs = [(0.0, -0.55), (0.0, 0.55)]                       # pillar centres; gap centre at the origin, 0.8 m surface gap
    obst = {(math.floor((c[0] + PR * math.cos(a * math.pi / 1800) - ox) / RES),
             math.floor((c[1] + PR * math.sin(a * math.pi / 1800) - oy) / RES)) for c in cs for a in range(3600)}
    oc = [(ox + (i + 0.5) * RES, oy + (j + 0.5) * RES) for i, j in obst]
    adm = set()
    for i in range(-12, 12):
        for j in range(-8, 8):
            cx, cy = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if (i, j) not in obst and min((cx - a) ** 2 + (cy - b) ** 2 for a, b in oc) > r_ins ** 2:
                adm.add((i, j))
    start = [c for c in adm if c[0] == -11]
    seen, dq = set(start), deque(start)
    while dq:
        i, j = dq.popleft()
        for n in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if n in adm and n not in seen:
                seen.add(n)
                dq.append(n)
    i0 = math.floor((0.0 - ox) / RES)
    width = sum(1 for c in adm if c[0] == i0 and abs(oy + (c[1] + 0.5) * RES) < 0.4)
    return any(c[0] == 10 for c in seen), width


def main():
    r = 0.30
    ri = inscribed(nav2_polygon(r))
    out = {'robot_radius': r, 'inscribed': ri, 'R_far': R_FAR, 'G1_pass': R_FAR < ri, 'G1_margin': ri - R_FAR}
    pv = [pillar_worst(ri, ox * 0.001, oy * 0.001) for ox in range(50) for oy in range(50)]
    out['G2p'] = {'worst': min(pv), 'n_contact': sum(1 for v in pv if v <= 0), 'n': len(pv)}
    wv, cv = [], []
    for deg in range(0, 50, 5):
        th = math.radians(deg)
        u = (math.cos(th), math.sin(th))
        surf = wc.seg_pts((-0.7 * u[0], -0.7 * u[1]), (0.7 * u[0], 0.7 * u[1]), 0.002)
        wv += [wc.worst(ri, surf, ox * 0.005, oy * 0.005, lambda x, y, u=u: (u[0] * y - u[1] * x) > 0)
               for ox in range(10) for oy in range(10)]
    for deg in range(0, 91, 15):
        th = math.radians(deg)
        u, v = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
        surf = wc.seg_pts((0, 0), (0.6 * u[0], 0.6 * u[1]), 0.002) + wc.seg_pts((0, 0), (0.6 * v[0], 0.6 * v[1]), 0.002)
        cv += [wc.worst(ri, surf, ox * 0.005, oy * 0.005,
                        lambda x, y, u=u, v=v: not (x * u[0] + y * u[1] > 0 and x * v[0] + y * v[1] > 0))
               for ox in range(10) for oy in range(10)]
    out['G2w'] = {'worst': min(wv), 'n_contact': sum(1 for x in wv if x <= 0), 'n': len(wv)}
    out['G2c'] = {'worst': min(cv), 'n_contact': sum(1 for x in cv if x <= 0), 'n': len(cv)}
    gv = [gap(ri, ox * 0.005, oy * 0.005) for ox in range(10) for oy in range(10)]
    out['G2g'] = {'passable_alignments': sum(1 for p, _ in gv if p), 'n': len(gv),
                  'centre_column_width_cells': [min(w for _, w in gv), max(w for _, w in gv)]}
    for k in ('G2p', 'G2w', 'G2c'):
        out[k]['pass'] = out[k]['worst'] >= 0.0
    out['G2g']['pass'] = out['G2g']['passable_alignments'] == out['G2g']['n']
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'g2_model.json'), 'w'), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
