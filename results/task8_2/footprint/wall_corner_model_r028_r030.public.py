# Publication-safe copy of results/task8_2/footprint/wall_corner_model_r028_r030.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 27b1c0dca2a322b01ef39b716983146ee4cedf9ca229e3cbc3342e3258640beb, kept in the local evidence archive.
"""Task 8.2 follow-up (radii 0.28 and 0.30; otherwise identical to wall_corner_model.py) to the Gazebo safety review review (finding M3; post hoc, not pre-registered): the centre-cell model
for a flat wall and a 90 deg box corner instead of a pillar. Same rule as F1x: obstacle cells = cells containing surface
samples (1 mm), a cell is admitted if its centre is farther than the Nav2 inscribed radius from every obstacle-cell centre,
and the worst clearance of an admitted cell (any heading, anywhere in the cell) = distance(cell square, obstacle surface)
- R_far (exact: the footprint contains the segment from the centre to the rear corner). Wall orientations 0-45 deg (5 deg),
corner orientations 0-90 deg (15 deg), grid alignments 10 x 10 (5 mm).
  python3 results/task8_2/footprint/wall_corner_model.py -> footprint/wall_corner_model.json
"""
import json
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'results', 'task8_1'))
from footprint_grid_analysis import inscribed, nav2_polygon  # noqa: E402
from footprint_grid_refine import R_FAR, RES  # noqa: E402


def seg_pts(a, b, step=0.001):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def sq_dist(cx, cy, p):
    return math.hypot(max(abs(p[0] - cx) - RES / 2, 0.0), max(abs(p[1] - cy) - RES / 2, 0.0))


def worst(r_ins, surface, ox, oy, free_side):
    cells = {(math.floor((x - ox) / RES), math.floor((y - oy) / RES)) for x, y in surface}
    oc = [(ox + (i + 0.5) * RES, oy + (j + 0.5) * RES) for i, j in cells]
    best = float('inf')
    for i in range(-14, 15):
        for j in range(-14, 15):
            cx, cy = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if not free_side(cx, cy) or (i, j) in cells:
                continue
            if min((cx - a) ** 2 + (cy - b) ** 2 for a, b in oc) <= r_ins ** 2:
                continue
            d = min(sq_dist(cx, cy, p) for p in surface if abs(p[0] - cx) < 0.35 and abs(p[1] - cy) < 0.35) \
                if any(abs(p[0] - cx) < 0.35 and abs(p[1] - cy) < 0.35 for p in surface) else 1.0
            best = min(best, d - R_FAR)
    return best


def main():
    out = {'R_far': R_FAR, 'wall': {}, 'corner': {}}
    for r in (0.28, 0.30):
        ri = inscribed(nav2_polygon(r))
        wv, cv = [], []
        for deg in range(0, 50, 5):           # wall through the origin, direction deg, robot on the left
            th = math.radians(deg)
            u = (math.cos(th), math.sin(th))
            surf = seg_pts((-0.7 * u[0], -0.7 * u[1]), (0.7 * u[0], 0.7 * u[1]), 0.002)
            fs = lambda x, y, u=u: (u[0] * y - u[1] * x) > 0  # noqa: E731
            wv += [worst(ri, surf, ox * 0.005, oy * 0.005, fs) for ox in range(10) for oy in range(10)]
        for deg in range(0, 91, 15):          # box corner at the origin, box occupying the quadrant rotated by deg
            th = math.radians(deg)
            u, v = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
            surf = seg_pts((0, 0), (0.6 * u[0], 0.6 * u[1]), 0.002) + seg_pts((0, 0), (0.6 * v[0], 0.6 * v[1]), 0.002)
            fs = lambda x, y, u=u, v=v: not (x * u[0] + y * u[1] > 0 and x * v[0] + y * v[1] > 0)  # noqa: E731
            cv += [worst(ri, surf, ox * 0.005, oy * 0.005, fs) for ox in range(10) for oy in range(10)]
        out['wall'][str(r)] = {'inscribed': ri, 'worst': min(wv), 'n_contact': sum(1 for x in wv if x <= 0), 'n': len(wv)}
        out['corner'][str(r)] = {'inscribed': ri, 'worst': min(cv), 'n_contact': sum(1 for x in cv if x <= 0), 'n': len(cv)}
        print('r %.2f wall worst %+.4f (%d/%d contact)  box corner worst %+.4f (%d/%d contact)' % (
            r, min(wv), out['wall'][str(r)]['n_contact'], len(wv), min(cv), out['corner'][str(r)]['n_contact'], len(cv)),
            flush=True)
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'wall_corner_model_r028_r030.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
