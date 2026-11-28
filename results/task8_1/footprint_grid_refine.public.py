# Publication-safe copy of results/task8_1/footprint_grid_refine.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 a5710cac80aaa6cf292a42fbd278c197cb4b62ce8aa934b13b3800983541bd53, kept in the local evidence archive.
"""Task 8.1 F1 refinement (after the Gazebo safety review review; footprint_grid_analysis.py is kept unchanged).

Exact in heading and in-cell position: with any heading allowed, the smallest footprint-pillar clearance at robot centre p
is |p - c| - R_far - r_pillar, R_far = 0.2370 m (rear corner, farthest collision point; valid while |p - c| > R_far).
So the worst case over admitted poses = (distance from the pillar centre to the nearest point of any non-inscribed cell
square) - R_far - r_pillar. Only the grid alignment is sampled, now at 0.001 m (50 x 50 offsets). Obstacle cells as
before (cells containing pillar-surface points, arc sampled at 0.05 deg). Still a model of the centre-cell rule only.
  python3 results/task8_1/footprint_grid_refine.py -> results/task8_1/footprint_grid_refine.json
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from footprint_grid_analysis import inscribed, nav2_polygon  # noqa: E402
from rar_sim_bringup import nav2_checks as nc  # noqa: E402

RES, PR = 0.05, nc.PILLAR_RADIUS
R_FAR = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))


def worst(r_ins, ox, oy):
    obst = {(math.floor((PR * math.cos(a * math.pi / 3600) - ox) / RES), math.floor((PR * math.sin(a * math.pi / 3600) - oy) / RES))
            for a in range(7200)}
    oc = [(ox + (i + 0.5) * RES, oy + (j + 0.5) * RES) for i, j in obst]
    best = float('inf')
    for i in range(-14, 15):
        for j in range(-14, 15):
            cx, cy = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            if min(math.hypot(cx - a, cy - b) for a, b in oc) <= r_ins:
                continue
            dx = max(abs(cx) - RES / 2, 0.0)
            dy = max(abs(cy) - RES / 2, 0.0)
            best = min(best, math.hypot(dx, dy))
    return best - R_FAR - PR


def main():
    out = []
    for r in (0.25, 0.26, 0.27, 0.28, 0.30):
        r_ins = inscribed(nav2_polygon(r))
        vals = [(worst(r_ins, ox * 0.001, oy * 0.001), ox * 0.001, oy * 0.001) for ox in range(50) for oy in range(50)]
        w = min(vals)
        out.append({'robot_radius': r, 'nav2_inscribed': r_ins, 'worst_clearance_m': w[0], 'at_grid_offset': w[1:],
                    'offsets_with_contact': sum(1 for v in vals if v[0] <= 0), 'offsets': len(vals)})
        print('r %.2f inscribed %.4f worst %+.4f m at offset %s; %d of %d alignments admit contact' % (
            r, r_ins, w[0], w[1:], out[-1]['offsets_with_contact'], len(vals)))
    json.dump({'R_far': R_FAR, 'results': out}, open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                                   'footprint_grid_refine.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
