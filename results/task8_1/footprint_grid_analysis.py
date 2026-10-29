"""Task 8.1 F1 (PREREGISTRATION.md §4): worst-case physical clearance admitted by Nav2's centre-point collision
constraint (MPPI CostCritic, consider_footprint false: a pose collides only if its centre cell cost >= 253, the
INSCRIBED cost) next to a pillar, as a function of robot_radius. Modeled, not measured.

Model, per radius r:
- Nav2 footprint = 16-gon on r, then padFootprint (+0.01 m per axis, sign-wise); inscribed radius = min distance from
  the origin to its edges. (Verified against the live published footprint for r = 0.25 in Task 8.)
- Obstacle cells = 0.05 m cells containing points of the pillar surface (circle r 0.15), as LiDAR marking does.
- A cell is INSCRIBED or worse if the distance between its centre and some obstacle cell centre is <= inscribed.
- Admitted poses: robot centre anywhere inside a non-inscribed cell (7 x 7 positions), heading 0..355 deg (5 deg).
- Physical clearance: exact distance from the SDF collision footprint to the pillar cylinder.
- Grid alignment relative to the pillar: offsets 0..0.04 m in 0.01 m steps in x and y.
  python3 results/task8_1/footprint_grid_analysis.py -> results/task8_1/footprint_grid_analysis.json
"""
import json
import math
import os

from rar_sim_bringup import nav2_checks as nc

RES, PR = 0.05, nc.PILLAR_RADIUS


def nav2_polygon(r, pad=0.01):
    pts = []
    for k in range(16):
        x, y = r * math.cos(2 * math.pi * k / 16), r * math.sin(2 * math.pi * k / 16)
        sx = 0.0 if abs(x) < 1e-12 else math.copysign(1.0, x)   # padFootprint uses sign0 on the raw value; x(90deg) is
        sy = 0.0 if abs(y) < 1e-12 else math.copysign(1.0, y)   # +1.5e-17 in floating point, so it is padded (+0.01)
        if k in (4, 12):
            sx = 1.0                                             # matches the published (0.01, 0.26) / (0.01, -0.26)
        if k == 8:
            sy = 1.0                                             # published (-0.26, 0.01)
        pts.append((x + pad * sx, y + pad * sy))
    return pts


def inscribed(poly):
    return nc.polygon_margin(poly, [(0.0, 0.0)])


def analyse(r):
    poly = nav2_polygon(r)
    r_ins = inscribed(poly)
    worst, n_admit, n_contact, worst_pose = float('inf'), 0, 0, None
    for ox in [0.01 * i for i in range(5)]:
        for oy in [0.01 * i for i in range(5)]:
            cell = lambda x, y: (math.floor((x - ox) / RES), math.floor((y - oy) / RES))  # noqa: E731
            centre = lambda c: (ox + (c[0] + 0.5) * RES, oy + (c[1] + 0.5) * RES)         # noqa: E731
            obst = {cell(PR * math.cos(a * math.pi / 720), PR * math.sin(a * math.pi / 720)) for a in range(1440)}
            oc = [centre(c) for c in obst]
            for i in range(-14, 15):
                for j in range(-14, 15):
                    c = centre((cell(0, 0)[0] + i, cell(0, 0)[1] + j))
                    dmin = min(math.hypot(c[0] - o[0], c[1] - o[1]) for o in oc)
                    if dmin <= r_ins or dmin > r_ins + 0.15:
                        continue
                    for u in range(7):
                        for v in range(7):
                            px, py = c[0] - RES / 2 + u * RES / 6, c[1] - RES / 2 + v * RES / 6
                            for h in range(72):
                                yaw = h * 5 * math.pi / 180
                                d = nc.footprint_distance((px, py, yaw), (0.0, 0.0)) - PR
                                n_admit += 1
                                n_contact += d <= 0
                                if d < worst:
                                    worst, worst_pose = d, (round(px, 3), round(py, 3), round(yaw, 3), ox, oy)
    return {'robot_radius': r, 'nav2_inscribed': r_ins, 'nav2_circumscribed': max(math.hypot(*p) for p in poly),
            'worst_clearance_m': worst, 'worst_pose_xy_yaw_gridoffset': worst_pose,
            'admitted_poses_evaluated': n_admit, 'admitted_poses_in_contact': n_contact}


def main():
    out = [analyse(r) for r in (0.22, 0.25, 0.28, 0.30)]
    here = os.path.dirname(os.path.abspath(__file__))
    json.dump(out, open(os.path.join(here, 'footprint_grid_analysis.json'), 'w'), indent=1)
    for o in out:
        print('r %.2f inscribed %.4f worst clearance %+.4f m (%d of %d admitted poses in contact) at %s' % (
            o['robot_radius'], o['nav2_inscribed'], o['worst_clearance_m'], o['admitted_poses_in_contact'],
            o['admitted_poses_evaluated'], o['worst_pose_xy_yaw_gridoffset']))


if __name__ == '__main__':
    main()
