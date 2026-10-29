"""Task 8: seeded, rule-based selection of a fresh held-out navigation condition, run once before any Task 8
simulation (results/task8/PREREGISTRATION.md section 4). Deterministic: re-running prints the same pose pair.

Rule: draw (start, goal) poses with random.Random(8): x, y uniform in [-2.4, 2.4] rounded to 0.05 m, yaw uniform in
[-pi, pi) rounded to 0.01 rad. Accept the first draw that satisfies all of:
  - collision-footprint clearance >= 0.30 m to every pillar and >= 0.25 m to the map's occupied cells, at start and goal
    (FOOTPRINT_RECTS of nav2_checks, including the camera box)
  - straight-line distance 1.5-3.0 m; |heading change| >= pi/2
  - start >= 0.5 m from every earlier scenario start and goal >= 0.5 m from every earlier scenario goal
  - every point of the straight segment is in known map space (no unknown cells)
  python3 results/task8/select_heldout.py
"""
import math
import random
import sys

from rar_sim_bringup import nav2_checks as nc

MAP = sys.argv[1] if len(sys.argv) > 1 else 'src/rar_sim_bringup/maps/tb3_sandbox.yaml'
PREVIOUS = ('turn', 'around', 'start2', 'heldout')


def ok_pose(p, occ):
    return nc.footprint_pillar_clearance([p])[0] >= 0.30 and nc.footprint_map_clearance([p], occ)[0] >= 0.25


def main():
    m = nc.OccupancyMap(MAP)
    occ = m.occupied_points()
    rng = random.Random(8)
    starts = [nc.SCENARIOS[k]['start'] for k in PREVIOUS]
    goals = [nc.SCENARIOS[k]['goal'] for k in PREVIOUS]

    def draw():
        return (round(rng.uniform(-2.4, 2.4) / 0.05) * 0.05, round(rng.uniform(-2.4, 2.4) / 0.05) * 0.05,
                round(rng.uniform(-math.pi, math.pi), 2))
    for k in range(1, 100001):
        s, g = draw(), draw()
        d = math.hypot(g[0] - s[0], g[1] - s[1])
        if not (1.5 <= d <= 3.0 and abs(nc.angle_diff(g[2], s[2])) >= math.pi / 2):
            continue
        if min(math.hypot(s[0] - a[0], s[1] - a[1]) for a in starts) < 0.5:
            continue
        if min(math.hypot(g[0] - a[0], g[1] - a[1]) for a in goals) < 0.5:
            continue
        seg = [(s[0] + (g[0] - s[0]) * i / 50, s[1] + (g[1] - s[1]) * i / 50) for i in range(51)]
        if any(m.state[m.cell(x, y)] == 0 for x, y in seg):
            continue
        if not (ok_pose(s, occ) and ok_pose(g, occ)):
            continue
        print('draw %d: start %s goal %s distance %.3f heading change %.3f blocked_by_pillar %s' % (
            k, s, g, d, nc.angle_diff(g[2], s[2]), nc.segment_blocked_by_pillar(s, g, 0.153)))
        return
    print('no draw accepted')


if __name__ == '__main__':
    main()
