"""Task 8.3 held-out scenario draw (PREREGISTRATION.md §6), run once before any 0.30 m navigation run.
Seeded uniform draws of start and goal (x, y in [-1.9, 1.9], yaw in [-pi, pi)); the first draw that satisfies all of:
  both poses on free map cells with centre-to-occupied-cell distance >= 0.45 m (outside the 0.30 m inscribed zone with
  margin), footprint-pillar clearance >= 0.30 m; start-goal distance 2.0-3.2 m; the straight segment is blocked by a
  pillar (half-width 0.153); start and goal >= 0.5 m from every existing scenario start and goal.
  python3 results/task8_3/select_heldout.py -> prints and writes results/task8_3/heldout83.json (refuses to overwrite)
"""
import json
import math
import os
import random

from rar_sim_bringup import nav2_checks as nc

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'heldout83.json')
SEED = 83


def main():
    if os.path.exists(OUT):
        raise SystemExit('refusing to overwrite ' + OUT)
    m = nc.OccupancyMap(os.path.join(os.path.dirname(OUT), '..', '..', 'src', 'rar_sim_bringup', 'maps', 'tb3_sandbox.yaml'))
    occ = m.occupied_points()
    rng = random.Random(SEED)
    used = [p for sc in nc.SCENARIOS.values() for p in (sc['start'], sc['goal'])]

    def ok_pose(p):
        k = m.cell(p[0], p[1])
        if k is None or m.state[k] != 1:
            return False
        d = min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in occ if abs(q[0] - p[0]) < 1 and abs(q[1] - p[1]) < 1)
        return d >= 0.45 and nc.footprint_pillar_clearance([p])[0] >= 0.30 and all(
            math.hypot(p[0] - u[0], p[1] - u[1]) >= 0.5 for u in used)
    for draw in range(1, 100001):
        s = (round(rng.uniform(-1.9, 1.9), 3), round(rng.uniform(-1.9, 1.9), 3), round(rng.uniform(-math.pi, math.pi), 3))
        g = (round(rng.uniform(-1.9, 1.9), 3), round(rng.uniform(-1.9, 1.9), 3), round(rng.uniform(-math.pi, math.pi), 3))
        if not (2.0 <= math.hypot(g[0] - s[0], g[1] - s[1]) <= 3.2):
            continue
        if not nc.segment_blocked_by_pillar(s, g, 0.153):
            continue
        if ok_pose(s) and ok_pose(g):
            out = {'seed': SEED, 'draw': draw, 'start': s, 'goal': g}
            json.dump(out, open(OUT, 'w'), indent=1)
            print(out)
            return 0
    raise SystemExit('no draw found')


if __name__ == '__main__':
    raise SystemExit(main())
