"""Task 8.3 offline, post hoc (after the reviews): widest-route bottleneck for the `unmapped` scenario on the static map
plus the 0.30 x 0.30 m box. Obstacle cells = occupied map cells + cells containing box-surface samples. For every free
cell, centre distance to the nearest obstacle-cell centre; the maximin (widest) 8-connected path from the start cell to
the goal cell gives the bottleneck distance, compared with the Nav2 inscribed radius at 0.25 / 0.27 / 0.30
(centre-cell admission: distance > inscribed). Variant: obstacles grown by one cell (the map shows obstacles about one
cell nearer than the world, Task 6/8.1).
  python3 results/task8_3/unmapped_bottleneck.py -> results/task8_3/unmapped_bottleneck.json
"""
import heapq
import json
import math
import os

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
m = nc.OccupancyMap(os.path.join(HERE, '..', '..', 'src', 'rar_sim_bringup', 'maps', 'tb3_sandbox.yaml'))
sc = nc.SCENARIOS['unmapped']
ob = sc['obstacles'][0]
res = m.res


def idx(x, y):
    return int(math.floor((x - m.ox) / res)), int(math.floor((y - m.oy) / res))


def centre(i, j):
    return m.ox + (i + 0.5) * res, m.oy + (j + 0.5) * res


x0, x1, y0, y1 = -3.0, -0.6, -1.4, 1.6
I0, J0 = idx(x0, y0)
I1, J1 = idx(x1, y1)
obst = set()
for i in range(I0 - 12, I1 + 13):
    for j in range(J0 - 12, J1 + 13):
        cx, cy = centre(i, j)
        if m.occupied(cx, cy):
            obst.add((i, j))
(bx, by), hx, hy = ob['centre'], ob['size'][0] / 2, ob['size'][1] / 2
for k in range(301):
    t = -hx + k * (2 * hx / 300)
    for p in ((bx + t, by - hy), (bx + t, by + hy), (bx - hx, by + t), (bx + hx, by + t)):
        obst.add(idx(*p))
out = {}
for grow in (0, 1):
    ob_g = set(obst)
    if grow:
        ob_g |= {(i + di, j + dj) for i, j in obst for di in (-1, 0, 1) for dj in (-1, 0, 1)}
    oc = [centre(*c) for c in ob_g]
    dist = {}
    for i in range(I0, I1 + 1):
        for j in range(J0, J1 + 1):
            if (i, j) in ob_g:
                continue
            cx, cy = centre(i, j)
            dist[(i, j)] = min(math.hypot(cx - a, cy - b) for a, b in oc if abs(cx - a) < 0.8 and abs(cy - b) < 0.8)
    s, gl = idx(*sc['start'][:2]), idx(*sc['goal'][:2])
    best = {s: dist[s]}
    pq = [(-dist[s], s)]
    while pq:
        nb, c = heapq.heappop(pq)
        nb = -nb
        if c == gl:
            break
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (c[0] + di, c[1] + dj)
                if n in dist:
                    v = min(nb, dist[n])
                    if v > best.get(n, -1):
                        best[n] = v
                        heapq.heappush(pq, (-v, n))
    bott = best.get(gl)
    out['grow_%d' % grow] = {'bottleneck_centre_distance_m': bott, 'start_dist': dist[s], 'goal_dist': dist[gl],
                             'admitted_at': {str(r): bott is not None and bott > ri for r, ri in
                                             ((0.25, 0.2549), (0.27, 0.2745), (0.30, 0.3040))}}
json.dump(out, open(os.path.join(HERE, 'unmapped_bottleneck.json'), 'w'), indent=1)
print(json.dumps(out, indent=1))
