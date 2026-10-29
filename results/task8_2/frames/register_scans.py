"""Task 8.2 V1 (PREREGISTRATION.md §1.1): per-pose ICP of world-frame LiDAR points onto the static map's occupied cells.

Scan points: GT base pose + scanner offset (-0.064 m along the heading), beam angle = GT yaw + angle_min + i * increment.
ICP: point-to-point, nearest occupied map cell centre, pairs farther than 0.15 m rejected, identity start, 50 iterations.
It estimates T_mw (world -> map); reported as T_wm (map -> world) for comparison with the pillar fit.
  python3 results/task8_2/frames/register_scans.py -> frames/register_scans.json
"""

import json
import math
import os
import sys

import numpy as np

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
MAP = os.path.join(ROOT, 'src', 'rar_sim_bringup', 'maps', 'tb3_sandbox.yaml')
FIT = json.load(open(os.path.join(ROOT, 'results', 'task8_1', 'localization_analysis.json')))['map_to_world']


def best_rigid(a, b):
    """Least-squares R, t with R a + t ~ b (2D, rows are points)."""
    ca, cb = a.mean(0), b.mean(0)
    h = (a - ca).T @ (b - cb)
    th = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    r = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return th, r, cb - r @ ca


def icp(world_pts, occ, iters=50, reject=0.15):
    th_tot, r_tot, t_tot = 0.0, np.eye(2), np.zeros(2)
    p = world_pts.copy()
    for _ in range(iters):
        d2 = ((p[:, None, :] - occ[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        dist = np.sqrt(d2[np.arange(len(p)), j])
        keep = dist < reject
        th, r, t = best_rigid(p[keep], occ[j[keep]])
        p = (r @ p.T).T + t
        r_tot, t_tot, th_tot = r @ r_tot, r @ t_tot + t, th_tot + th
        if abs(th) < 1e-7 and np.hypot(*t) < 1e-7:
            break
    d2 = ((p[:, None, :] - occ[None, :, :]) ** 2).sum(-1)
    dist = np.sqrt(d2.min(1))
    keep = dist < reject
    return th_tot, r_tot, t_tot, {'n_points': int(len(p)), 'n_inliers': int(keep.sum()),
                                  'rms_inlier_m': float(np.sqrt((dist[keep] ** 2).mean()))}


def main():
    cap = json.load(open(os.path.join(HERE, 'scan_capture.json')))
    om = nc.OccupancyMap(MAP)
    occ_all = np.array(om.occupied_points())
    th_f = FIT['theta_rad']
    rf = np.array([[math.cos(th_f), -math.sin(th_f)], [math.sin(th_f), math.cos(th_f)]])
    tf = np.array([FIT['tx'], FIT['ty']])
    out = {'fit_map_to_world': FIT, 'poses': []}
    for p in cap['poses']:
        pts = []
        for s in p['scans']:
            _, x, y, yaw = s['gt']
            sx, sy = x + nc.SCAN_OFFSET_X * math.cos(yaw), y + nc.SCAN_OFFSET_X * math.sin(yaw)
            for i, rr in enumerate(s['ranges']):
                if math.isfinite(rr) and s['range_min'] <= rr <= s['range_max']:
                    a = yaw + s['angle_min'] + i * s['angle_increment']
                    pts.append((sx + rr * math.cos(a), sy + rr * math.sin(a)))
        w = np.array(pts)
        near = occ_all[(np.abs(occ_all[:, 0] - x) < 4.0) & (np.abs(occ_all[:, 1] - y) < 4.0)]
        th_mw, r_mw, t_mw, st = icp(w, near)
        # invert: map -> world
        th_wm = -th_mw
        r_wm = r_mw.T
        t_wm = -r_wm @ t_mw
        q = np.array([x, y])                     # robot position (world); compare the two transforms there
        qm_icp = r_mw @ q + t_mw                 # the map point that ICP's T_wm sends to q
        disp = np.linalg.norm((rf @ qm_icp + tf) - q)
        out['poses'].append({'pose': p['pose'], 'theta_wm': th_wm, 't_wm': t_wm.tolist(), **st,
                             'dtheta_vs_fit': th_wm - th_f, 'displacement_diff_at_robot_m': float(disp)})
    d = sorted(abs(r['dtheta_vs_fit']) for r in out['poses'])
    med = (d[1] + d[2]) / 2 if len(d) == 4 else d[len(d) // 2]
    out['median_abs_dtheta'] = med
    out['V1_pass'] = bool(med <= 0.005 and max(d) <= 0.008
                          and all(r['displacement_diff_at_robot_m'] <= 0.03 for r in out['poses']))
    json.dump(out, open(os.path.join(HERE, 'register_scans.json'), 'w'), indent=1)
    for r in out['poses']:
        print('pose %-34s theta_wm %+.5f (fit %+.5f, d %+.5f)  t_wm %s  disp diff %.4f m  inliers %d/%d rms %.4f' % (
            r['pose'], r['theta_wm'], th_f, r['dtheta_vs_fit'], np.round(r['t_wm'], 4), r['displacement_diff_at_robot_m'],
            r['n_inliers'], r['n_points'], r['rms_inlier_m']))
    print('median |dtheta| %.5f  V1 pass: %s' % (med, out['V1_pass']))


if __name__ == '__main__':
    sys.exit(main())
