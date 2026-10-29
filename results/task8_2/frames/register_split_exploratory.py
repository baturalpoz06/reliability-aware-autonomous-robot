"""Task 8.2 EXPLORATORY (after V1 failed; not pre-registered): is the map/world disagreement a non-rigid map?
Same data and ICP as register_scans.py, but (a) all 4 poses jointly, (b) only scan points within 0.35 m of a pillar centre,
(c) only points farther than 0.35 m from every pillar (walls and other obstacles).
  python3 results/task8_2/frames/register_split_exploratory.py -> frames/register_split_exploratory.json
"""
import json, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from register_scans import icp, MAP, FIT, HERE  # noqa: E402
from rar_sim_bringup import nav2_checks as nc  # noqa: E402

cap = json.load(open(os.path.join(HERE, 'scan_capture.json')))
occ = np.array(nc.OccupancyMap(MAP).occupied_points())
pts = []
for p in cap['poses']:
    for s in p['scans']:
        _, x, y, yaw = s['gt']
        sx, sy = x + nc.SCAN_OFFSET_X * math.cos(yaw), y + nc.SCAN_OFFSET_X * math.sin(yaw)
        for i, rr in enumerate(s['ranges']):
            if math.isfinite(rr) and s['range_min'] <= rr <= s['range_max']:
                a = yaw + s['angle_min'] + i * s['angle_increment']
                pts.append((sx + rr * math.cos(a), sy + rr * math.sin(a)))
w = np.array(pts)[::2]
dp = np.min([np.hypot(w[:, 0] - cx, w[:, 1] - cy) for cx, cy in nc.PILLARS], axis=0)
occ_n = occ[(np.abs(occ[:, 0]) < 4) & (np.abs(occ[:, 1]) < 4)]
odp = np.min([np.hypot(occ_n[:, 0] - cx, occ_n[:, 1] - cy) for cx, cy in nc.PILLARS], axis=0)
out = {'fit_theta': FIT['theta_rad']}
for name, sel, osel in (('joint_all', np.ones(len(w), bool), np.ones(len(occ_n), bool)),
                        ('pillars_only', dp < 0.35, odp < 0.40), ('non_pillar_only', dp >= 0.35, odp >= 0.30)):
    th_mw, r_mw, t_mw, st = icp(w[sel], occ_n[osel])
    t_wm = -r_mw.T @ t_mw
    out[name] = {'theta_wm': -th_mw, 't_wm': t_wm.tolist(), **st}
    print('%-16s theta_wm %+.5f  t_wm %s  inliers %d/%d rms %.4f' % (name, -th_mw, np.round(t_wm, 4), st['n_inliers'],
                                                                   st['n_points'], st['rms_inlier_m']))
json.dump(out, open(os.path.join(HERE, 'register_split_exploratory.json'), 'w'), indent=1)
