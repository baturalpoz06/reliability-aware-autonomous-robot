"""Task 8.2 sanity check of register_scans.icp (synthetic, no simulation): ray-cast the map itself from the 4 V1 poses
(map frame), move the hit points into a 'world' by a known T_wm (theta 0.0206, t (-0.0288, 0.0001)), run the same ICP.
  python3 results/task8_2/frames/icp_selftest.py -> frames/icp_selftest.json
"""
import json, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from register_scans import icp, MAP, HERE  # noqa: E402
from rar_sim_bringup import nav2_checks as nc  # noqa: E402
om = nc.OccupancyMap(MAP)
occ = np.array(om.occupied_points())
occ = occ[(np.abs(occ[:, 0]) < 4) & (np.abs(occ[:, 1]) < 4)]
TH, T = 0.0206, np.array([-0.0288, 0.0001])
R = np.array([[math.cos(TH), -math.sin(TH)], [math.sin(TH), math.cos(TH)]])
out = []
for pose in ((-2.0, -0.5, 0.0), (0.55, 0.55, -math.pi / 2), (0.2, -1.75, 0.26), (-0.55, -0.55, math.pi / 2)):
    pts = []
    for k in range(360):
        a = pose[2] + math.radians(k)
        d = om.raycast(pose[0], pose[1], a, 3.5)
        if d is not None:
            pts.append((pose[0] + d * math.cos(a), pose[1] + d * math.sin(a)))
    w = (R @ np.array(pts).T).T + T
    th_mw, r_mw, t_mw, st = icp(w, occ)
    out.append({'pose': pose, 'theta_wm_recovered': -th_mw, 'true': TH, **st})
    print(pose, 'recovered theta_wm %+.5f (true %+.5f)' % (-th_mw, TH), st)
json.dump(out, open(os.path.join(HERE, 'icp_selftest.json'), 'w'), indent=1)
