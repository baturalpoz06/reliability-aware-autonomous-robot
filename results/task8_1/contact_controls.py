"""Task 8.1 F2 physics contact controls (results/task8_1/PREREGISTRATION.md §4 and Amendment 1): validate the rear face
and the rear corner of the collision footprint (nav2_checks.FOOTPRINT_RECTS) against Gazebo contact.

  rear           spawn (-0.6735, 0, 0), rear face 0.08 m from pillar (-1.1, 0); -0.1 m/s on /cmd_vel for 3 s
  rotate_corner  spawn (-0.75, 0, pi/2), side faces 0.047 m clear; -0.3 rad/s (clockwise) for 6 s: the rear corner's
                 sweep reaches the pillar after a predicted 0.64 rad and would overlap it by up to 0.037 m
Pre-stated: physical contact occurs, the GT footprint clearance reaches <= 0.005 m, and the GT - odometry drift growth
exceeds 0.05 m or 0.05 rad (contact indicator). sim_headless, default watchdog model, no Nav2. One run per case.
Run from the repository root after `source install/setup.bash`: python3 results/task8_1/contact_controls.py
"""

import json
import math
import os
import sys
import time

from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup.provenance import source_identity
from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'contact')
CASES = (('rear', (-0.6735, 0.0, 0.0), (-0.1, 0.0, 3.0), 220),
         ('rotate_corner', (-0.75, 0.0, math.pi / 2), (0.0, -0.3, 6.0), 221))


def run_case(name, start, cmd, domain):
    import rclpy
    env = sim_env(domain, 'rar_t81_contact_%s_%d' % (name, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(OUT, 'launch_contact_%s.log' % name)
    launch = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py',
              'x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2]]
    sim = SimSession(launch, env, log)
    sim.start()
    res = {'case': name, 'start': start, 'cmd': cmd, 'launch': launch, 'error': None, 'source': source_identity()}
    try:
        rclpy.init()
        r = Recorder()
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('streams not ready')
            r.spin_sim(1.0)
            t0, t1 = r.drive_sim(cmd[0], cmd[1], cmd[2])
            r.drive_sim(0.0, 0.0, 2.0)
            gt = r.gt_copy()
            g = [x for x in gt if x[0] >= t0]
            poses = [(x[1], x[2], x[3]) for x in g]
            clr = [nc.footprint_distance(p, (-1.1, 0.0)) - nc.PILLAR_RADIUS for p in poses]
            odom = [(o[0], o[1], o[2], o[3]) for o in r.odom]
            i_min = min(range(len(clr)), key=lambda i: clr[i])
            res.update({
                't_drive': [t0, t1], 'start_clearance': clr[0], 'min_clearance': clr[i_min],
                'min_clearance_at': [g[i_min][0] - t0] + list(poses[i_min]),
                'gt_yaw_change': nc.angle_diff(poses[-1][2], poses[0][2]),
                'gt_disp': math.hypot(poses[-1][0] - poses[0][0], poses[-1][1] - poses[0][1]),
                'odom_drift': nc.odom_vs_gt_drift([(x[0], x[1], x[2], x[3]) for x in gt], odom, start, t0, r.clock),
                'clearance_series': [[round(g[i][0] - t0, 3), round(clr[i], 4)] for i in range(0, len(g), 25)],
            })
        finally:
            r.release_cmd()
            r.destroy()
            rclpy.shutdown()
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    res['stop_result'] = sim.stop()
    time.sleep(0.5)
    res['leftover_processes'] = leftover_sim_processes()
    dr = res.get('odom_drift')
    res['contact_indicated'] = bool(dr is not None and (dr[0] > nc.T7['odom_drift_pos'] or dr[1] > nc.T7['odom_drift_yaw']))
    res['geometry_validated'] = bool(res.get('min_clearance') is not None and res['min_clearance'] <= 0.005
                                     and res['contact_indicated'])
    return res


def main():
    if os.path.exists(os.path.join(OUT, 'contact_controls.json')):
        raise SystemExit('refusing to overwrite results/task8_1/contact')
    os.makedirs(OUT, exist_ok=True)
    out = [run_case(*c) for c in CASES]
    json.dump({'cases': out}, open(os.path.join(OUT, 'contact_controls.json'), 'w'), indent=2, default=str)
    for r in out:
        print(r['case'], 'err', r['error'], 'start clr %.4f' % r.get('start_clearance', float('nan')),
              'min clr %.4f' % r.get('min_clearance', float('nan')), 'at', r.get('min_clearance_at'),
              'drift', r.get('odom_drift'), 'yaw change', r.get('gt_yaw_change'), 'disp', r.get('gt_disp'),
              'stop', r['stop_result'], 'validated', r['geometry_validated'])
    return 0 if all(r['error'] is None for r in out) else 1


if __name__ == '__main__':
    sys.exit(main())
