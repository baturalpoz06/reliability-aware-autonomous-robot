"""Task 8.2 V1 (PREREGISTRATION.md §1.1): LiDAR scans with ground truth at rest, for an independent map/world registration.

sim_headless (no Nav2), default watchdog model; the robot is never commanded. Per pose: 10 scans, each stored with the
GT sample nearest its stamp (robot at rest). Output: frames/scan_capture.json (refuses to overwrite).
Run from the repository root after `source install/setup.bash`: python3 results/task8_2/frames/scan_capture.py
"""

import json
import math
import os
import sys
import time

from rar_sim_bringup.provenance import source_identity
from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'scan_capture.json')
POSES = ((-2.0, -0.5, 0.0), (0.55, 0.55, -math.pi / 2), (0.2, -1.75, 0.26), (-0.55, -0.55, math.pi / 2))


def capture(i, pose, domain):
    import rclpy
    env = sim_env(domain, 'rar_t82_scan_%d_%d' % (i, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'launch_scan_%d.log' % i)
    launch = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py',
              'x_pose:=%r' % pose[0], 'y_pose:=%r' % pose[1], 'yaw:=%r' % pose[2]]
    sim = SimSession(launch, env, log)
    sim.start()
    res = {'pose': pose, 'launch': launch, 'error': None, 'scans': []}
    try:
        rclpy.init()
        r = Recorder()
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('streams not ready')
            r.spin_sim(2.0)
            seen = set()
            guard = time.monotonic() + 30.0
            while len(res['scans']) < 10 and time.monotonic() < guard:
                r.spin(0.05)
                sc = r.scan
                st = sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9
                if st in seen:
                    continue
                seen.add(st)
                gt = r.gt_copy()
                g = min(gt, key=lambda x: abs(x[0] - st))
                res['scans'].append({'stamp': st, 'frame': sc.header.frame_id, 'gt': [g[0], g[1], g[2], g[3]],
                                     'angle_min': sc.angle_min, 'angle_increment': sc.angle_increment,
                                     'range_min': sc.range_min, 'range_max': sc.range_max,
                                     'ranges': [float(x) for x in sc.ranges]})
            gt = r.gt_copy()
            res['gt_motion_during_capture'] = math.hypot(gt[-1][1] - gt[0][1], gt[-1][2] - gt[0][2])
        finally:
            r.destroy()
            rclpy.shutdown()
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    res['stop_result'] = sim.stop()
    time.sleep(0.5)
    res['leftover_processes'] = leftover_sim_processes()
    return res


def main():
    if os.path.exists(OUT):
        raise SystemExit('refusing to overwrite ' + OUT)
    out = {'source': source_identity(), 'poses': [capture(i, p, 190 + i) for i, p in enumerate(POSES)]}
    json.dump(out, open(OUT, 'w'))
    for p in out['poses']:
        print(p['pose'], 'scans', len(p['scans']), 'err', p['error'], 'stop', p['stop_result'],
              'gt motion %.5f' % p.get('gt_motion_during_capture', float('nan')))
    return 0 if all(p['error'] is None and len(p['scans']) == 10 for p in out['poses']) else 1


if __name__ == '__main__':
    sys.exit(main())
