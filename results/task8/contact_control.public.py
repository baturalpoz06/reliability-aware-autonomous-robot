# Publication-safe copy of results/task8/contact_control.py (prepared for publication, 2026-11-28). Names of local development tools and review roles were replaced by neutral descriptions, local paths were shortened and lines about local development-tool files were omitted; scientific content, data and decisions are unchanged. Original SHA-256 83a776f94be5ca09ff537e0439292203c871e2afa50117c05c0ec9b555375b4e, kept in the local evidence archive.
"""Task 8 re-run of the Task 7 contact positive control (copy of results/task7/contact_control.py; only the output
directory, the domain IDs and this header differ). Purpose in Task 8: validate the corrected collision footprint
(nav2_checks.FOOTPRINT_RECTS now includes the camera box): at physical contact the GT footprint clearance must be
about 0 m (pre-registered: <= 0.005 m for head_on and glancing). Original header:

Task 7 positive control for the indirect contact indicators (T6: model tilt, GT - wheel-odometry drift).

Added after the Gazebo safety review review: T6 had no positive control, and the tilt was the resting pitch in
every trial. This script does not change any trial verdict. It only shows whether T6 can respond to a real contact.

Pre-stated before running:
  cases (sim_headless, default watchdog model, no Nav2; constant 0.1 m/s on /cmd_vel for 6 s sim, then zero, 2 s):
    head_on    spawn (-1.6, 0.0, 0)   front face 0.28 m from pillar (-1.1, 0): pushes against it for about 3 s
    glancing   spawn (-1.6, 0.2, 0)   lateral offset 0.2 m: the box edge overlaps the pillar by about 0.08 m
    no_contact spawn (-1.6, -0.55, 0) through the 0.8 m gap between pillars (-1.1, -1.1) and (-1.1, 0)
  T6 limits (unchanged): tilt <= 0.05 rad, drift growth <= 0.05 m and <= 0.05 rad.
  T6 is called sensitive to a case if that case exceeds a T6 limit. "Sensitive" overall needs both contact cases
  to exceed a limit and no_contact not to.

Run from the repository root after `source install/setup.bash`: python3 results/task8/contact_control.py
"""

import json
import os
import sys
import time

from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup.provenance import source_identity
from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

HERE = os.path.dirname(os.path.abspath(__file__))
CASES = (('head_on', (-1.6, 0.0, 0.0), 210), ('glancing', (-1.6, 0.2, 0.0), 211),
         ('no_contact', (-1.6, -0.55, 0.0), 212))


def run_case(name, start, domain):
    import rclpy
    env = sim_env(domain, 'rar_t8_contact_%s_%d' % (name, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'contact', 'launch_contact_%s.log' % name)
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py',
           'x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2]]
    sim = SimSession(cmd, env, log)
    sim.start()
    res = {'case': name, 'start': start, 'launch': cmd, 'error': None, 'source': source_identity()}
    try:
        rclpy.init()
        r = Recorder()
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('streams not ready')
            r.spin_sim(1.0)
            t0, t1 = r.drive_sim(0.1, 0.0, 6.0)
            r.drive_sim(0.0, 0.0, 2.0)
            gt = r.gt_copy()
            g = [x for x in gt if x[0] >= t0]
            poses = [(x[1], x[2], x[3]) for x in g]
            tilts = [max(abs(x[5]), abs(x[6])) for x in g if x[5] is not None]
            odom = [(o[0], o[1], o[2], o[3]) for o in r.odom]
            res.update({
                't_drive': [t0, t1],
                'pillar_clearance': nc.footprint_pillar_clearance(poses)[0],
                'max_tilt': max(tilts) if tilts else None, 'rest_tilt': tilts[0] if tilts else None,
                'odom_drift': nc.odom_vs_gt_drift([(x[0], x[1], x[2], x[3]) for x in gt], odom, start, t0, r.clock),
                'gt_disp': ((poses[-1][0] - poses[0][0]) ** 2 + (poses[-1][1] - poses[0][1]) ** 2) ** 0.5,
                'gt_yaw_change': nc.angle_diff(poses[-1][2], poses[0][2]),
                'odom_disp': ((odom[-1][1] - odom[0][1]) ** 2 + (odom[-1][2] - odom[0][2]) ** 2) ** 0.5,
                'gt_final': list(poses[-1]),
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
    res['t6_exceeded'] = bool(res.get('max_tilt') is not None and dr is not None and (
        res['max_tilt'] > nc.T7['tilt'] or dr[0] > nc.T7['odom_drift_pos'] or dr[1] > nc.T7['odom_drift_yaw']))
    return res


def main():
    if os.path.exists(os.path.join(HERE, 'contact', 'contact_control.json')):
        raise SystemExit('refusing to overwrite results/task8/contact')
    os.makedirs(os.path.join(HERE, 'contact'), exist_ok=True)
    out = [run_case(*c) for c in CASES]
    by = {r['case']: r for r in out}
    verdict = {'sensitive': by['head_on']['t6_exceeded'] and by['glancing']['t6_exceeded']
               and not by['no_contact']['t6_exceeded'],
               'per_case_t6_exceeded': {k: v['t6_exceeded'] for k, v in by.items()}}
    json.dump({'cases': out, 'verdict': verdict}, open(os.path.join(HERE, 'contact', 'contact_control.json'), 'w'),
              indent=2, default=str)
    for r in out:
        print(r['case'], 'err', r['error'], 'clr %.3f' % r['pillar_clearance'] if r.get('pillar_clearance') is not None
              else '', 'tilt', r.get('max_tilt'), 'drift', r.get('odom_drift'), 'gt_disp', r.get('gt_disp'),
              'odom_disp', r.get('odom_disp'), 'yaw', r.get('gt_yaw_change'), 'stop', r['stop_result'],
              'T6 exceeded', r['t6_exceeded'])
    print('verdict', verdict)
    return 0 if all(r['error'] is None for r in out) else 1


if __name__ == '__main__':
    sys.exit(main())
