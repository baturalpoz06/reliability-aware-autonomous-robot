"""Task 8.2 F3x physics contact controls (PREREGISTRATION.md §2): front, rear and rear-corner collision geometry
(nav2_checks.FOOTPRINT_RECTS) against Gazebo contact, with a motion-based contact indicator.

  front          spawn (-0.797, 0, pi), camera front face 0.08 m from pillar (-1.1, 0); +0.1 m/s for 3 s
  rear           spawn (-0.6735, 0, 0), rear face 0.08 m from the pillar (Task 8.1 case); -0.1 m/s for 3 s
  rotate_corner  spawn (-0.75, 0, pi/2) (Task 8.1 case); -0.3 rad/s for 6 s; predicted onset after 0.64 rad
Indicator (pre-registered): translation, GT speed over 0.1 s < 50 % of the commanded speed while commanded (from 0.5 s);
rotation, GT centre displacement from the start > 0.010 m while commanded. Pass per case: the indicator fires and the
model footprint-pillar clearance at the indicator onset is within [-0.010, +0.010] m.
sim_headless, default watchdog model, no Nav2, one run per case.
  python3 results/task8_2/contact/contact_controls.py   (repository root, workspace sourced)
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
OUT = os.path.join(HERE, 'contact_controls.json')
PILLAR = (-1.1, 0.0)
CASES = (('front', (-1.1 + 0.15 + 0.08 + 0.073, 0.0, math.pi), (0.1, 0.0, 3.0), 210),
         ('rear', (-0.6735, 0.0, 0.0), (-0.1, 0.0, 3.0), 211),
         ('rotate_corner', (-0.75, 0.0, math.pi / 2), (0.0, -0.3, 6.0), 212))


def clearance(p):
    return nc.footprint_distance(p, PILLAR) - nc.PILLAR_RADIUS


def run_case(name, start, cmd, domain):
    import rclpy
    env = sim_env(domain, 'rar_t82_contact_%s_%d' % (name, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'launch_contact_%s.log' % name)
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
            gt = [(x[0], x[1], x[2], x[3]) for x in r.gt_copy()]
            g = [x for x in gt if x[0] >= t0]
            sp = nc.gt_speed_series(gt, 0.1)
            onset = None
            if cmd[0] != 0.0:
                onset = next((u[0] for u in sp if t0 + 0.5 <= u[0] <= t1 and u[1] < 0.5 * abs(cmd[0])), None)
            else:
                g0 = g[0]
                onset = next((x[0] for x in g if x[0] <= t1 and math.hypot(x[1] - g0[1], x[2] - g0[2]) > 0.010), None)
            clr = [clearance(x[1:4]) for x in g]
            i_min = min(range(len(clr)), key=lambda i: clr[i])
            on_pose = next((x for x in g if x[0] >= onset), None) if onset is not None else None
            res.update({
                't_drive': [t0, t1], 'start_clearance': clr[0], 'min_clearance': clr[i_min],
                'min_clearance_at_s': g[i_min][0] - t0,
                'indicator_onset_s': (onset - t0) if onset is not None else None,
                'clearance_at_indicator_onset': clearance(on_pose[1:4]) if on_pose else None,
                'yaw_at_indicator_onset': nc.angle_diff(on_pose[3], g[0][3]) if on_pose else None,
                'gt_yaw_change': nc.angle_diff(g[-1][3], g[0][3]),
                'gt_disp': math.hypot(g[-1][1] - g[0][1], g[-1][2] - g[0][2]),
                'clearance_series': [[round(g[i][0] - t0, 3), round(clr[i], 4)] for i in range(0, len(g), 10)],
                'speed_series': [[round(u[0] - t0, 3), round(u[1], 4)] for u in sp if u[0] >= t0][::5],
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
    c = res.get('clearance_at_indicator_onset')
    res['indicator_fired'] = res.get('indicator_onset_s') is not None
    res['F3x_pass'] = bool(res['indicator_fired'] and c is not None and -0.010 <= c <= 0.010)
    return res


def main():
    if os.path.exists(OUT):
        raise SystemExit('refusing to overwrite ' + OUT)
    out = [run_case(*c) for c in CASES]
    json.dump({'cases': out}, open(OUT, 'w'), indent=2, default=str)
    for r in out:
        print(r['case'], 'err', r['error'], 'start clr %.4f' % r.get('start_clearance', float('nan')),
              'min clr %.4f' % r.get('min_clearance', float('nan')), 'onset', r.get('indicator_onset_s'),
              'clr at onset', r.get('clearance_at_indicator_onset'), 'yaw at onset', r.get('yaw_at_indicator_onset'),
              'stop', r['stop_result'], 'F3x pass', r['F3x_pass'])
    return 0 if all(r['error'] is None for r in out) else 1


if __name__ == '__main__':
    sys.exit(main())
