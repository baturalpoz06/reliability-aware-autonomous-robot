"""Task 8.3 G4 physics contact controls (PREREGISTRATION.md §2): front, rear and rotate_corner at pillar (-1.1, 0)
(the Task 8.2 cases, unchanged) and, new, the rear corner rotating into the flat face and into the corner of a spawned
0.30 x 0.30 x 0.50 m box (the unmapped-scenario box at (-1.85, 0.1)).

  box_face_rotate    spawn (-1.85, -0.265, pi/2), facing the box's south face (y = -0.05), centre 0.215 m from it;
                     -0.3 rad/s for 12 s; only the rear corners (0.237 m) can reach the face
  box_corner_rotate  centre 0.215 m from the box's south-west corner (-2.0, -0.05) along (-1, -1)/sqrt(2), yaw pi/4
                     (facing the corner); -0.3 rad/s for 12 s
Indicator (as Task 8.2): translation, GT speed over 0.1 s < 50 % of the command (from 0.5 s); rotation, GT centre
displacement > 0.010 m while commanded. Pass per case: the indicator fires and the model clearance at onset
(pillar: footprint_distance - 0.15; box: footprint_box_clearance) is within [-0.010, +0.010] m. The predicted onset yaw
change (model sweep, 0.001 rad steps) is reported. sim_headless, default watchdog model, no Nav2, one run per case.
  python3 results/task8_3/contact/contact_controls.py   (repository root, workspace sourced)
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
BOX = {'name': 'rar_t83_contact_box', 'centre': (-1.85, 0.1), 'size': (0.30, 0.30, 0.50)}
_cx, _cy = -2.0 - 0.215 / math.sqrt(2), -0.05 - 0.215 / math.sqrt(2)
CASES = (('front', (-1.1 + 0.15 + 0.08 + 0.073, 0.0, math.pi), (0.1, 0.0, 3.0), None, 160),
         ('rear', (-0.6735, 0.0, 0.0), (-0.1, 0.0, 3.0), None, 161),
         ('rotate_corner', (-0.75, 0.0, math.pi / 2), (0.0, -0.3, 6.0), None, 162),
         ('box_face_rotate', (-1.85, -0.265, math.pi / 2), (0.0, -0.3, 12.0), BOX, 163),
         ('box_corner_rotate', (_cx, _cy, math.pi / 4), (0.0, -0.3, 12.0), BOX, 164))


def clearance(p, box):
    if box is None:
        return nc.footprint_distance(p, PILLAR) - nc.PILLAR_RADIUS
    return nc.footprint_box_clearance([p], box)[0]


def predicted_onset(start, w, box):
    for k in range(0, 6284):
        yaw = start[2] + math.copysign(k * 0.001, w)
        if clearance((start[0], start[1], yaw), box) <= 0.0:
            return k * 0.001
    return None


def run_case(name, start, cmd, box, domain):
    import rclpy
    from rar_sim_bringup.nav2_experiment import spawn_obstacle
    env = sim_env(domain, 'rar_t83_contact_%s_%d' % (name, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'launch_contact_%s.log' % name)
    launch = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py',
              'x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2]]
    res = {'case': name, 'start': start, 'cmd': cmd, 'box': box, 'launch': launch, 'error': None,
           'source': source_identity(), 'start_model_clearance': clearance(start, box),
           'predicted_onset_rad': predicted_onset(start, cmd[1], box) if cmd[1] else None}
    sim = SimSession(launch, env, log)
    sim.start()
    try:
        rclpy.init()
        r = Recorder()
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('streams not ready')
            if box is not None:
                sp = spawn_obstacle(box)
                res['box_spawn'] = {k: sp[k] for k in ('spawn_ok', 'in_scene')}
                if not (sp['spawn_ok'] and sp['in_scene']):
                    raise RuntimeError('box spawn failed')
            r.spin_sim(1.0)
            t0, t1 = r.drive_sim(cmd[0], cmd[1], cmd[2])
            r.drive_sim(0.0, 0.0, 2.0)
            gt = [(x[0], x[1], x[2], x[3]) for x in r.gt_copy()]
            g = [x for x in gt if x[0] >= t0]
            sp_ = nc.gt_speed_series(gt, 0.1)
            if cmd[0] != 0.0:
                onset = next((u[0] for u in sp_ if t0 + 0.5 <= u[0] <= t1 and u[1] < 0.5 * abs(cmd[0])), None)
            else:
                onset = next((x[0] for x in g if x[0] <= t1 and math.hypot(x[1] - g[0][1], x[2] - g[0][2]) > 0.010), None)
            clr = [clearance(x[1:4], box) for x in g]
            i_min = min(range(len(clr)), key=lambda i: clr[i])
            on_pose = next((x for x in g if x[0] >= onset), None) if onset is not None else None
            res.update({
                't_drive': [t0, t1], 'start_clearance_gt': clr[0], 'min_clearance': clr[i_min],
                'min_clearance_at_s': g[i_min][0] - t0,
                'indicator_onset_s': (onset - t0) if onset is not None else None,
                'clearance_at_indicator_onset': clearance(on_pose[1:4], box) if on_pose else None,
                'yaw_at_indicator_onset': nc.angle_diff(on_pose[3], g[0][3]) if on_pose else None,
                'gt_disp': math.hypot(g[-1][1] - g[0][1], g[-1][2] - g[0][2]),
                'clearance_series': [[round(g[i][0] - t0, 3), round(clr[i], 4)] for i in range(0, len(g), 10)],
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
    res['G4_pass'] = bool(res['indicator_fired'] and c is not None and -0.010 <= c <= 0.010)
    return res


def main():
    if os.path.exists(OUT):
        raise SystemExit('refusing to overwrite ' + OUT)
    out = [run_case(*c) for c in CASES]
    json.dump({'cases': out}, open(OUT, 'w'), indent=2, default=str)
    for r in out:
        print(r['case'], 'err', r['error'], 'start clr %.4f' % r['start_model_clearance'],
              'min clr', r.get('min_clearance'), 'onset s', r.get('indicator_onset_s'),
              'clr at onset', r.get('clearance_at_indicator_onset'), 'yaw at onset', r.get('yaw_at_indicator_onset'),
              'predicted', r.get('predicted_onset_rad'), 'stop', r['stop_result'], 'G4', r['G4_pass'])
    return 0 if all(r['error'] is None for r in out) else 1


if __name__ == '__main__':
    sys.exit(main())
