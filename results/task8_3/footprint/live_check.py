"""Task 8.3 K2/K3 and G3 (PREREGISTRATION.md §1-2): runtime readback of the loaded Nav2 parameters, the published
footprints, and the admitted cells of the live local costmap versus the physical footprint, at robot_radius 0.30.

Nav2 headless with the package params at 4 spawn poses: 3 near pillars (as Task 8.2) and 1 facing a spawned
0.30 x 0.30 x 0.50 m box (spawned after Nav2 is active). The robot is never commanded. After both lifecycle managers are
active (+ box spawn) and 6 s of sim time: parameters via rclpy's parameter client, the published footprints, the
collision monitor's subscriptions, /local_costmap/costmap, odom and GT.
Run from the repository root (workspace sourced): python3 results/task8_3/footprint/live_check.py -> live_check.json
`analyse` is shared with live_check_analysis.py (pure; also applied to the Task 8.2 C25 data as the control).
"""

import json
import math
import os
import sys
import time

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'live_check.json')
POSES = ((-0.55, -0.55, 0.35), (-0.53, 0.57, 1.2), (0.57, -0.53, 0.0), (-1.85, -0.45, math.pi / 2))
BOX = {'name': 'rar_t83_box', 'centre': (-1.85, 0.1), 'size': (0.30, 0.30, 0.50)}
R_FAR = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))
PARAMS = {
    '/local_costmap/local_costmap': ['robot_radius', 'footprint_padding', 'inflation_layer.inflation_radius',
                                     'inflation_layer.cost_scaling_factor', 'resolution'],
    '/global_costmap/global_costmap': ['robot_radius', 'footprint_padding', 'inflation_layer.inflation_radius',
                                       'inflation_layer.cost_scaling_factor', 'resolution'],
    '/controller_server': ['FollowPath.CostCritic.consider_footprint', 'FollowPath.CostCritic.near_collision_cost',
                           'FollowPath.primary_controller', 'FollowPath.simulate_ahead_time'],
    '/velocity_smoother': ['max_velocity', 'min_velocity', 'max_accel', 'max_decel', 'velocity_timeout'],
    '/collision_monitor': ['polygons', 'FootprintApproach.footprint_topic', 'FootprintApproach.action_type',
                           'FootprintApproach.time_before_collision', 'observation_sources'],
}


def obstacle_surfaces():
    """{name: [(point, outward normal)]} in world: 9 pillars (0.5 deg samples) and the box faces (2 mm, corners
    excluded)."""
    out = {}
    for c in nc.PILLARS:
        out['pillar %s' % (c,)] = [((c[0] + nc.PILLAR_RADIUS * math.cos(a), c[1] + nc.PILLAR_RADIUS * math.sin(a)),
                                    (math.cos(a), math.sin(a))) for a in (k * math.pi / 360 for k in range(720))]
    (cx, cy), hx, hy = BOX['centre'], BOX['size'][0] / 2, BOX['size'][1] / 2
    pts = []
    for k in range(1, 150):
        t = -hx + k * 0.002
        pts += [((cx + t, cy - hy), (0.0, -1.0)), ((cx + t, cy + hy), (0.0, 1.0)),
                ((cx - hx, cy + t), (-1.0, 0.0)), ((cx + hx, cy + t), (1.0, 0.0))]
    out['box'] = pts
    return out


def analyse(cm, odom_pose, gt_pose, surfaces, margin_deg=10.0, completeness=0.90):
    """G3 for one captured costmap. Returns per obstacle: observed flag, marking completeness, evaluated cells and
    the worst admitted clearance (distance(cell square, surface) - R_far) over evaluated cells."""
    ox, oy, oyaw = odom_pose
    gx, gy, gyaw = gt_pose
    yaw = gyaw - oyaw
    c, s = math.cos(yaw), math.sin(yaw)
    tx, ty = gx - (c * ox - s * oy), gy - (s * ox + c * oy)
    sx, sy = gx + nc.SCAN_OFFSET_X * math.cos(gyaw), gy + nc.SCAN_OFFSET_X * math.sin(gyaw)
    w, h, res = cm['width'], cm['height'], cm['resolution']
    x0, y0 = cm['origin']
    cos_m = math.cos(math.radians(90.0 - margin_deg))

    def to_odom(p):
        dx, dy = p[0] - tx, p[1] - ty
        return c * dx + s * dy, -s * dx + c * dy

    def lethal(po):
        i, j = int(math.floor((po[0] - x0) / res)), int(math.floor((po[1] - y0) / res))
        return 0 <= i < w and 0 <= j < h and cm['data'][j * w + i] == 100
    out = []
    for name, samples in surfaces.items():
        vis, pts = [], []
        for p, n in samples:
            vx, vy = sx - p[0], sy - p[1]
            d = math.hypot(vx, vy)
            v = (n[0] * vx + n[1] * vy) / d > cos_m          # visible, at least `margin_deg` away from grazing
            po = to_odom(p)
            pts.append((po, v))
            if v:
                vis.append(po)
        if not vis:
            continue
        frac = sum(1 for po in vis if lethal(po)) / len(vis)
        cen = (sum(p[0][0] for p in pts) / len(pts), sum(p[0][1] for p in pts) / len(pts))
        best, n_eval, n_adm = None, 0, 0
        for j in range(h):
            for i in range(w):
                v = cm['data'][j * w + i]
                if not 0 <= v <= 98:
                    continue
                ccx, ccy = x0 + (i + 0.5) * res, y0 + (j + 0.5) * res
                if math.hypot(ccx - cen[0], ccy - cen[1]) > 0.95:
                    continue
                n_adm += 1
                dmin, reach_ok = float('inf'), True
                for po, pv in pts:
                    d = math.hypot(max(abs(po[0] - ccx) - res / 2, 0.0), max(abs(po[1] - ccy) - res / 2, 0.0))
                    dmin = min(dmin, d)
                    if d <= R_FAR and not pv:
                        reach_ok = False
                if not reach_ok:
                    continue
                n_eval += 1
                wc = dmin - R_FAR
                if best is None or wc < best[0]:
                    best = (wc, round(ccx, 3), round(ccy, 3), v)
        out.append({'obstacle': name, 'visible_samples': len(vis), 'marking_completeness': frac,
                    'observed': frac >= completeness, 'cells_admitted_near': n_adm, 'cells_evaluated': n_eval,
                    'worst_clearance': best[0] if best else None, 'worst_cell_odom': best[1:3] if best else None,
                    'worst_cell_value': best[3] if best else None})
    return out


def capture(i, pose, domain):
    import rclpy
    from geometry_msgs.msg import PolygonStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rar_sim_bringup.nav2_experiment import spawn_obstacle
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    env = sim_env(domain, 'rar_t83_live_%d_%d' % (i, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'launch_live_check_%d.log' % i)
    launch = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py',
              'x_pose:=%r' % pose[0], 'y_pose:=%r' % pose[1], 'yaw:=%r' % pose[2]]
    sim = SimSession(launch, env, log)
    sim.start()
    res = {'pose': pose, 'launch': launch, 'error': None, 'source': source_identity()}
    try:
        rclpy.init()
        r = Recorder()
        got = {}
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        r.node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: got.__setitem__('cm', m), q)
        for k in ('local', 'global'):
            r.node.create_subscription(PolygonStamped, '/%s_costmap/published_footprint' % k,
                                       lambda m, k=k: got.__setitem__('fp_' + k, m), q)
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('streams not ready')
            deadline = time.monotonic() + 90.0
            while time.monotonic() < deadline:
                r.spin(1.0)
                if open(log, errors='replace').read().count('Managed nodes are active') >= 2:
                    break
            res['nav2_active'] = open(log, errors='replace').read().count('Managed nodes are active') >= 2
            if i == 3:
                res['box_spawn'] = {k: v for k, v in spawn_obstacle(BOX).items() if k in ('spawn_ok', 'in_scene')}
            r.spin_sim(6.0)
            # K2: parameter readback
            rb = {}
            for node, names in PARAMS.items():
                cli = AsyncParameterClient(r.node, node)
                if not cli.wait_for_services(timeout_sec=10.0):
                    rb[node] = 'service unavailable'
                    continue
                fut = cli.get_parameters(names)
                rclpy.spin_until_future_complete(r.node, fut, timeout_sec=10.0)
                vals = fut.result().values if fut.done() and fut.result() else []
                from rclpy.parameter import parameter_value_to_python
                rb[node] = {n: parameter_value_to_python(v) for n, v in zip(names, vals)}
            res['readback'] = rb
            got.pop('cm', None)
            guard = time.monotonic() + 10.0
            while 'cm' not in got and time.monotonic() < guard:
                r.spin(0.1)
            m = got['cm']
            g, o = r.gt_copy()[-1], r.odom[-1]
            cm = {'frame': m.header.frame_id, 'width': m.info.width, 'height': m.info.height,
                  'resolution': m.info.resolution, 'origin': [m.info.origin.position.x, m.info.origin.position.y],
                  'data': list(m.data)}
            res.update({'costmap': cm, 'gt': list(g[:4]), 'odom': list(o[:4]),
                        'cm_subscriptions': {t: sorted(x.node_name for x in r.node.get_subscriptions_info_by_topic(t))
                                             for t in ('/local_costmap/published_footprint', '/scan')}})
            import rclpy.time
            for k in ('local', 'global'):
                fp = got.get('fp_' + k)
                if fp is None:
                    continue
                poly = [(p.x, p.y) for p in fp.polygon.points]
                if k == 'local':
                    ref = (o[1], o[2], o[3])
                else:
                    tr = r.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
                    from rar_sim_bringup.motion_stats import yaw_from_quaternion
                    ref = (tr.translation.x, tr.translation.y, yaw_from_quaternion(
                        tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w))
                res['footprint_' + k] = dict(nc.footprint_coverage(nc.footprint_in_robot_frame(poly, ref)),
                                             frame=fp.header.frame_id)
            res['g3'] = analyse(cm, (o[1], o[2], o[3]), (g[1], g[2], g[3]), obstacle_surfaces())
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
    runs = []
    for i, p in enumerate(POSES):
        runs.append(capture(i, p, 150 + i))
        rr = runs[-1]
        print('pose', p, 'err', rr['error'], 'stop', rr['stop_result'], flush=True)
        print('  readback', json.dumps(rr.get('readback')), flush=True)
        print('  fp local', rr.get('footprint_local'), '\n  fp global', rr.get('footprint_global'), flush=True)
        print('  subs', rr.get('cm_subscriptions'), 'box', rr.get('box_spawn'), flush=True)
        for g in rr.get('g3', []):
            print('   %-22s compl %.2f observed %s eval %3d worst %s' % (
                g['obstacle'], g['marking_completeness'], g['observed'], g['cells_evaluated'], g['worst_clearance']),
                flush=True)
    json.dump({'runs': runs}, open(OUT, 'w'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
