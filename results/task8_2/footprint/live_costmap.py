"""Task 8.2 F2x/F5x (PREREGISTRATION.md §2): the admitted cells of the live local costmap versus the physical footprint.

For each configuration (C25 positive control, C27 candidate) and each of 3 spawn poses, Nav2 is launched headless, the
robot stays at rest (never commanded), and after both lifecycle managers are active plus 6 s of sim time the script
captures /local_costmap/costmap (OccupancyGrid: 100 lethal, 99 inscribed, 0-98 below inscribed, -1 unknown), the local
published footprint, the collision monitor's footprint subscription, odom and GT.
Worst clearance of an admitted cell (0-98) = distance(pillar centre, cell square) - R_far (0.2370) - 0.15: the smallest
footprint-pillar clearance of a robot centred anywhere in that cell with any heading (Task 8.1 refinement). Only cells
within 0.70 m of a pillar centre and on the scanner-visible side (angle at the pillar between cell and scanner
<= acos(R/D) - 5 deg) are evaluated. The costmap is in odom; odom -> world from the GT and odom poses at capture.
  python3 results/task8_2/footprint/live_costmap.py   (repository root, workspace sourced) -> footprint/live_costmap.json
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
CFG = os.path.join(HERE, '..', 'configs')
OUT = os.path.join(HERE, 'live_costmap.json')
POSES = ((-0.55, -0.55, 0.35), (-0.53, 0.57, 1.2), (0.57, -0.53, 0.0))
R_FAR = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))


def analyse(cm, odom_pose, gt_pose):
    """Worst admitted clearance per pillar from a captured costmap dict."""
    # T_world_odom = GT * odom^-1
    ox, oy, oyaw = odom_pose
    gx, gy, gyaw = gt_pose
    yaw_wo = gyaw - oyaw
    c, s = math.cos(yaw_wo), math.sin(yaw_wo)
    tx, ty = gx - (c * ox - s * oy), gy - (s * ox + c * oy)
    sx, sy = gx + nc.SCAN_OFFSET_X * math.cos(gyaw), gy + nc.SCAN_OFFSET_X * math.sin(gyaw)
    w, h, res = cm['width'], cm['height'], cm['resolution']
    x0, y0 = cm['origin']
    out = []
    for pc in nc.PILLARS:
        # pillar centre and scanner in odom
        dxp, dyp = pc[0] - tx, pc[1] - ty
        po = (c * dxp + s * dyp, -s * dxp + c * dyp)
        d_sc = math.hypot(sx - pc[0], sy - pc[1])
        if d_sc <= nc.PILLAR_RADIUS:
            continue
        vis = math.acos(nc.PILLAR_RADIUS / d_sc) - math.radians(5.0)
        u_sc = math.atan2(sy - pc[1], sx - pc[0])
        best, n_adm, n_eval, lethal, counts = None, 0, 0, [], {}
        for j in range(h):
            for i in range(w):
                v = cm['data'][j * w + i]
                cx0, cy0 = x0 + i * res, y0 + j * res
                ccx, ccy = cx0 + res / 2, cy0 + res / 2
                dc = math.hypot(ccx - po[0], ccy - po[1])
                if dc > 0.70:
                    continue
                if v == 100 and dc < 0.30:
                    lethal.append([round(ccx - po[0], 4), round(ccy - po[1], 4)])
                # world angle of the cell as seen from the pillar centre
                wxc, wyc = tx + c * ccx - s * ccy, ty + s * ccx + c * ccy
                ang = abs(math.atan2(math.sin(math.atan2(wyc - pc[1], wxc - pc[0]) - u_sc),
                                     math.cos(math.atan2(wyc - pc[1], wxc - pc[0]) - u_sc)))
                if ang > vis:
                    continue
                n_eval += 1
                counts[v if v in (-1, 99, 100) else 'adm'] = counts.get(v if v in (-1, 99, 100) else 'adm', 0) + 1
                if not 0 <= v <= 98:
                    continue
                n_adm += 1
                ddx = max(abs(ccx - po[0]) - res / 2, 0.0)
                ddy = max(abs(ccy - po[1]) - res / 2, 0.0)
                wc = math.hypot(ddx, ddy) - R_FAR - nc.PILLAR_RADIUS
                if best is None or wc < best[0]:
                    best = (wc, round(dc, 4), v)
        if n_eval:
            out.append({'pillar': pc, 'scanner_dist': d_sc, 'cells_evaluated': n_eval, 'cells_admitted': n_adm,
                        'counts': {str(k): v for k, v in counts.items()},
                        'worst_admitted_clearance': best[0] if best else None,
                        'worst_cell_centre_dist': best[1] if best else None, 'worst_cell_value': best[2] if best else None,
                        'lethal_cells_rel_pillar_odom': lethal,
                        'grid_offset_odom': [round((po[0] - x0) % res, 4), round((po[1] - y0) % res, 4)]})
    return out


def capture(cfg, i, pose, domain):
    import rclpy
    from geometry_msgs.msg import PolygonStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    env = sim_env(domain, 'rar_t82_cm_%s_%d_%d' % (cfg, i, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'launch_live_costmap_%s_%d.log' % (cfg, i))
    launch = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py',
              'params_file:=%s' % os.path.abspath(os.path.join(CFG, cfg + '.yaml')),
              'x_pose:=%r' % pose[0], 'y_pose:=%r' % pose[1], 'yaw:=%r' % pose[2]]
    sim = SimSession(launch, env, log)
    sim.start()
    res = {'config': cfg, 'pose': pose, 'launch': launch, 'error': None}
    try:
        rclpy.init()
        r = Recorder()
        got = {}
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        r.node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: got.__setitem__('cm', m), q)
        r.node.create_subscription(PolygonStamped, '/local_costmap/published_footprint',
                                   lambda m: got.__setitem__('fp', m), q)
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('streams not ready')
            deadline = time.monotonic() + 90.0
            while time.monotonic() < deadline:
                r.spin(1.0)
                if open(log, errors='replace').read().count('Managed nodes are active') >= 2:
                    break
            res['nav2_active'] = open(log, errors='replace').read().count('Managed nodes are active') >= 2
            r.spin_sim(6.0)
            got.pop('cm', None)
            guard = time.monotonic() + 10.0
            while 'cm' not in got and time.monotonic() < guard:
                r.spin(0.1)
            m = got['cm']
            g, o = r.gt_copy()[-1], r.odom[-1]
            cm = {'frame': m.header.frame_id, 'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                  'width': m.info.width, 'height': m.info.height, 'resolution': m.info.resolution,
                  'origin': [m.info.origin.position.x, m.info.origin.position.y],
                  'origin_q': [m.info.origin.orientation.z, m.info.origin.orientation.w], 'data': list(m.data)}
            res.update({'costmap': cm, 'gt': list(g[:4]), 'odom': list(o[:4]),
                        'cm_footprint_subscribed': 'collision_monitor' in [
                            s.node_name for s in r.node.get_subscriptions_info_by_topic('/local_costmap/published_footprint')]})
            fp = got.get('fp')
            if fp is not None:
                poly = [(p.x, p.y) for p in fp.polygon.points]
                res['footprint_local'] = nc.footprint_coverage(nc.footprint_in_robot_frame(poly, (o[1], o[2], o[3])))
                res['footprint_frame'] = fp.header.frame_id
            res['pillars'] = analyse(cm, (o[1], o[2], o[3]), (g[1], g[2], g[3]))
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
    runs, d = [], 200
    for cfg in ('C25', 'C27'):
        for i, p in enumerate(POSES):
            runs.append(capture(cfg, i, p, d))
            d += 1
            rr = runs[-1]
            print(cfg, p, 'err', rr['error'], 'stop', rr['stop_result'], 'fp', rr.get('footprint_local'), flush=True)
            for pp in rr.get('pillars', []):
                print('   pillar %-12s eval %3d adm %3d worst %s at centre dist %s (value %s) offset %s' % (
                    pp['pillar'], pp['cells_evaluated'], pp['cells_admitted'], pp['worst_admitted_clearance'],
                    pp['worst_cell_centre_dist'], pp['worst_cell_value'], pp['grid_offset_odom']), flush=True)
    summ = {}
    for cfg in ('C25', 'C27'):
        vals = [pp['worst_admitted_clearance'] for rr in runs if rr['config'] == cfg for pp in rr.get('pillars', [])
                if pp['worst_admitted_clearance'] is not None]
        summ[cfg] = {'n_pillar_views': len(vals), 'min_worst_clearance': min(vals) if vals else None,
                     'n_negative': sum(1 for v in vals if v < 0)}
    summ['F2x_C27_pass'] = summ['C27']['min_worst_clearance'] is not None and summ['C27']['min_worst_clearance'] >= 0.0
    summ['F2x_discriminating'] = summ['C25']['n_negative'] > 0
    json.dump({'source': source_identity(), 'summary': summ, 'runs': runs}, open(OUT, 'w'))
    print(json.dumps(summ, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
