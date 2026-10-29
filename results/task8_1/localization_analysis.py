"""Task 8.1 Stage 3: integrity of the localization metric T9 (read-only on results/task8).

1. Map-to-world alignment as a rigid 2D transform (rotation + translation), least squares over the 9 pillars
   (centroid of occupied map cells within 0.3 m of each world pillar centre). A map rotation would add directly to
   every AMCL-vs-GT yaw error, because AMCL estimates in the map frame and GT is in the world frame.
2. For every stored Task 8 scenario run: the AMCL pose stamp, the GT sample used for it (time-matched), their time
   difference, the age of the AMCL pose at evaluation, and the yaw errors (wrapped).
  python3 results/task8_1/localization_analysis.py  -> results/task8_1/localization_analysis.json
"""
import glob
import json
import math
import os
import sys

from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup.motion_stats import angle_diff

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAP = os.path.join(ROOT, '..', 'src', 'rar_sim_bringup', 'maps', 'tb3_sandbox.yaml')


def rigid_fit(src, dst):
    """Least-squares 2D rotation+translation mapping src points onto dst points: returns (theta, tx, ty, rms)."""
    n = len(src)
    sx, sy = sum(p[0] for p in src) / n, sum(p[1] for p in src) / n
    dx, dy = sum(p[0] for p in dst) / n, sum(p[1] for p in dst) / n
    a = sum((p[0] - sx) * (q[0] - dx) + (p[1] - sy) * (q[1] - dy) for p, q in zip(src, dst))
    b = sum((p[0] - sx) * (q[1] - dy) - (p[1] - sy) * (q[0] - dx) for p, q in zip(src, dst))
    th = math.atan2(b, a)
    c, s = math.cos(th), math.sin(th)
    tx, ty = dx - (c * sx - s * sy), dy - (s * sx + c * sy)
    res = [math.hypot(c * p[0] - s * p[1] + tx - q[0], s * p[0] + c * p[1] + ty - q[1]) for p, q in zip(src, dst)]
    return th, tx, ty, math.sqrt(sum(r * r for r in res) / n)


def main():
    m = nc.OccupancyMap(MAP)
    al = nc.pillar_alignment(m.occupied_points())
    map_pts = [(a['pillar'][0] + a['offset'][0], a['pillar'][1] + a['offset'][1]) for a in al]
    world_pts = [a['pillar'] for a in al]
    th, tx, ty, rms = rigid_fit(map_pts, world_pts)          # map -> world
    # leave-one-out spread of the rotation estimate
    loo = [rigid_fit(map_pts[:i] + map_pts[i + 1:], world_pts[:i] + world_pts[i + 1:])[0] for i in range(9)]
    out = {'map_to_world': {'theta_rad': th, 'tx': tx, 'ty': ty, 'rms_m': rms,
                            'theta_leave_one_out_range': [min(loo), max(loo)]}, 'runs': []}
    files = sorted(glob.glob(os.path.join(ROOT, 'task8', '*', 't8*.json')))
    files += sorted(glob.glob(os.path.join(ROOT, 'task8', 'suite*_failures', '*', 'pytest_around.json')))
    for f in files:
        d = json.load(open(f))
        g = d.get('goal') or {}
        if d.get('mode') != 'scenario' or not g.get('accepted'):
            continue
        am = g.get('amcl_vs_gt_time_matched')
        if am is None:
            continue
        t_end = g['t_result'] + 4.0
        row = {'run': os.path.relpath(f, ROOT), 'scenario': d['scenario'],
               'goal_yaw': g['goal'][2], 'final_gt': g['final_gt'],
               'amcl_stamp': g.get('amcl_stamp'), 'amcl_age_at_end_s': t_end - g['amcl_stamp'],
               'amcl_stamp_minus_result_s': g['amcl_stamp'] - g['t_result'],
               'amcl_yaw_err': am[1], 'amcl_pos_err': am[0],
               'tf_yaw_err': g['tf_estimate_vs_gt'][1], 'tf_pos_err': g['tf_estimate_vs_gt'][0],
               'final_amcl_vs_final_gt_yaw': g['final_amcl_vs_gt'][1],
               'amcl_updates_during_goal': g.get('amcl_updates_during_goal'),
               'loc_series_max': (g.get('task8') or {}).get('localization_series_max')}
        # yaw error with the fitted map rotation removed (estimate expressed in the world frame)
        row['amcl_yaw_err_world_corrected'] = angle_diff(am[1] + th, 0.0)
        out['runs'].append(row)
    ys = [r['amcl_yaw_err'] for r in out['runs']]
    out['summary'] = {'n': len(ys), 'mean_yaw_err': sum(ys) / len(ys), 'min': min(ys), 'max': max(ys),
                      'frac_negative': sum(1 for y in ys if y < 0) / len(ys),
                      'n_abs_gt_0.05': sum(1 for y in ys if abs(y) > 0.05),
                      'amcl_age_range_s': [min(r['amcl_age_at_end_s'] for r in out['runs']),
                                           max(r['amcl_age_at_end_s'] for r in out['runs'])],
                      'amcl_stamp_minus_result_range_s': [min(r['amcl_stamp_minus_result_s'] for r in out['runs']),
                                                         max(r['amcl_stamp_minus_result_s'] for r in out['runs'])]}
    json.dump(out, open(os.path.join(ROOT, 'task8_1', 'localization_analysis.json'), 'w'), indent=1)
    print(json.dumps(out['map_to_world'], indent=1))
    print(json.dumps(out['summary'], indent=1))
    by = {}
    for r in out['runs']:
        by.setdefault(r['scenario'], []).append(r['amcl_yaw_err'])
    for k, v in by.items():
        print('%-9s n=%2d yaw err mean %+.4f min %+.4f max %+.4f' % (k, len(v), sum(v) / len(v), min(v), max(v)))


if __name__ == '__main__':
    sys.exit(main())
