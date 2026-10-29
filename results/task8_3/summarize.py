"""Task 8.2: table of the Nav2 runs in a directory (gated failures over every check group, including cm_checks and
actuator_checks, which the Task 8.1 summarize.py omitted for cm), localization (M2, legacy, unvalidated frames),
footprint, collision monitor, watchdog and shutdown.
  python3 results/task8_2/summarize.py results/task8_2/final -> <dir>/summary.json and summary.md
"""
import glob
import json
import os
import sys

GROUPS = ('stationary_checks', 'scenario_checks', 'actuator_checks', 'cm_checks', 'goal_checks', 'watchdog_checks')


def row(d):
    g = d.get('goal') or {}
    checks = [c for k in GROUPS for c in d.get(k) or []]
    failed = [c['id'] for c in checks if not c['pass'] and not c.get('info')]
    info_failed = [c['id'] for c in checks if not c['pass'] and c.get('info')]
    lm = g.get('loc_m2') or {}
    t8 = g.get('task8') or {}
    fs = g.get('footprint_setup') or d.get('footprint_setup') or g.get('obstacle_setup') or {}
    sd = d.get('shutdown') or {}
    return {
        'run': d['run_id'], 'mode': d['mode'], 'scenario': d.get('scenario'), 'error': d.get('error'),
        'status': g.get('status'), 'time_to_result': g.get('time_to_result'), 'recoveries': g.get('recoveries'),
        'failed_gated': failed, 'failed_info': info_failed, 'n_checks': len(checks),
        'final_gt_vs_goal': g.get('final_gt_vs_goal'), 'pillar_clearance': g.get('pillar_clearance'),
        'map_clearance': g.get('map_clearance'), 'obstacle_clearance': g.get('obstacle_clearance'),
        'loc_m2_valid': lm.get('valid'), 'loc_m2_amcl': [lm.get('amcl', {}).get('pos'), lm.get('amcl', {}).get('yaw')],
        'loc_m2_tf': [lm.get('tf', {}).get('pos'), lm.get('tf', {}).get('yaw')],
        'loc_m2_amcl_gap': lm.get('amcl', {}).get('gap'), 'd1_nearest_before_s': lm.get('d1_nearest_before_s'),
        'd1_gt_0p010': (lm.get('d1_nearest_before_s') or 0) > 0.010,
        'amcl_err_xy': lm.get('amcl', {}).get('err_xy'), 'world_fit': lm.get('world_fit'), 'world_icp': lm.get('world_icp'),
        'legacy_T9': (g.get('amcl_vs_gt_time_matched'), g.get('tf_estimate_vs_gt')),
        'amcl_frame_id': g.get('amcl_frame_id'),
        'progress_failures_sim': t8.get('progress_failures_sim'), 'behaviors_run': g.get('behaviors_run'),
        'footprint_local': fs.get('footprint_local'), 'footprint_global': fs.get('footprint_global'),
        'actuator': g.get('actuator'), 'cm': {k: (d.get('cm') or {}).get(k) for k in (
            'cm_approach_msgs', 'cm_reduced_msgs', 'act_reduced_msgs', 'min_clearance', 'final_clearance',
            'wd_timeouts_during', 'wd_timeout_times', 'zero_at_actuator_after_end')} if d.get('cm') else None,
        'shutdown_ok': d.get('shutdown_ok'), 'stop_result': d.get('stop_result'), 'stop_wall_s': d.get('stop_wall_s'),
        'shutdown_hang_lines': sd.get('hang_lines'), 'leftover': sd.get('leftover_processes'),
        'stray_world_files': sd.get('stray_world_files'), 'rtf': g.get('rtf'),
        'src_fingerprint': (d.get('source') or {}).get('src_fingerprint'), 'params_file_sha256': d.get('params_file_sha256'),
    }


def main(dirpath):
    files = sorted(f for f in glob.glob(os.path.join(dirpath, 't83_*.json')) if not f.endswith('_stop.json'))
    rows = [row(json.load(open(f))) for f in files]
    json.dump(rows, open(os.path.join(dirpath, 'summary.json'), 'w'), indent=1, default=str)
    lines = ['| run | status | t (s) | rec | gated failures | info failures | T4 pillar | T5 map | M2 AMCL (m, rad) | D1 (s) | shutdown |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        f = lambda v, n=3: ('%.*f' % (n, v)) if isinstance(v, (int, float)) else str(v)  # noqa: E731
        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s, %s | %s | %s |' % (
            r['run'], r['status'] or ('cm' if r['cm'] else '-'), f(r['time_to_result'], 1), r['recoveries'],
            ', '.join(r['failed_gated']) or '–', ', '.join(r['failed_info']) or '–', f(r['pillar_clearance']),
            f(r['map_clearance']), f(r['loc_m2_amcl'][0]), f(r['loc_m2_amcl'][1]), f(r['d1_nearest_before_s']),
            'ok' if r['shutdown_ok'] else 'ANOMALY'))
    open(os.path.join(dirpath, 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    fps = {r['src_fingerprint'] for r in rows}
    print('source fingerprints:', fps)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
