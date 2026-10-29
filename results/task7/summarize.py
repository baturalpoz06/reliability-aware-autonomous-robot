"""Task 7: summarize the measured trials (results/task7/t7_*.json) into summary.json and summary.md.

Run from the repository root: python3 results/task7/summarize.py
Every number in summary.md comes from the trial JSONs; nothing is entered by hand.
"""

import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ORDER = ('turn', 'around', 'start2', 'heldout')


def gated_fail(checks):
    return [c['id'] for c in checks or [] if not c['pass'] and not c.get('info')]


def row(path):
    r = json.load(open(path))
    g = r.get('goal') or {}
    sfail, tfail, nfail = (gated_fail(r.get(k)) for k in ('stationary_checks', 'scenario_checks', 'actuator_checks'))
    reached = r['stage_reached'] == 'goal' and r['error'] is None
    nav_ok = reached and not sfail and not tfail and not nfail and bool(r.get('scenario_checks'))
    sd = r.get('shutdown') or {}
    if r['shutdown_ok']:
        shut = 'ok'
    elif any('gz-1' in h for h in sd.get('hang_lines', [])):
        shut = 'gz_escalation'
    elif sd.get('hang_lines'):
        shut = 'nav2_escalation(%s)' % ','.join(sorted({h.split(']')[1].split('[')[-1] if ']' in h else h
                                                         for h in sd['hang_lines']}))
    else:
        shut = 'not_ok(stop=%s)' % r.get('stop_result')
    act = g.get('actuator') or {}
    info = {c['id']: c for c in r.get('scenario_checks') or []}
    return {
        'run_id': r['run_id'], 'scenario': r['scenario'], 'nav_ok': nav_ok, 'shutdown': shut,
        'error': r['error'], 'failed_gated': sfail + tfail + nfail,
        'status': g.get('status'), 'final_gt_vs_goal': g.get('final_gt_vs_goal'),
        'gt_at_result_vs_goal': g.get('gt_at_result_vs_goal'),
        'within_checker_tolerance': info.get('T2i', {}).get('pass'),
        'pillar_clearance': g.get('pillar_clearance'), 'map_clearance': g.get('map_clearance'),
        'centre_pillar_clearance': g.get('centre_pillar_clearance'), 'max_tilt': g.get('max_tilt'),
        'odom_drift': g.get('odom_drift'), 'time_to_goal': g.get('time_to_goal'), 'recoveries': g.get('recoveries'),
        'progress_failures': g.get('progress_failures'), 'behaviors_run': g.get('behaviors_run'),
        'first_plan_reversals': (g.get('plan_first') or {}).get('reversals'),
        'plans_with_reversals': g.get('plans_with_reversals'), 'gt_path_length': g.get('gt_path_length'),
        'tf_estimate_vs_gt': g.get('tf_estimate_vs_gt'), 'amcl_vs_gt_time_matched': g.get('amcl_vs_gt_time_matched'),
        'post_settle': g.get('post_settle'), 'max_cmd': g.get('max_cmd'),
        'watchdog_timeouts_during_goal': act.get('timeouts_during_goal'),
        'max_input_gap_during_goal': act.get('max_input_gap_during_goal'),
        'controller_rate_warnings': g.get('controller_rate_warnings'), 'rtf': g.get('rtf'),
        'streams_ready_s': r.get('streams_ready_s'), 'nav2_active_s': r.get('nav2_active_s'),
        'stop_wall_s': r.get('stop_wall_s'), 'hang_diag_captured': sd.get('hang_diag_captured'),
        'leftover_processes': sd.get('leftover_processes'), 'params_sha256': r.get('params_sha256'),
        'effective_params_sha256': r.get('effective_params_sha256'), 'source': r.get('source'),
    }


def f(x, n=3):
    return '–' if x is None else ('%.*f' % (n, x))


def main():
    paths = sorted(glob.glob(os.path.join(HERE, 't7_*.json')))
    rows = [row(p) for p in paths]
    rows.sort(key=lambda x: (ORDER.index(x['scenario']), x['run_id']))
    ident = json.load(open(os.path.join(HERE, 'trials_source_identity.json')))
    post_path = os.path.join(HERE, 'post_trials_source_identity.json')
    post = json.load(open(post_path)) if os.path.exists(post_path) else None
    prov = sorted({r['run_id'] for r in rows if (r['source'] or {}).get('src_fingerprint') != ident['src_fingerprint']})
    params = sorted({r['params_sha256'] for r in rows})
    out = {'n_runs': len(rows), 'source_identity': ident, 'post_identity_equal': post == ident if post else None,
           'provenance_mismatches': prov, 'params_sha256': params, 'rows': rows}
    for s in ORDER:
        rs = [r for r in rows if r['scenario'] == s]
        if rs:
            out.setdefault('per_scenario', {})[s] = {
                'n': len(rs), 'nav_ok': sum(r['nav_ok'] for r in rs), 'shutdown_ok': sum(r['shutdown'] == 'ok' for r in rs),
                'pos_err_range': [min(r['final_gt_vs_goal'][0] for r in rs if r['final_gt_vs_goal']),
                                  max(r['final_gt_vs_goal'][0] for r in rs if r['final_gt_vs_goal'])],
                'yaw_err_abs_max': max(abs(r['final_gt_vs_goal'][1]) for r in rs if r['final_gt_vs_goal']),
                'pillar_clearance_min': min(r['pillar_clearance'] for r in rs if r['pillar_clearance'] is not None),
                'map_clearance_min': min(r['map_clearance'] for r in rs if r['map_clearance'] is not None),
            }
    json.dump(out, open(os.path.join(HERE, 'summary.json'), 'w'), indent=2, default=str)

    L = ['# Task 7 trial summary (generated by summarize.py)', '',
         'Source fingerprint %s (%d files), unchanged after the trials: %s. Provenance mismatches: %s. '
         'params SHA-256: %s.' % (ident['src_fingerprint'][:12], ident['src_files'], out['post_identity_equal'],
                                  prov or 'none', ', '.join(p[:12] for p in params)), '',
         'Runs: %d. Navigation verdict pass: %d. Shutdown clean: %d.' % (
             len(rows), sum(r['nav_ok'] for r in rows), sum(r['shutdown'] == 'ok' for r in rows)), '',
         '| Run | Nav | Failed gated checks | Result | GT pos err (m) | GT yaw err (rad) | At result (m) | Pillar clr (m) | '
         'Map clr (m) | Time (s) | Recov. | Plan rev. | TF est. vs GT (m, rad) | WD timeouts / max gap (s) | Shutdown |',
         '|' + '---|' * 15]
    for r in rows:
        e, er, tf = r['final_gt_vs_goal'] or (None, None), r['gt_at_result_vs_goal'] or (None, None), \
            r['tf_estimate_vs_gt'] or (None, None)
        L.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s, %s | %s / %s | %s |' % (
            r['run_id'], 'pass' if r['nav_ok'] else '**FAIL**', ', '.join(r['failed_gated']) or '–', r['status'],
            f(e[0]), f(e[1]), f(er[0]), f(r['pillar_clearance']), f(r['map_clearance']), f(r['time_to_goal'], 1),
            r['recoveries'], r['first_plan_reversals'], f(tf[0]), f(tf[1]),
            r['watchdog_timeouts_during_goal'], f(r['max_input_gap_during_goal']), r['shutdown']))
    L += ['', 'Clearances are from the GT pose and the SDF collision footprint: pillar = exact cylinders, map = occupied '
          'cells (approximate). "Plan rev." = direction reversals in the first global plan.']
    open(os.path.join(HERE, 'summary.md'), 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
