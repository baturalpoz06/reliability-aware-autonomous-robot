"""Task 8: summarize the comparison (results/task8/comparison/t8c_*.json) and the final trials (results/task8/final/)
into Markdown and JSON. Applies the pre-registered decision rule (PREREGISTRATION.md section 3) mechanically.
Every number comes from the run JSONs; nothing is entered by hand. Deterministic.

  python3 results/task8/summarize.py comparison     # -> comparison/summary.{md,json}
  python3 results/task8/summarize.py final          # -> final/summary.{md,json}
"""

import glob
import json
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SCEN = ('start2', 'heldout', 'turn', 'around', 'heldout8', 'unmapped')


def gated_fail(checks):
    return [c['id'] for c in checks or [] if not c['pass'] and not c.get('info')]


def shutdown_label(r):
    sd = r.get('shutdown') or {}
    if r.get('shutdown_ok'):
        return 'ok'
    hl = sd.get('hang_lines') or []
    if any('gz-1' in h for h in hl):
        # gz had already exited through /server_control: launch escalated a finished process (lingering launch)
        if (r.get('gz_stop') or {}).get('exited'):
            return 'launch_lingering(gz exited via service)'
        return 'gz_stop_hang_escalation'
    if hl:
        return 'nav2_escalation(%s)' % ','.join(sorted({h.split(']')[0].split('[')[-1] for h in hl}))
    return 'not_ok(stop=%s)' % r.get('stop_result')


def row(path):
    r = json.load(open(path))
    g = r.get('goal') or {}
    t8 = g.get('task8') or {}
    keys = ('stationary_checks', 'scenario_checks', 'actuator_checks', 'cm_checks')
    failed = [i for k in keys for i in gated_fail(r.get(k))]
    if r.get('mode') == 'cm':
        reached = r['stage_reached'] == 'cm'
    else:
        reached = r['stage_reached'] == 'goal' and bool(r.get('scenario_checks'))
    act = g.get('actuator') or {}
    cfg = os.path.splitext(os.path.basename(r.get('params_file') or ''))[0]
    recs = t8.get('recovery_details') or []
    out = {
        'run_id': r['run_id'], 'mode': r.get('mode'), 'scenario': r.get('scenario'),
        'config': cfg if cfg in ('B', 'P', 'S') else 'package', 'pass': reached and not failed and r['error'] is None,
        'failed_gated': failed, 'error': r['error'], 'shutdown': shutdown_label(r),
        'status': g.get('status'), 'gt_err': g.get('final_gt_vs_goal'), 'time': g.get('time_to_goal'),
        'recoveries': g.get('recoveries'), 'pillar_clr': g.get('pillar_clearance'), 'map_clr': g.get('map_clearance'),
        'obstacle_clr': g.get('obstacle_clearance'), 'drift': g.get('odom_drift'),
        'loc': g.get('tf_estimate_vs_gt'), 'amcl': g.get('amcl_vs_gt_time_matched'),
        'loc_series_max': t8.get('localization_series_max'),
        'wd_timeouts': act.get('timeouts_during_goal'), 'wd_max_gap': act.get('max_input_gap_during_goal'),
        'nav_gap': t8.get('cmd_vel_nav_max_gap'), 'cm_interventions': t8.get('cm_interventions'),
        'cm_states': t8.get('cm_states_during_goal'),
        'recovery_labels': [x['labels'] for x in recs],
        'recovery_windows': [{k: round(v, 2) for k, v in (x.get('window') or {}).items()} for x in recs],
        'recovery_t': [x['t'] for x in recs],
        'replay': t8.get('replay_progress_checker_on_gt'), 'motion': t8.get('whole_goal_motion'),
        'first_plan_reversals': (g.get('plan_first') or {}).get('reversals'),
        'rate_warnings': g.get('controller_rate_warnings'),
        'params_sha256': (r.get('params_file_sha256') or '')[:12], 'plugin_sha256': (r.get('watchdog_plugin_sha256') or '')[:12],
        'src_fingerprint': ((r.get('source') or {}).get('src_fingerprint') or '')[:12],
        'obstacle_setup': [(c['id'], c['pass']) for c in ((g.get('obstacle_setup') or {}).get('checks') or [])],
        'cm': r.get('cm'), 'cm_checks': [(c['id'], c['pass'], c['value']) for c in r.get('cm_checks') or []],
    }
    return out


def fmt(v, n=3):
    if v is None:
        return '–'
    if isinstance(v, (list, tuple)):
        return ', '.join(fmt(x, n) for x in v)
    if isinstance(v, float):
        return '%.*f' % (n, v)
    return str(v)


def nav_table(rows):
    out = ['| Run | Gate | Failed gated | GT err (m, rad) | Time (s) | Recov. | Pillar clr | Map clr | Obst. clr | '
           'TF est vs GT | WD timeouts / max gap | Ctrl max gap | CM interv. | Shutdown |',
           '|' + '---|' * 14]
    for r in rows:
        out.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s / %s | %s | %s | %s |' % (
            r['run_id'], 'pass' if r['pass'] else '**FAIL**', ','.join(r['failed_gated']) or '–', fmt(r['gt_err']),
            fmt(r['time'], 1), r['recoveries'], fmt(r['pillar_clr']), fmt(r['map_clr']), fmt(r['obstacle_clr']),
            fmt(r['loc']), r['wd_timeouts'], fmt(r['wd_max_gap']), fmt(r['nav_gap']), r['cm_interventions'],
            r['shutdown']))
    return out


def decision(rows):
    """PREREGISTRATION.md section 3."""
    by = {c: [r for r in rows if r['config'] == c] for c in 'BPS'}
    res = {}
    for c, rs in by.items():
        res[c] = {'runs': len(rs), 'runs_with_recovery': sum(1 for r in rs if (r['recoveries'] or 0) > 0),
                  'total_recoveries': sum(r['recoveries'] or 0 for r in rs),
                  'median_time': {s: statistics.median([r['time'] for r in rs if r['scenario'] == s and r['time']])
                                  for s in SCEN if any(r['scenario'] == s and r['time'] for r in rs)},
                  'min_pillar_clr': {s: min(r['pillar_clr'] for r in rs if r['scenario'] == s and r['pillar_clr'] is not None)
                                     for s in SCEN if any(r['scenario'] == s and r['pillar_clr'] is not None for r in rs)}}
    for c in 'PS':
        rs, why = by[c], []
        for r in rs:
            f = set(r['failed_gated'])
            if r['status'] != 'SUCCEEDED' or f & {'T1', 'T2', 'T3'}:
                why.append('%s: result/GT accuracy %s' % (r['run_id'], sorted(f & {'T1', 'T2', 'T3'}) or r['status']))
            if f & {'T4', 'T5'}:
                why.append('%s: clearance' % r['run_id'])
            if 'T6' in f:
                why.append('%s: contact indicator' % r['run_id'])
            if (r['wd_timeouts'] or 0) > 0:
                why.append('%s: watchdog timeout during goal' % r['run_id'])
        for s, v in res[c]['min_pillar_clr'].items():
            if s in res['B']['min_pillar_clr'] and v < res['B']['min_pillar_clr'][s] - 0.05:
                why.append('%s: min pillar clearance %.3f < B %.3f - 0.05' % (s, v, res['B']['min_pillar_clr'][s]))
        for s, v in res[c]['median_time'].items():
            if s in res['B']['median_time'] and v > 1.2 * res['B']['median_time'][s]:
                why.append('%s: median time %.1f > 1.2 x B %.1f' % (s, v, res['B']['median_time'][s]))
        res[c]['degradations'] = why
        res[c]['fewer_recovery_runs_than_B'] = res[c]['runs_with_recovery'] < res['B']['runs_with_recovery']
        res[c]['qualifies'] = res[c]['fewer_recovery_runs_than_B'] and not why
    q = [c for c in 'PS' if res[c]['qualifies']]
    q.sort(key=lambda c: (res[c]['runs_with_recovery'], res[c]['total_recoveries'], 0 if c == 'P' else 1))
    res['selected'] = q[0] if q else 'B'
    return res


def main(which):
    d = os.path.join(HERE, which)
    pat = 't8c_*.json' if which == 'comparison' else 't8_*.json'
    rows = [row(p) for p in sorted(glob.glob(os.path.join(d, pat)))]
    md = ['# Task 8 %s summary (generated by summarize.py from %d run JSONs)' % (which, len(rows)), '']
    fps = sorted({r['src_fingerprint'] for r in rows})
    md.append('Source fingerprints: %s. Watchdog plugin SHA-256: %s. Params SHA-256: %s.' % (
        ', '.join(fps), ', '.join(sorted({r['plugin_sha256'] for r in rows})),
        ', '.join(sorted({'%s=%s' % (r['config'], r['params_sha256']) for r in rows}))))
    md.append('')
    out = {'rows': rows}
    nav = [r for r in rows if r['mode'] == 'scenario']
    if which == 'comparison':
        dec = decision(nav)
        out['decision'] = dec
        md += ['## Decision rule (PREREGISTRATION.md section 3)', '',
               '| Config | Runs | Runs with recovery | Total recoveries | Median time per scenario (s) | Min pillar clr | '
               'Degradations | Qualifies |', '|---|---|---|---|---|---|---|---|']
        for c in 'BPS':
            x = dec[c]
            md.append('| %s | %d | %d | %d | %s | %s | %s | %s |' % (
                c, x['runs'], x['runs_with_recovery'], x['total_recoveries'],
                ', '.join('%s %.1f' % kv for kv in x['median_time'].items()),
                ', '.join('%s %.3f' % kv for kv in x['min_pillar_clr'].items()),
                '; '.join(x.get('degradations', [])) or '–', x.get('qualifies', 'baseline')))
        md += ['', '**Selected: %s**' % dec['selected'], '']
        for c in 'BPS':
            md += ['## Config %s' % c, ''] + nav_table([r for r in nav if r['config'] == c]) + ['']
    else:
        for s in SCEN:
            rs = [r for r in nav if r['scenario'] == s]
            if rs:
                md += ['## %s (%d/%d pass)' % (s, sum(r['pass'] for r in rs), len(rs)), ''] + nav_table(rs) + ['']
        cms = [r for r in rows if r['mode'] == 'cm']
        if cms:
            md += ['## Collision-monitor positive test', '',
                   '| Run | v (m/s) | Gate | Failed | First APPROACH (s) | Reduced cmd / at actuator | Start clr | Min clr | '
                   'Final clr | GT travel / free | GT speed end | WD timeouts | Zero at actuator after end (s) | Shutdown |',
                   '|' + '---|' * 14]
            for r in cms:
                c = r['cm'] or {}
                md.append('| %s | %s | %s | %s | %s | %s / %s | %s | %s | %s | %s / %s | %s | %s | %s | %s |' % (
                    r['run_id'], fmt(c.get('v'), 2), 'pass' if r['pass'] else '**FAIL**', ','.join(r['failed_gated']) or '–',
                    fmt(c.get('cm_first_approach_s')), c.get('cm_reduced_msgs'), c.get('act_reduced_msgs'),
                    fmt(c.get('start_clearance')), fmt(c.get('min_clearance')), fmt(c.get('final_clearance')),
                    fmt(c.get('gt_travel')), fmt(c.get('free_travel')), fmt(c.get('gt_speed_end')),
                    c.get('wd_timeouts_during'), fmt(c.get('zero_at_actuator_after_end')), r['shutdown']))
            md.append('')
    md += ['## Recoveries', '']
    for r in nav:
        if r['recoveries']:
            md.append('- %s (%s): t = %s s; labels %s; window %s; GT replay %s' % (
                r['run_id'], r['config'], r['recovery_t'], r['recovery_labels'], r['recovery_windows'], r['replay']))
    md.append('')
    with open(os.path.join(d, 'summary.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')
    with open(os.path.join(d, 'summary.json'), 'w') as f:
        json.dump(out, f, indent=1, default=str)
    print('\n'.join(md))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'comparison')
