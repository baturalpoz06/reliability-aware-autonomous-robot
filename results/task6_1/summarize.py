"""Reduce the Task 6.1 result JSONs to summary.json and summary.md (every number traces to a run file).

  python3 results/task6_1/summarize.py
"""
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def trials(res):
    for t in res.get('trials', []):
        yield t
        for k in ('first', 'second'):
            if t.get(k):
                yield t[k]


def fmt(x, n=3):
    if isinstance(x, (list, tuple)):
        return '[' + ', '.join(fmt(v, n) for v in x) + ']'
    return ('%.*f' % (n, x)) if isinstance(x, float) else str(x)


def main():
    rows, runs, failed = [], [], []
    for path in sorted(glob.glob(os.path.join(HERE, 'wd_*.json'))):
        res = json.load(open(path))
        rid = res['run_id']
        if 'mode' in res and res.get('trials') is not None and 'model' in res:     # watchdog_experiment
            runs.append({'run': rid, 'mode': res['mode'], 'variant': res.get('variant'), 'model': res['model'],
                         'error': res['error'], 'stop': res['stop_result'], 'shutdown_ok': res['shutdown_ok'],
                         'cleanup_ok': res['cleanup_ok'], 'hang_lines': len(res['shutdown']['hang_lines']),
                         'unexpected_exits': [(d['exe'], d['code']) for d in res['shutdown']['unexpected_exits']],
                         'run_checks': {c['id']: c['pass'] for c in res.get('run_checks') or []},
                         'prereg_sha256': res['prereg_sha256']})
            for t in trials(res):
                checks = t.get('checks') or []
                bad = [c['id'] for c in checks if not c['pass']]
                failed += [(rid, t['label'], c['id'], c['value']) for c in checks if not c['pass']]
                m = t.get('metrics') or {}
                row = {'run': rid, 'trial': t['label'], 'cmd': t.get('command'), 'kill': t.get('kill'),
                       'n_checks': len(checks), 'failed': bad, 'error': t.get('error')}
                if m.get('t_zero') is not None:
                    row.update({'kill_to_zero': m['t_zero'] - m['t_kill'], 'reason': m['zero_reason'],
                                'detect': (m['t_zero'] - m['wd_t_last_input']) if m.get('wd_t_last_input') else None,
                                'wheel_still_after_zero': (m['t_wheel_still'] - m['t_zero'])
                                if m.get('t_wheel_still') else None,
                                'gt_still_after_zero': (m['t_gt_still'] - m['t_zero']) if m.get('t_gt_still') else None,
                                'residual_after_zero': m['residual_after_zero'],
                                'residual_after_kill': m['residual_after_kill'],
                                'pre_kill': [m['pre_kill_speed'], m['pre_kill_yaw_rate']]})
                elif m:
                    row.update({'gt_end_rate': [m['gt_end_speed'], m['gt_end_yaw_rate']]})
                if 'stop_exit' in t:
                    row.update({'delay': t['delay'], 'stop_exit': t['stop_exit'],
                                'zero_at_input_after_start': (t['t_zero_at_drive_input'] - t['t_stop_start'])
                                if t.get('t_zero_at_drive_input') else None,
                                'gt_still_after_zero': (t['t_gt_still'] - t['t_zero_at_drive_input'])
                                if t.get('t_gt_still') and t.get('t_zero_at_drive_input') else None,
                                'helper_wall_s': None, 'stop_out': t['stop_out'][-160:]})
                if 'resume_delay' in t:
                    row['resume_delay'] = t['resume_delay']
                rows.append(row)
        else:                                                                   # rar_nav2_experiment goal runs
            checks = [c for k in ('stationary_checks', 'watchdog_checks', 'goal_checks', 'actuator_checks')
                      for c in res.get(k) or []]
            bad = [c['id'] for c in checks if not c['pass'] and not c.get('info')]
            info_fail = [c['id'] for c in checks if not c['pass'] and c.get('info')]
            failed += [(rid, 'goal', c['id'], c['value']) for c in checks if not c['pass'] and not c.get('info')]
            g = res.get('goal') or {}
            runs.append({'run': rid, 'mode': 'goal', 'error': res['error'], 'stop': res['stop_result'],
                         'shutdown_ok': res['shutdown_ok'], 'stage': res['stage_reached'],
                         'prereg_sha256': res['prereg_sha256']})
            rows.append({'run': rid, 'trial': 'goal', 'status': g.get('status'), 'time_to_goal': g.get('time_to_goal'),
                         'final_gt_vs_goal': g.get('final_gt_vs_goal'), 'actuator': g.get('actuator'),
                         'n_checks': len(checks), 'failed': bad, 'informational_failed': info_fail})
    out = {'runs': runs, 'trials': rows, 'failed_checks': failed}
    json.dump(out, open(os.path.join(HERE, 'summary.json'), 'w'), indent=1, default=str)
    lines = ['| Run | Trial | Command | Kill | kill→zero (s) | reason | detect (s) | wheels still (s) | GT still (s) | '
             'residual after zero | residual after kill | checks failed |', '|' + '---|' * 12]
    for r in rows:
        if 'kill_to_zero' in r:
            lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
                r['run'], r['trial'], fmt(r['cmd'], 2), r['kill'], fmt(r['kill_to_zero']), r['reason'],
                fmt(r['detect']), fmt(r['wheel_still_after_zero']), fmt(r['gt_still_after_zero']),
                fmt(r['residual_after_zero'], 4), fmt(r['residual_after_kill'], 4), r['failed'] or 'none'))
    open(os.path.join(HERE, 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('%d runs, %d trials, %d failed checks' % (len(runs), len(rows), len(failed)))
    for f in failed:
        print('FAILED', f)


if __name__ == '__main__':
    main()
