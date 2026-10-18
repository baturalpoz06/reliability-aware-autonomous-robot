"""Task 6.7 campaign summary (PREREGISTRATION.md §5 and Amendment 1): a safety verdict and a shutdown verdict per run,
the pre-declared "gz service-stop hang" class, provenance, and per-scenario metrics. Reads only; writes summary.json and
summary.md next to this file. Usage (repo root): python3 results/task6_7/summarize.py
"""
import glob
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
C = os.path.join(HERE, 'campaign')


def checks(d):
    """(id, pass, value, scope) of every non-informational check in a result file."""
    out = []
    for t in d.get('trials') or []:
        for sub in (t, t.get('first') or {}, t.get('second') or {}):
            out += [(c['id'], c['pass'], c.get('value'), sub.get('label')) for c in sub.get('checks') or []
                    if not c.get('info')]
    out += [(c['id'], c['pass'], c.get('value'), 'run') for c in d.get('run_checks') or [] if not c.get('info')]
    for k in ('goal_checks', 'stationary_checks', 'actuator_checks', 'watchdog_checks'):
        out += [(c['id'], c['pass'], c.get('value'), k) for c in d.get(k) or [] if not c.get('info')]
    return out


def gz_service_stop_hang(d, safety_ok):
    g, sd = d.get('gz_stop') or {}, d.get('shutdown') or {}
    killed = {x['exe'] for x in sd.get('died', []) if x['code'] != -2}
    hang_procs = {m.group(1) for ln in sd.get('hang_lines', []) for m in [re.search(r'process\[([\w.]+)-\d+\]', ln)]
                  if m} | ({'unparsed'} if any(not re.search(r'process\[', ln) for ln in sd.get('hang_lines', [])) else set())
    return bool(safety_ok and g.get('reply') == 'data: true' and g.get('exited') is False and
                killed <= {'gz'} | set(sd.get('expected_kill', [])) and hang_procs <= {'gz'} and hang_procs)


def main():
    ident = json.load(open(os.path.join(HERE, 'campaign_source_identity.json')))
    post = json.load(open(os.path.join(HERE, 'post_campaign_source_identity.json')))
    rows = []
    for f in sorted(glob.glob(os.path.join(C, 'c67_*.json'))):
        d = json.load(open(f))
        cs = checks(d)
        trial_err = [t.get('error') for t in d.get('trials') or [] if t.get('error')]
        safety_ok = d.get('error') is None and not trial_err and bool(cs) and all(p for _, p, _, _ in cs)
        src = d.get('source') or {}
        r = {'run_id': d['run_id'], 'mode': d['mode'], 'variant': d.get('variant'), 'safety_ok': safety_ok,
             'failed_checks': [(i, v, s) for i, p, v, s in cs if not p], 'n_checks': len(cs), 'error': d.get('error'),
             'trial_errors': trial_err, 'shutdown_ok': d.get('shutdown_ok'), 'stop_result': d.get('stop_result'),
             'gz_stop': d.get('gz_stop'), 'hang_lines': (d.get('shutdown') or {}).get('hang_lines'),
             'manager_cleanup': (d.get('manager_cleanup') or {}).get('deadlock'),
             'source_matches_campaign': src.get('src_fingerprint') == ident['src_fingerprint'] and
             src.get('watchdog_plugin_sha256') == ident['watchdog_plugin_sha256']}
        r['shutdown_class'] = ('ok' if d.get('shutdown_ok') else
                               'gz_service_stop_hang' if gz_service_stop_hang(d, safety_ok) else 'other_failure')
        t0 = (d.get('trials') or [{}])[0]
        if d['mode'] == 'failclosed':
            r['gt_max_disp'] = t0.get('gt_max_disp')
            r['guarded_msgs'] = t0.get('guarded_msgs')
            r['status_msgs_total'] = d.get('status_msgs_total')
        elif d['mode'] in ('control', 'chain', 'plant', 'smoother'):
            r['trials'] = {}
            for t in d.get('trials') or []:
                for sub in (t, t.get('first') or {}, t.get('second') or {}):
                    m = sub.get('metrics')
                    if m:
                        r['trials'][sub['label']] = {
                            'kill_to_zero': None if m.get('t_zero') is None else round(m['t_zero'] - m['t_kill'], 3),
                            'travel_after_kill_m': (m.get('residual_after_kill') or [None])[0],
                            'gt_still_after_zero': None if m.get('t_gt_still') is None or m.get('t_zero') is None
                            else round(m['t_gt_still'] - m['t_zero'], 3),
                            'gt_end_speed': m.get('gt_end_speed')}
        elif d['mode'] == 'goal':
            r['goal_status'] = (d.get('goal') or {}).get('status')
        rows.append(r)
    exits = open(os.path.join(C, 'exits.txt')).read().split('\n') if os.path.exists(os.path.join(C, 'exits.txt')) else []
    res = {'source_identity': ident, 'post_source_identity_equal': ident == post, 'runs': rows,
           'n_runs': len(rows), 'safety_pass': sum(r['safety_ok'] for r in rows),
           'shutdown_ok': sum(bool(r['shutdown_ok']) for r in rows),
           'shutdown_classes': {k: [r['run_id'] for r in rows if r['shutdown_class'] == k]
                                for k in ('gz_service_stop_hang', 'other_failure')},
           'provenance_mismatch': [r['run_id'] for r in rows if not r['source_matches_campaign']],
           'exits': [e for e in exits if e]}
    with open(os.path.join(HERE, 'summary.json'), 'w') as f:
        json.dump(res, f, indent=1, default=str)
    lines = ['# Task 6.7 campaign summary (generated by summarize.py)', '',
             'Source fingerprint %s, plugin %s, unchanged after the campaign: %s.' % (
                 ident['src_fingerprint'][:12], ident['watchdog_plugin_sha256'][:12], res['post_source_identity_equal']),
             '', 'Runs: %d. Safety verdict pass: %d. Shutdown verdict pass: %d. Provenance mismatches: %s.' % (
                 res['n_runs'], res['safety_pass'], res['shutdown_ok'], res['provenance_mismatch'] or 'none'), '',
             '| Run | Safety | Shutdown | Detail |', '|---|---|---|---|']
    for r in rows:
        if r['mode'] == 'failclosed':
            det = 'GT max disp %.3f m, guarded msgs %s, status msgs %s' % (
                r['gt_max_disp'] or 0.0, r['guarded_msgs'], r['status_msgs_total'])
        elif r['mode'] == 'goal':
            det = 'goal %s' % r.get('goal_status')
        else:
            det = '; '.join('%s: kill->zero %s s, travel %s m, end speed %s' % (
                k, v['kill_to_zero'], None if v['travel_after_kill_m'] is None else round(v['travel_after_kill_m'], 3),
                None if v['gt_end_speed'] is None else round(v['gt_end_speed'], 3)) for k, v in r['trials'].items())
        fails = '' if r['safety_ok'] else ' FAILED %s %s' % ([x[0] for x in r['failed_checks']], r['error'] or '')
        lines.append('| %s | %s%s | %s | %s |' % (r['run_id'], 'pass' if r['safety_ok'] else 'FAIL', fails,
                                                 r['shutdown_class'], det))
    with open(os.path.join(HERE, 'summary.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines[:6]))


if __name__ == '__main__':
    main()
