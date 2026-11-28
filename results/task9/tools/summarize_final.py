"""Task 9 Stage 6 summary: final trials (probe cells and M5 scenarios) and the three full suites.

Per launch it classifies the shutdown with the PREREGISTRATION.md §2 definitions as far as the stored evidence allows:
C7 (service acknowledged, gz still present after the bounded wait), forced termination (any launch escalation /
SIGTERM / SIGKILL line, or a harness stop result other than 'sigint'), C1 (launch logged the gz exit after the
harness SIGINT although gz_stop said exited), unexpected exits (non-zero, non-SIGINT exit codes not deliberately
injected), leftovers and world files.

  python3 results/task9/tools/summarize_final.py results/task9/final2 results/task9/suite
"""

import glob
import json
import os
import re
import sys

ANSI = re.compile(r'\x1b\[[0-9;]*m')
ESC = re.compile(r"escalating to '|sending signal '(SIGTERM|SIGKILL)'")
DIED = re.compile(r'process has died \[pid (\d+), exit code (-?\d+), cmd \'([^\']*)\'')


def log_facts(path):
    L = [ANSI.sub('', ln) for ln in open(path, errors='replace')]
    i_s = next((i for i, l in enumerate(L) if 'user interrupted' in l), None)
    i_g = next((i for i, l in enumerate(L) if re.search(r'\[gz-\d+\]: process has', l)), None)
    died = [(int(m.group(2)), os.path.basename(m.group(3).split()[0])) for m in map(DIED.search, L) if m]
    return {'esc': [l.strip()[:120] for l in L if ESC.search(l)],
            'gz_exit_after_sigint': i_s is not None and i_g is not None and i_g > i_s,
            'died': died, 'lingering_hint': bool(i_s is not None and not any('process has' in l for l in L[i_s:]))}


def find(d, key):
    if isinstance(d, dict):
        if key in d:
            return d[key]
        for v in d.values():
            r = find(v, key)
            if r is not None:
                return r
    return None


def trials(root):
    rows = []
    for f in sorted(glob.glob(os.path.join(root, 'm[0-2]', '*.json'))):
        d = json.load(open(f))
        g = d.get('gz_stop') or {}
        L = [l for _, l in d['log_lines_during_stop']]
        i_s = next((i for i, l in enumerate(L) if 'user interrupted' in l), None)
        i_g = next((i for i, l in enumerate(L) if re.search(r'\[gz-\d+\]: process has', l)), None)
        gzpid = next((p for t, p, k, i in d['events'] if k == 'proc' and i and i['comm'] in ('ruby', 'gz')), None)
        gone = next((t for t, p, k, i in d['events'] if k == 'proc_gone' and p == gzpid), None)
        rows.append({'id': d['run_id'], 'cell': d['cell'], 'ready': d['ready_s'], 'stop': d['stop_result'],
                     'stop_s': d['stop_wall_s'], 'c7': not g.get('exited'), 'esc': len(d['escalations']),
                     'c1': bool(g.get('exited')) and i_s is not None and i_g is not None and i_g > i_s,
                     'gz_gone_s': gone, 'rc': d['launch_returncode'], 'left': len(d['partition_leftovers']),
                     'worlds': len(d['new_world_files'])})
    for f in sorted(glob.glob(os.path.join(root, 'm5', '*.json'))):
        d = json.load(open(f))
        if 'run_id' not in d:
            continue
        lp = os.path.join(os.path.dirname(f), 'launch_%s.log' % d['run_id'])
        lf = log_facts(lp) if os.path.exists(lp) else None
        checks = [c for k in ('stationary_checks', 'watchdog_checks', 'goal_checks', 'scenario_checks',
                              'actuator_checks', 'cm_checks') for c in (d.get(k) or [])]
        gate = d.get('error') is None and bool(checks) and all(c['pass'] for c in checks if not c.get('info'))
        g = d.get('gz_stop') or find(d, 'gz_stop') or {}
        rows.append({'id': d['run_id'], 'cell': 'M5', 'ready': None, 'stop': d.get('stop_result'),
                     'stop_s': d.get('stop_wall_s'), 'c7': not g.get('exited'), 'esc': len(lf['esc']) if lf else None,
                     'c1': lf['gz_exit_after_sigint'] if lf else None, 'gz_gone_s': None, 'rc': None,
                     'left': find(d, 'leftover_processes'), 'worlds': len(find(d, 'stray_world_files') or []),
                     'shutdown_ok': d.get('shutdown_ok'), 'gate': gate})
    return rows


def suites(root):
    out = []
    for k in (1, 2, 3):
        res = os.path.join(root, 'colcon_test_result_run%d.txt' % k)
        if not os.path.exists(res):
            continue
        txt = open(res).read()
        m = re.search(r'Summary: (\d+) tests, (\d+) errors?, (\d+) failures?, (\d+) skipped', txt)
        logs = sorted(glob.glob(os.path.join(root, 'pytest_tmp_run%d' % k, '**', 'launch_*.log'), recursive=True))
        facts = {p: log_facts(p) for p in logs}
        jsons = [json.load(open(p)) for p in glob.glob(os.path.join(root, 'pytest_tmp_run%d' % k, '**', '*.json'),
                                                       recursive=True) if 'raw_' not in os.path.basename(p)]
        gzs = [g for g in (find(j, 'gz_stop') for j in jsons) if isinstance(g, dict) and g.get('attempted')]
        stops = [s for s in (find(j, 'stop_result') for j in jsons) if s]
        ids = [json.load(open(p)) for p in sorted(glob.glob(os.path.join(root, 'source_identity_run%d_*.json' % k)))]
        out.append({'run': k, 'summary': m.groups() if m else None,
                    'failed': re.findall(r'^(?:FAILED|ERROR)?\s*([\w/.\[\]-]+::[\w\[\]-]+)', txt, re.M)[:20],
                    'launch_logs': len(logs), 'logs_with_escalation': [os.path.relpath(p, root) for p, f in facts.items()
                                                                      if f['esc']],
                    # C1 = gz exit logged after the SIGINT in a run without escalation (with escalation it is C7's SIGKILL)
                    'c1_logs': sum(f['gz_exit_after_sigint'] and not f['esc'] for f in facts.values()),
                    'deliberate_kill_tests_note': 'non-SIGINT exits in failure-injection tests are the injected kills '
                                                  '(collision_monitor, velocity_smoother, parameter_bridge) and the Task '
                                                  '6.2 fix-c lifecycle_manager kill (C4, forced, reported separately)',
                    'gz_stop_records': len(gzs), 'c7': sum(1 for g in gzs if not g.get('exited')),
                    'stop_results': {s: stops.count(s) for s in set(stops)},
                    'unexpected_died': sorted({(os.path.relpath(p, root), c, e) for p, f in facts.items()
                                               for c, e in f['died'] if c not in (-2,)}),
                    'leftovers': open(os.path.join(root, 'leftovers_run%d.txt' % k)).read().strip(),
                    'world_files': open(os.path.join(root, 'world_files_run%d.txt' % k)).read().strip()
                    if os.path.exists(os.path.join(root, 'world_files_run%d.txt' % k)) else '',
                    'fingerprints': sorted({i['src_fingerprint'][:12] for i in ids})})
    return out


if __name__ == '__main__':
    tr = trials(sys.argv[1])
    print('## Final trials (%s)\n' % sys.argv[1])
    print('| run | cell | ready s | stop | stop s | gz gone s | C7 | escalation lines | C1 | leftovers | worlds | shutdown_ok / gate |')
    print('|---|---|---|---|---|---|---|---|---|---|---|---|')
    for r in tr:
        print('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            r['id'], r['cell'], r['ready'] if r['ready'] is None else round(r['ready'], 1), r['stop'],
            r['stop_s'] if r['stop_s'] is None else round(r['stop_s'], 2), r['gz_gone_s'], r['c7'], r['esc'], r['c1'],
            r['left'], r['worlds'], '%s / %s' % (r.get('shutdown_ok'), r.get('gate')) if r['cell'] == 'M5' else ''))
    graceful = [r for r in tr if not r['c7'] and not r['esc'] and r['stop'] == 'sigint' and not r['left']
                and not r['worlds']]
    print('\ngraceful (C7 no, no escalation, stop sigint, no leftovers/worlds): %d of %d; C7 %d; C1 %d' % (
        len(graceful), len(tr), sum(1 for r in tr if r['c7']), sum(1 for r in tr if r['c1'])))
    if len(sys.argv) > 2:
        print('\n## Full suites (%s)\n' % sys.argv[2])
        for s in suites(sys.argv[2]):
            print(json.dumps(s, indent=1))
