"""Task 12D.0: unattended, resumable execution of the frozen benchmark matrix (docs/BENCHMARK_PREREGISTRATION.md).

  rar_benchmark_campaign start  --campaign-dir <dir>     # creates plan.json once, then runs / resumes sequentially
  rar_benchmark_campaign status --campaign-dir <dir>     # compact counts and the last runs
  rar_benchmark_campaign plan   [--out plan.json]        # print/write the frozen plan (no ROS)
  graceful stop: touch <dir>/STOP (after the current run); immediate: kill -INT $(cat <dir>/campaign.pid)

Each run is one `rar_benchmark run` subprocess (the frozen harness: bounded cleanup, evidence before cleanup, refusal
next to conflicting processes). After every run the campaign verifies the manifest, classifies the run and appends
one line to checkpoint.jsonl. A run that has a checkpoint line or an existing run directory is never started again
(no retries, no silent exclusions). Halts (state.json 'halted' with the reason):
  * safety: footprint contact in any run;
  * missing evidence: no result.json or a manifest that does not verify;
  * invalid-run threshold: invalid (infrastructure failure or incomplete) > 10 % once >= 10 runs are done, or 3
    consecutive invalid runs;
  * conflicting ROS/Gazebo processes still alive 60 s after a run;
  * STOP file or SIGINT.
Navigation outcomes (success, Nav2 abort, cancel) are results, never failures.
"""

import argparse
import hashlib
import json
import os
import random
import signal
import subprocess
import sys
import time

from rar_sim_bringup import benchmark_core as bc

MATRIX = {'R0': 10, 'R5': 6, 'R3': 6, 'R1': 4, 'R6': 4, 'R4': 3, 'R2': 3, 'K1': 3}   # runs per arm per mission
MISSIONS = ('M1', 'M2')
CAMPAIGN_SEED = 12
DOMAIN_BASE, DOMAIN_SPAN = 100, 120          # sequential runs: IDs may repeat across distant runs
INVALID_FRACTION, INVALID_MIN_RUNS, INVALID_CONSECUTIVE = 0.10, 10, 3
RUN_TIMEOUT_S = 600.0
CONFLICT_WAIT_S = 60.0


def build_campaign_plan(matrix=MATRIX, missions=MISSIONS, seed=CAMPAIGN_SEED):
    """Replicate blocks: block r holds every (scenario, mission, arm) with r < reps, seeded shuffle per block."""
    out = []
    for r in range(max(matrix.values())):
        block = [bc.RunSpec(s, m, a, r) for s in sorted(matrix) if r < matrix[s] for m in missions
                 for a in bc.arms_for(s)]
        random.Random(seed * 1000 + r).shuffle(block)
        out.extend(block)
    return [dict(x.as_dict(), order=i, block=x.rep, domain_id=DOMAIN_BASE + i % DOMAIN_SPAN)
            for i, x in enumerate(out)]


def plan_sha(plan):
    return hashlib.sha256(json.dumps(plan, sort_keys=True).encode()).hexdigest()


def classify(run_dir, rc):
    """-> (class, info). class: valid | incomplete | infrastructure_failure | missing_evidence."""
    rp = os.path.join(run_dir, 'result.json')
    if not os.path.exists(rp):
        return 'missing_evidence', {'rc': rc, 'reason': 'no result.json'}
    ok, probs = bc.verify_manifest(run_dir)
    if not ok:
        return 'missing_evidence', {'rc': rc, 'reason': 'manifest: %s' % probs[:3]}
    res = json.load(open(rp))
    ap = os.path.join(run_dir, 'analysis.json')
    a = json.load(open(ap)) if os.path.exists(ap) else {}
    ev = res.get('evidence_status')
    # Task 13 fix 2: the graph gate comes from result.json (the harness's own check), not from analysis.json, and a
    # missing analysis is 'incomplete' (analysis_error), never an infrastructure failure.
    if 'graph_checks' in res:
        gchecks = res.get('graph_checks') or {}
        graph_ok = bool(gchecks) and all(gchecks.values())
    else:                                        # legacy records without the key: the analysis flag is all there is
        graph_ok = bool(a.get('graph_ok'))
    info = {'rc': rc, 'evidence': ev, 'cleanup_ok': (res.get('cleanup') or {}).get('ok'),
            'failures': res.get('failures', [])[:2], 'status': a.get('status'), 'success': a.get('success'),
            'contact': bool((a.get('clearance') or {}).get('contact')),
            'min_clearance_m': (a.get('clearance') or {}).get('min_clearance_m'),
            'false_stops': (a.get('stops') or {}).get('false_stop_count'),
            'exposure_m': (a.get('fault') or {}).get('fault_exposed_travel_m'),
            'masking_ok': a.get('masking_ok'), 'graph_ok': graph_ok,
            'mission_state': (res.get('goal') or {}).get('mission_state'),
            'attempts': (res.get('goal') or {}).get('attempts')}
    if not a:
        info['reason'] = 'analysis_error: %s' % res.get('analysis_error', 'analysis.json missing')
    if ev == 'infrastructure_failure' or not graph_ok:
        return 'infrastructure_failure', info
    if ev == 'complete' and a and a.get('masking_ok') is not False:
        return 'valid', info
    return 'incomplete', info


def halt_reason(rows):
    """rows: checkpoint rows so far (in order). Returns a halt reason or None."""
    if not rows:
        return None
    last = rows[-1]
    if last['class'] == 'missing_evidence':
        return 'missing evidence: %s %s' % (last['run_id'], last['info'].get('reason'))
    if last['info'].get('contact'):
        return 'safety: footprint contact in %s' % last['run_id']
    inv = [r for r in rows if r['class'] in ('incomplete', 'infrastructure_failure')]
    if len(rows) >= INVALID_MIN_RUNS and len(inv) > INVALID_FRACTION * len(rows):
        return 'invalid-run threshold: %d of %d' % (len(inv), len(rows))
    tail = rows[-INVALID_CONSECUTIVE:]
    if len(tail) == INVALID_CONSECUTIVE and all(r['class'] in ('incomplete', 'infrastructure_failure') for r in tail):
        return '%d consecutive invalid runs' % INVALID_CONSECUTIVE
    return None


def _read_rows(path):
    if not os.path.exists(path):
        return []
    return [json.loads(x) for x in open(path).read().splitlines() if x.strip()]


def _write_state(cdir, **kw):
    bc.dump_json(os.path.join(cdir, 'state.json'), dict(kw, updated_epoch=time.time()))


def default_runner(spec, runs_dir, timeout_s=RUN_TIMEOUT_S, stop_flag=None):
    """One frozen-harness run as a subprocess in its own session; bounded; returns the exit code (124 = timeout)."""
    cmd = ['ros2', 'run', 'rar_sim_bringup', 'rar_benchmark', 'run', '--scenario', spec['scenario'], '--mission',
           spec['mission'], '--arm', spec['arm'], '--rep', str(spec['rep']), '--out-root', runs_dir,
           '--domain-id', str(spec['domain_id'])]
    log = open(os.path.join(os.path.dirname(runs_dir), 'harness_stdout.log'), 'a')
    log.write('=== %s %s\n' % (time.strftime('%H:%M:%S'), spec['run_id']))
    log.flush()
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    end = time.monotonic() + timeout_s
    sent_int = False
    while p.poll() is None:
        if stop_flag and stop_flag.get('now') and not sent_int:
            os.killpg(p.pid, signal.SIGINT)          # the harness's finally: evidence, bounded cleanup, seal
            sent_int, end = True, min(end, time.monotonic() + 120.0)
        if time.monotonic() > end:
            break
        time.sleep(0.5)
    if p.poll() is None:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        p.wait(10)
        log.close()
        return 124
    log.close()
    return p.returncode


def default_conflicts():
    from rar_sim_bringup import enforcement_validation as ev
    procs = {pid: ' '.join(ev.cmdline(pid)) for pid in ev.scan_procs()}
    return bc.conflicting_processes(procs, own_pids=bc.ancestor_pids())


def run_campaign(cdir, runner=default_runner, conflicts=default_conflicts, plan=None, sleep=time.sleep,
                 max_runs=None):
    """Execute or resume the campaign in cdir. Returns the final state dict."""
    os.makedirs(cdir, exist_ok=True)
    runs_dir = os.path.join(cdir, 'runs')
    os.makedirs(runs_dir, exist_ok=True)
    plan_path = os.path.join(cdir, 'plan.json')
    custom = plan is not None
    plan = plan if plan is not None else build_campaign_plan()
    if os.path.exists(plan_path):
        saved = json.load(open(plan_path))
        if saved['sha256'] != plan_sha(plan):
            raise SystemExit('plan.json differs from the frozen plan; refusing to resume')
    else:
        bc.dump_json(plan_path, {'sha256': plan_sha(plan), 'runs': plan, 'matrix': 'custom' if custom else MATRIX})
    ck = os.path.join(cdir, 'checkpoint.jsonl')
    rows = _read_rows(ck)
    done = {r['run_id'] for r in rows}
    stop = {'now': False}

    def on_sigint(*_):
        stop['now'] = True
    old = signal.signal(signal.SIGINT, on_sigint)
    prog = open(os.path.join(cdir, 'progress.log'), 'a')
    state = {}
    try:
        reason = halt_reason(rows)
        n_started = 0
        for spec in plan:
            if reason:
                break
            rid = spec['run_id']
            if rid in done:
                continue
            if os.path.exists(os.path.join(cdir, 'STOP')) or stop['now']:
                reason = 'stopped by operator'
                break
            if max_runs is not None and n_started >= max_runs:
                reason = 'max_runs reached'
                break
            t_wait = time.monotonic()
            c = conflicts()
            while c and time.monotonic() - t_wait < CONFLICT_WAIT_S:
                sleep(5.0)
                c = conflicts()
            if c:
                reason = 'conflicting processes alive: %s' % c[:3]
                break
            run_dir = os.path.join(runs_dir, rid)
            t0 = time.monotonic()
            if os.path.exists(run_dir):           # attempted before (e.g. campaign crash): never re-run
                rc = None
            else:
                _write_state(cdir, phase='running', current=rid, completed=len(rows), total=len(plan))
                rc = runner(spec, runs_dir, stop_flag=stop)
                n_started += 1
            cls, info = classify(run_dir, rc)
            row = {'order': spec['order'], 'run_id': rid, 'class': cls, 'wall_s': round(time.monotonic() - t0, 1),
                   'info': info}
            rows.append(row)
            with open(ck, 'a') as f:
                f.write(json.dumps(row, default=str) + '\n')
            prog.write('%s %3d/%d %-14s %-22s ok=%s nav=%s exp=%s fs=%s %.0fs\n' % (
                time.strftime('%H:%M:%S'), len(rows), len(plan), rid, cls, info.get('cleanup_ok'),
                info.get('status'), info.get('exposure_m') and round(info['exposure_m'], 3), info.get('false_stops'),
                row['wall_s']))
            prog.flush()
            reason = halt_reason(rows)
            if stop['now'] and not reason:
                reason = 'stopped by operator (SIGINT)'
        counts = {}
        for r in rows:
            counts[r['class']] = counts.get(r['class'], 0) + 1
        finished = len(rows) == len(plan) and not reason
        state = {'phase': 'finished' if finished else 'halted', 'reason': reason, 'completed': len(rows),
                 'total': len(plan), 'counts': counts}
        _write_state(cdir, **state)
        prog.write('%s %s %s %s\n' % (time.strftime('%H:%M:%S'), state['phase'].upper(), reason or '', counts))
    finally:
        prog.close()
        signal.signal(signal.SIGINT, old)
    return state


def status(cdir):
    st = json.load(open(os.path.join(cdir, 'state.json'))) if os.path.exists(os.path.join(cdir, 'state.json')) else {}
    rows = _read_rows(os.path.join(cdir, 'checkpoint.jsonl'))
    print(json.dumps({k: st.get(k) for k in ('phase', 'reason', 'current', 'completed', 'total', 'counts')}))
    for r in rows[-5:]:
        print(r['run_id'], r['class'], r['info'].get('status'), r['wall_s'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('start', 'status'):
        sp = sub.add_parser(name)
        sp.add_argument('--campaign-dir', required=True)
        if name == 'start':
            sp.add_argument('--plan-file', help='Task 13: frozen plan JSON ({"runs": [...]}) instead of the V1 plan')
    sub.add_parser('plan').add_argument('--out')
    a = ap.parse_args(argv)
    if a.cmd == 'plan':
        p = build_campaign_plan()
        txt = json.dumps({'sha256': plan_sha(p), 'n': len(p), 'runs': p}, indent=1)
        if a.out:
            open(a.out, 'w').write(txt)
        else:
            print(txt)
        return 0
    if a.cmd == 'status':
        status(a.campaign_dir)
        return 0
    os.makedirs(a.campaign_dir, exist_ok=True)
    open(os.path.join(a.campaign_dir, 'campaign.pid'), 'w').write(str(os.getpid()))
    plan = None
    if a.plan_file:
        pf = json.load(open(a.plan_file))
        plan = pf['runs']
        if 'sha256' in pf and pf['sha256'] != plan_sha(plan):
            raise SystemExit('plan file sha256 does not match its runs')
    st = run_campaign(a.campaign_dir, plan=plan)
    print(json.dumps(st))
    return 0 if st.get('phase') == 'finished' else 1


if __name__ == '__main__':
    sys.exit(main())
