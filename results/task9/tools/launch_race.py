"""Task 9 micro-experiment (diagnostics): does a SIGINT that coincides with a child's own exit leave `ros2 launch`
stuck (class C3 / Task 8.3 startup_0)?

Each run starts `ros2 launch race.launch.py` in its own session (as SimSession does), waits for the `sleep` child,
and sends SIGINT to the whole process group (as SimSession.stop does) at `offset` seconds relative to the child's
expected exit (sleep start + t). Recorded: actual child exit time (1 ms polling), whether launch exits by itself
within 5 s of the SIGINT, whether the OnShutdown marker was written, whether launch logged the child's exit, and the
log. A stuck launch is ended with SIGTERM then SIGKILL to its own process group only (bounded), and recorded.

  python3 results/task9/tools/launch_race.py --n 150 --prefix t9r --out results/task9/stage3/race
"""

import argparse
import json
import os
import random
import signal
import subprocess
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def _alive(pid):
    try:
        with open('/proc/%d/stat' % pid) as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


def _group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def one(rid, out, t, offset, debug):
    log = os.path.join(out, 'launch_%s.log' % rid)
    marker = os.path.join(out, 'marker_%s.txt' % rid)
    cmd = ['ros2', 'launch'] + (['--debug'] if debug else []) + [os.path.join(HERE, 'race.launch.py'),
                                                                  't:=%s' % t, 'marker:=%s' % marker]
    with open(log, 'w') as lf:
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
    res = {'run_id': rid, 't': t, 'offset_s': offset, 'debug': debug, 'pgid': p.pid}
    child, t_seen = None, None
    deadline = time.monotonic() + 15
    while child is None and time.monotonic() < deadline:
        pids = subprocess.run(['pgrep', '-g', str(p.pid), '-x', 'sleep'], capture_output=True, text=True).stdout.split()
        if pids:
            child, t_seen = int(pids[0]), time.monotonic()
        else:
            time.sleep(0.002)
    if child is None:
        res['error'] = 'child not seen'
    else:
        target = t_seen + t + offset
        t_exit = None
        while time.monotonic() < target:
            if t_exit is None and not _alive(child):
                t_exit = time.monotonic()
            time.sleep(0.001)
        t_sig = time.monotonic()
        os.killpg(p.pid, signal.SIGINT)
        while t_exit is None and time.monotonic() < t_sig + 2:
            if not _alive(child):
                t_exit = time.monotonic()
            time.sleep(0.001)
        res['child_exit_minus_sigint_s'] = None if t_exit is None else round(t_exit - t_sig, 4)
        try:
            p.wait(timeout=5.0)
            res['launch_exit_after_sigint_s'] = round(time.monotonic() - t_sig, 3)
            res['stuck'] = False
        except subprocess.TimeoutExpired:
            res['stuck'] = True
            res['launch_threads'] = len(os.listdir('/proc/%d/task' % p.pid)) if os.path.exists('/proc/%d' % p.pid) else None
            for sig, w in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
                if not _group_alive(p.pid):
                    break
                os.killpg(p.pid, sig)
                res['forced'] = signal.Signals(sig).name
                try:
                    p.wait(timeout=w)
                except subprocess.TimeoutExpired:
                    pass
    res['returncode'] = p.poll()
    res['marker_written'] = os.path.exists(marker)
    txt = open(log, errors='replace').read()
    res['child_exit_logged'] = 'process has finished cleanly' in txt or 'process has died' in txt
    res['escalation_lines'] = txt.count('escalating to')
    res['user_interrupted'] = 'user interrupted' in txt
    with open(os.path.join(out, '%s.json' % rid), 'w') as f:
        json.dump(res, f, indent=1)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--n', type=int, required=True)
    ap.add_argument('--prefix', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--t', type=float, default=1.0)
    ap.add_argument('--window', type=float, default=0.05, help='offsets uniform in [-window, +window] s')
    ap.add_argument('--seed', type=int, default=9)
    ap.add_argument('--debug', action='store_true')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    rng = random.Random(a.seed)
    for i in range(a.n):
        rid = '%s_%03d' % (a.prefix, i + 1)
        if os.path.exists(os.path.join(a.out, rid + '.json')):
            raise SystemExit('refusing to overwrite existing run %s' % rid)
        r = one(rid, a.out, a.t, round(rng.uniform(-a.window, a.window), 4), a.debug)
        print('%s off=%+.3f exit-sig=%s stuck=%s marker=%s child_logged=%s esc=%d rc=%s %s' % (
            rid, r['offset_s'], r.get('child_exit_minus_sigint_s'), r.get('stuck'), r['marker_written'],
            r['child_exit_logged'], r['escalation_lines'], r['returncode'], r.get('forced', '')), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
