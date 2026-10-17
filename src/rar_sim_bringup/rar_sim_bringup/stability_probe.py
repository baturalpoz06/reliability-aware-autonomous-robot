"""Task 6.2: bounded start-up / shutdown stability probe (diagnostics, not a pass/fail experiment).

  nav2   launch nav2_headless, wait (bounded) for both Nav2 lifecycle managers, optionally SIGKILL a managed node
         (--crash velocity_smoother), then stop with SIGINT and classify the shutdown
  sim    launch sim_headless only, stay up a few seconds, stop with SIGINT

Per run it records: readiness time, every `failed to send response` warning, UDP counter deltas (/proc/net/snmp:
receive-buffer drops), load average samples, shutdown result and duration, escalation lines, leftovers, and (if
RAR_HANG_DIAG_DIR is set) the state and gdb backtraces of processes still alive after SIGINT.

  python3 -m rar_sim_bringup.stability_probe nav2 --n 10 --run-prefix s62_start --out results/task6_2/repro
"""

import argparse
import glob
import json
import os
import re
import signal
import subprocess
import tempfile
import threading
import time

KILL = {'velocity_smoother': 'nav2_velocity_smoother/velocity_smoother',
        'collision_monitor': 'nav2_collision_monitor/collision_monitor'}


def udp_counters():
    rows = [ln.split() for ln in open('/proc/net/snmp') if ln.startswith('Udp:')]
    return dict(zip(rows[0][1:], map(int, rows[1][1:])))


def udp_socket_drops(domain):
    """Per-socket drop counters from /proc/net/udp, classified by the RTPS well-known port of `domain`
    (PB 7400, DG 250, PG 2: metatraffic multicast PB+DG*d, metatraffic unicast PB+DG*d+10+PG*i,
    user multicast PB+DG*d+1, user unicast PB+DG*d+11+PG*i)."""
    base = 7400 + 250 * domain
    out = {}
    for ln in list(open('/proc/net/udp'))[1:]:
        f = ln.split()
        port, drops = int(f[1].split(':')[1], 16), int(f[-1])
        if drops == 0:
            continue
        off = port - base
        kind = ('meta_multicast' if off == 0 else 'user_multicast' if off == 1 else
                'meta_unicast' if off >= 10 and off % 2 == 0 and off < 250 else
                'user_unicast' if off >= 11 and off % 2 == 1 and off < 250 else 'other')
        out[kind] = out.get(kind, 0) + drops
    return out


def _delta(a, b):
    return {k: b[k] - a[k] for k in a if b[k] != a[k]}


def one(mode, rid, out, domain, model, crash, extra_args, ready_timeout, up_s):
    from ament_index_python.packages import get_package_share_directory
    from rar_sim_bringup import nav2_checks as nc
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import sim_env
    from rar_sim_bringup.sim_process import SimSession, end_deadlocked_lifecycle_manager, leftover_sim_processes
    share = get_package_share_directory('rar_sim_bringup')
    env = sim_env(domain, 'rar_s62_%s_%d' % (rid, os.getpid()))
    launch = 'nav2_headless.launch.py' if mode == 'nav2' else 'sim_headless.launch.py'
    cmd = ['ros2', 'launch', 'rar_sim_bringup', launch,
           'robot_sdf:=' + os.path.join(share, 'models', model)] + list(extra_args)
    log = os.path.join(out, 'launch_%s.log' % rid)
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    res = {'run_id': rid, 'mode': mode, 'model': model, 'crash': crash, 'cmd': cmd, 'domain_id': domain,
           'source': source_identity(), 'ld_preload': env.get('LD_PRELOAD'), 'loadavg_start': open('/proc/loadavg')
           .read().strip(), 'udp_start': udp_counters()}
    loads, stop_load = [], threading.Event()

    def sample():
        while not stop_load.is_set():
            loads.append((round(time.monotonic() - t0, 1), open('/proc/loadavg').read().split()[0]))
            stop_load.wait(1.0)
    sim = SimSession(cmd, env, log)
    t0 = time.monotonic()
    pgid = sim.start()
    threading.Thread(target=sample, daemon=True).start()
    need = 2 if mode == 'nav2' else 0
    marker = 'Managed nodes are active' if mode == 'nav2' else 'Entity creation successful'
    t_ready = None
    while time.monotonic() - t0 < ready_timeout:
        txt = open(log, errors='replace').read()
        if txt.count(marker) >= max(need, 1):
            t_ready = time.monotonic() - t0
            break
        time.sleep(0.2)
    res['ready_s'] = t_ready
    res['udp_at_ready'] = _delta(res['udp_start'], udp_counters())
    res['udp_socket_drops_at_ready'] = udp_socket_drops(domain)
    if t_ready is not None:
        time.sleep(up_s)
        if crash:
            pids = subprocess.run(['pgrep', '-g', str(pgid), '-f', KILL[crash]], capture_output=True,
                                  text=True).stdout.split()
            for p in pids:
                os.kill(int(p), signal.SIGKILL)
            res['killed'] = pids
            res['t_kill'] = time.monotonic() - t0
            time.sleep(8.0)              # past the lifecycle manager's 4 s heartbeat timeout and its reaction
    res['manager_cleanup'] = None
    if crash and t_ready is not None and os.environ.get('RAR_PROBE_MANAGER_CLEANUP') == '1':
        res['manager_cleanup'] = end_deadlocked_lifecycle_manager(pgid, log, crash)
    t_stop = time.monotonic()
    res['t_sigint'] = t_stop - t0
    res['stop_result'] = sim.stop(sigint_timeout=40.0)
    res['stop_wall_s'] = time.monotonic() - t_stop
    res['gz_stop'] = sim.gz_stop
    stop_load.set()
    time.sleep(0.5)
    lines = [nc.ANSI.sub('', ln) for ln in open(log, errors='replace')]
    res['change_state_drops'] = [ln.strip()[:220] for ln in lines if 'failed to send response' in ln]
    res['managers_active'] = sum(1 for ln in lines if 'Managed nodes are active' in ln)
    stuck = [ln for ln in lines if 'lifecycle_manager' in ln and re.search(r'\]: (Configuring|Activating) ', ln)]
    res['last_manager_transition'] = [ln.strip()[:200] for ln in stuck[-2:]]
    res['shutdown'] = nc.classify_launch_log(lines, expected_kill=(crash,) if crash else ())
    mc = res['manager_cleanup']
    if mc and mc.get('deadlock'):        # the deliberately ended manager is recorded, not an unexpected exit
        res['shutdown']['unexpected_exits'] = [d for d in res['shutdown']['unexpected_exits'] if d['pid'] != mc['pid']]
    res['escalations'] = sorted({re.sub(r'\[ERROR\] \[([a-z_]+)-\d+\].*?after receiving \'(\w+)\'.*', r'\1 \2',
                                        ln.strip()) for ln in res['shutdown']['hang_lines']})
    res['leftovers'] = leftover_sim_processes()
    res['stray_worlds'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
    res['udp_total'] = _delta(res['udp_start'], udp_counters())
    res['loadavg_samples'] = loads
    diag = os.environ.get('RAR_HANG_DIAG_DIR')
    hang = os.path.join(diag, 'hang_launch_%s.txt' % rid) if diag else None
    res['hang_diag'] = hang if hang and os.path.exists(hang) else None
    with open(os.path.join(out, '%s.json' % rid), 'w') as f:
        json.dump(res, f, indent=1, default=str)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['nav2', 'sim'])
    ap.add_argument('--n', type=int, default=1)
    ap.add_argument('--run-prefix', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--domain-id', type=int, default=190)
    ap.add_argument('--model', default='turtlebot3_waffle_rar.sdf.xacro')
    ap.add_argument('--crash', choices=sorted(KILL))
    ap.add_argument('--ready-timeout', type=float, default=60.0)
    ap.add_argument('--up', type=float, default=3.0, help='seconds up after readiness before crash/stop')
    ap.add_argument('--launch-arg', action='append', default=[], help='extra name:=value for ros2 launch')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    summary = []
    for i in range(a.n):
        rid = '%s_%02d' % (a.run_prefix, i + 1)
        if os.path.exists(os.path.join(a.out, rid + '.json')):
            raise SystemExit('refusing to overwrite existing run %s' % rid)
        r = one(a.mode, rid, a.out, a.domain_id, a.model, a.crash, a.launch_arg, a.ready_timeout, a.up)
        line = '%s ready=%s mgr=%d drops=%d stop=%s %.1fs esc=%s unexp=%s gz=%s mgrkill=%s udp=%s left=%d hang=%s' % (
            rid, None if r['ready_s'] is None else round(r['ready_s'], 1), r['managers_active'],
            len(r['change_state_drops']), r['stop_result'], r['stop_wall_s'], r['escalations'],
            [(d['exe'], d['code']) for d in r['shutdown']['unexpected_exits']], r['gz_stop'],
            bool(r['manager_cleanup'] and r['manager_cleanup'].get('deadlock')), r['udp_total'].get('RcvbufErrors'),
            len(r['leftovers']), bool(r['hang_diag']))
        print(line, flush=True)
        summary.append(line)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
