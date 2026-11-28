"""Task 9 shutdown probe (diagnostics; evidence code outside src/, not part of the source fingerprint).

Starts one bounded launch with the project's own helpers (scenario_probe.sim_env, sim_process.SimSession), waits for
readiness, then stops it with the unchanged SimSession.stop while an external sampler records every 50 ms:
  - every process in the run's process group: state, ppid, comm, thread count;
  - the gz server's threads: tid, comm, state, wchan;
  - the arrival time of every new launch-log line.
Afterwards it records the harness result, gz_stop, ros2 launch's exit code, leftovers identified by the run's unique
GZ_PARTITION, new world files and /dev/shm deltas.

  cells: M0 gz server only (no ros2 launch), M1 sim_headless, M2 nav2_headless
  python3 results/task9/tools/shutdown_probe.py M1 --n 5 --prefix t9d_m1 --out results/task9/stage3/m1 --domain 201
"""

import argparse
import glob
import json
import os
import re
import subprocess
import tempfile
import threading
import time

ANSI = re.compile(r'\x1b\[[0-9;]*m')
SHIM = os.path.join(os.path.dirname(__file__), '..', '..', 'task6_2', 'tools', 'ptrace_any.so')


def _read(path):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return None


def proc_info(pid):
    st = _read('/proc/%s/stat' % pid)
    if st is None:
        return None
    head, tail = st.rsplit(')', 1)
    f = tail.split()
    status = _read('/proc/%s/status' % pid) or ''
    thr = re.search(r'^Threads:\s+(\d+)', status, re.M)
    return {'state': f[0], 'ppid': int(f[1]), 'pgid': int(f[2]), 'comm': head.split('(', 1)[1],
            'threads': int(thr.group(1)) if thr else None}


def thread_info(pid):
    out = {}
    for tdir in glob.glob('/proc/%s/task/*' % pid):
        st = _read(tdir + '/stat')
        if st is None:
            continue
        head, tail = st.rsplit(')', 1)
        out[os.path.basename(tdir)] = '%s %s %s' % (head.split('(', 1)[1], tail.split()[0],
                                                     (_read(tdir + '/wchan') or '?').strip())
    return out


def partition_processes(partition):
    """PIDs whose environment carries this run's unique GZ_PARTITION (positive identification)."""
    key = ('GZ_PARTITION=%s' % partition).encode()
    pids = []
    for d in glob.glob('/proc/[0-9]*'):
        try:
            with open(d + '/environ', 'rb') as f:
                if key in f.read().split(b'\0'):
                    pids.append(int(os.path.basename(d)))
        except OSError:
            continue
    return sorted(pids)


class Sampler(threading.Thread):
    def __init__(self, pgid, log_path, t0, period=0.05, limit_s=90.0, stall_s=None, stall_path=None, env=None):
        super().__init__(daemon=True)
        self.env = env
        self.pgid, self.log_path, self.t0, self.period, self.limit_s = pgid, log_path, t0, period, limit_s
        self.stall_s, self.stall_path, self.stall_captured = stall_s, stall_path, None
        self.events, self.lines, self.done = [], [], threading.Event()
        self._last, self._last_thr, self._gz = {}, {}, None
        self._pos = os.path.getsize(log_path)

    def _stall_capture(self, pid):
        """gz still running (leader not a zombie) `stall_s` after the service stop began, i.e. before the harness
        gives up on the service and sends SIGINT: record thread states and, where ptrace is permitted (shim),
        gdb backtraces, so the state is not contaminated by the signal path."""
        info = proc_info(pid)
        if info is None or info['state'] == 'Z':
            return
        with open(self.stall_path, 'w') as f:
            f.write('t=%.3f pid %s %s\n' % (self._t(), pid, info))
            for tid, v in sorted(thread_info(pid).items()):
                f.write('%s %s\n' % (tid, v))
            f.flush()
            try:
                out = subprocess.run(['gdb', '-p', str(pid), '-batch', '-nx', '-ex', 'set pagination off',
                                      '-ex', 'thread apply all bt 25'], capture_output=True, text=True,
                                     timeout=25).stdout
            except subprocess.TimeoutExpired:
                out = '(gdb timed out)'
            f.write('\n==== gdb\n' + out)
            f.write('\n==== sim time during stall (two /stats samples, 1 s apart)\n')
            for _ in range(2):
                try:
                    st = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/stats'], env=self.env,
                                        capture_output=True, text=True, timeout=3).stdout
                    m = re.search(r'sim_time \{\s*sec: (\d+)(?:\s*nsec: (\d+))?', st)
                    f.write('t=%.3f %s\n' % (self._t(), m.group(0).replace('\n', ' ') if m else 'no /stats message'))
                except subprocess.TimeoutExpired:
                    f.write('t=%.3f no /stats message within 3 s\n' % self._t())
                time.sleep(1.0)
        self.stall_captured = self._t()

    def _t(self):
        return round(time.monotonic() - self.t0, 3)

    def _tail(self):
        with open(self.log_path, errors='replace') as f:
            f.seek(self._pos)
            data = f.read()
            self._pos = f.tell()
        for ln in data.splitlines():
            self.lines.append((self._t(), ANSI.sub('', ln)[:220]))

    def run(self):
        while not self.done.is_set() and time.monotonic() - self.t0 < self.limit_s:
            pids = subprocess.run(['pgrep', '-g', str(self.pgid)], capture_output=True, text=True).stdout.split()
            seen = set()
            for p in pids:
                info = proc_info(p)
                if info is None:
                    continue
                seen.add(p)
                key = (info['state'], info['threads'])
                if self._last.get(p) != key:
                    self.events.append((self._t(), int(p), 'proc', info))
                    self._last[p] = key
                if info['comm'] in ('ruby', 'gz') or (self._gz == p):
                    self._gz = p
                    thr = thread_info(p)
                    if thr != self._last_thr:
                        changed = {k: v for k, v in thr.items() if self._last_thr.get(k) != v}
                        gone = sorted(set(self._last_thr) - set(thr))
                        self.events.append((self._t(), int(p), 'gz_threads', {'n': len(thr), 'changed': changed,
                                                                              'gone': gone}))
                        self._last_thr = thr
            for p in set(self._last) - seen:
                self.events.append((self._t(), int(p), 'proc_gone', None))
                del self._last[p]
            self._tail()
            if (self.stall_s is not None and self.stall_captured is None and self._gz is not None
                    and time.monotonic() - self.t0 >= self.stall_s):
                self._stall_capture(self._gz)
                self.stall_captured = self.stall_captured or -1
            if not pids:
                self.events.append((self._t(), None, 'group_empty', None))
                break
            time.sleep(self.period)
        self._tail()


def pause_world(env, timeout=5.0):
    """A/B arm 'pause' (Task 9 amendment 1): pause the world through /world/default/control before the stop."""
    import shutil
    gz = shutil.which('gz', path=env.get('PATH'))
    t = time.monotonic()
    try:
        cp = subprocess.run([gz, 'service', '-s', '/world/default/control', '--reqtype', 'gz.msgs.WorldControl',
                             '--reptype', 'gz.msgs.Boolean', '--timeout', str(int(timeout * 1000)),
                             '--req', 'pause: true'], env=env, capture_output=True, text=True, timeout=timeout + 2)
        reply = cp.stdout.strip()[:80]
    except subprocess.TimeoutExpired:
        reply = 'timeout'
    return {'reply': reply, 'seconds': round(time.monotonic() - t, 3)}


def one(cell, rid, out, domain, up_s, ready_timeout, shim, launch_debug=False, arm='control', robot_sdf=None):
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    from ament_index_python.packages import get_package_share_directory
    partition = 'rar_t9_%s_%d' % (rid, os.getpid())
    env = sim_env(domain, partition)
    if shim:
        env['LD_PRELOAD'] = os.path.abspath(SHIM)
    log = os.path.join(out, 'launch_%s.log' % rid)
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    shm_before = set(glob.glob('/dev/shm/fastrtps_*'))
    world = None
    if cell == 'M0':
        tb3 = get_package_share_directory('nav2_minimal_tb3_sim')
        # same resource paths as sim_headless.launch.py (t9d_m0_01..06 lacked them: world failed to load, invalid)
        env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
            [x for x in (env.get('GZ_SIM_RESOURCE_PATH'), os.path.join(tb3, 'models'), os.path.dirname(tb3)) if x])
        fd, world = tempfile.mkstemp(prefix='rar_world_', suffix='.sdf')
        os.close(fd)
        subprocess.run(['xacro', '-o', world, 'headless:=true', os.path.join(tb3, 'worlds', 'tb3_sandbox.sdf.xacro')],
                       check=True, env=env)
        cmd, marker, need = ['gz', 'sim', '-r', '-s', '-v3', world], 'Server control service', 1  # t9d_m0b used 'Serving full state', never printed headless
    elif cell == 'M1':
        cmd, marker, need = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py'], \
            'Entity creation successful', 1
    else:
        cmd, marker, need = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py'], \
            'Managed nodes are active', 2
    if robot_sdf and cmd[0] == 'ros2':
        cmd.append('robot_sdf:=' + os.path.join(get_package_share_directory('rar_sim_bringup'), 'models', robot_sdf))
    if launch_debug and cmd[0] == 'ros2':
        cmd.insert(2, '--debug')
    res = {'run_id': rid, 'cell': cell, 'cmd': cmd, 'domain_id': domain, 'partition': partition,
           'arm': arm, 'shim': bool(shim), 'launch_debug': bool(launch_debug), 'source': source_identity(), 'loadavg_start': open('/proc/loadavg').read().strip(),
           'started': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    sim = SimSession(cmd, env, log)
    t_launch = time.monotonic()
    pgid = sim.start()
    res['pgid'] = pgid
    t_ready = None
    while time.monotonic() - t_launch < ready_timeout:
        if cell == 'M0':
            # Amendment 5: a directly started gz server's stdout to a file did not show its readiness line while gz
            # ran (likely block-buffered), so M0 readiness is a received /stats message (the server is stepping).
            try:
                st = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/stats'], env=env, capture_output=True,
                                    text=True, timeout=2).stdout
            except subprocess.TimeoutExpired:
                st = ''
            if 'sim_time' in st:
                t_ready = time.monotonic() - t_launch
                break
        elif (open(log, errors='replace').read().count(marker)) >= need:
            t_ready = time.monotonic() - t_launch
            break
        time.sleep(0.2)
    res['ready_s'] = t_ready
    if t_ready is not None:
        time.sleep(up_s)
    res['group_before_stop'] = {p: proc_info(p) for p in
                                subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True).stdout.split()}
    try:   # validates the stall-time /stats check on a running simulation
        st = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/stats'], env=env, capture_output=True, text=True,
                            timeout=3).stdout
        m = re.search(r'sim_time \{\s*sec: (\d+)', st)
        res['stats_before_stop'] = m.group(0).replace('\n', ' ') if m else 'no /stats message'
    except subprocess.TimeoutExpired:
        res['stats_before_stop'] = 'no /stats message within 3 s'
    res['pause'] = pause_world(env) if arm == 'pause' else None
    t0 = time.monotonic()
    sampler = Sampler(pgid, log, t0, stall_s=3.0, stall_path=os.path.join(out, 'stall_%s.txt' % rid),
                      env=env)
    sampler.start()
    res['stop_result'] = sim.stop()
    res['stop_wall_s'] = round(time.monotonic() - t0, 3)
    res['gz_stop'] = sim.gz_stop
    res['launch_returncode'] = sim.proc.returncode
    sampler.join(timeout=30.0)
    sampler.done.set()
    time.sleep(0.5)
    if world and os.path.exists(world):
        os.remove(world)
    res['stall_capture_t'] = sampler.stall_captured
    res['events'] = sampler.events
    res['log_lines_during_stop'] = sampler.lines
    res['escalations'] = [ln for _, ln in sampler.lines if 'escalating to' in ln]
    res['partition_leftovers'] = partition_processes(partition)
    res['leftover_gz_servers'] = leftover_sim_processes()
    res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
                                    - worlds_before)
    res['shm_new'] = len(set(glob.glob('/dev/shm/fastrtps_*')) - shm_before)
    with open(os.path.join(out, '%s.json' % rid), 'w') as f:
        json.dump(res, f, indent=1, default=str)
    return res


def summary(r):
    ev = r['events']
    gz = r['gz_stop'] or {}
    lead_z = next((t for t, p, k, i in ev if k == 'proc' and i and i['comm'] in ('ruby', 'gz') and i['state'] == 'Z'),
                  None)
    gz_pid = next((p for t, p, k, i in ev if k == 'proc' and i and i['comm'] in ('ruby', 'gz')), None)
    gz_gone = next((t for t, p, k, i in ev if k == 'proc_gone' and p == gz_pid), None)
    gz_log = next((t for t, ln in r['log_lines_during_stop'] if re.search(r'\[gz-\d+\]: process has', ln)), None)
    sigint = next((t for t, ln in r['log_lines_during_stop'] if 'user interrupted' in ln), None)
    return ('%s ready=%s stop=%s %.2fs rc=%s gz_reply=%s gz_exited=%s gz_s=%s leaderZ=%s gz_gone=%s gz_log=%s sigint=%s '
            'esc=%d left=%d worlds=%d shm=%d stall=%s' % (
                r['run_id'], None if r['ready_s'] is None else round(r['ready_s'], 1), r['stop_result'],
                r['stop_wall_s'], r['launch_returncode'], gz.get('reply'), gz.get('exited'), gz.get('seconds'), lead_z,
                gz_gone, gz_log, sigint, len(r['escalations']), len(r['partition_leftovers']),
                len(r['new_world_files']), r['shm_new'], r['stall_capture_t']))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cell', choices=['M0', 'M1', 'M2'])
    ap.add_argument('--n', type=int, default=1)
    ap.add_argument('--prefix', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--domain', type=int, required=True)
    ap.add_argument('--up', type=float, default=3.0)
    ap.add_argument('--ready-timeout', type=float, default=90.0)
    ap.add_argument('--shim', action='store_true', help='inline LD_PRELOAD of the Task 6.2 ptrace shim (diagnostic)')
    ap.add_argument('--arm', choices=['control', 'pause', 'alternate'], default='control',
                    help="alternate: odd-numbered runs pause the world before the stop, even-numbered runs do not")
    ap.add_argument('--robot-sdf', help="model file name under rar_sim_bringup/models (default: the launch default)")
    ap.add_argument('--launch-debug', action='store_true', help='ros2 launch --debug (event-processing log)')
    a = ap.parse_args(argv)
    if not 0 <= a.domain <= 232:
        raise SystemExit('invalid ROS domain id %d' % a.domain)
    os.makedirs(a.out, exist_ok=True)
    for i in range(a.n):
        rid = '%s_%02d' % (a.prefix, i + 1)
        if os.path.exists(os.path.join(a.out, rid + '.json')):
            raise SystemExit('refusing to overwrite existing run %s' % rid)
        arm = a.arm if a.arm != 'alternate' else ('pause' if i % 2 == 0 else 'control')
        r = one(a.cell, rid, a.out, a.domain, a.up, a.ready_timeout, a.shim, a.launch_debug, arm, a.robot_sdf)
        print(arm, r['pause'], summary(r), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
