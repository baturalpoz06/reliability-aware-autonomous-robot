"""Owned, bounded lifetime for a simulation launch running in its own process group."""

import ctypes
import glob
import os
import re
import shutil
import signal
import subprocess
import threading
import time

GZ_SERVER_PATTERN = r'^gz sim .*-s'
GZ_STOP_TIMEOUT = 10.0   # s (wall): service call plus server exit; normal exits take ~1 s

PR_SET_PDEATHSIG = 1


_LIBC = ctypes.CDLL('libc.so.6', use_errno=True)  # loaded in the parent: not safe to dlopen after fork


def _die_with_parent_hook(parent_pid):
    """Pre-exec hook factory: SIGINT the launch process if its parent dies (crash, abort, SIGKILL).

    PR_SET_PDEATHSIG is tied to the forking *thread* of the parent, reaches only the direct child (ros2 launch,
    which then stops its own children on SIGINT), and is lost if the parent died before the call, hence the
    getppid() re-check. SIGINT is reset to its default disposition so an inherited SIG_IGN (background job)
    cannot turn it into a no-op.
    """
    def hook():
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        _LIBC.prctl(PR_SET_PDEATHSIG, signal.SIGINT)
        if os.getppid() != parent_pid:
            os.kill(os.getpid(), signal.SIGINT)
    return hook


def capture_group_state(pgid, out_path, gdb=True, gdb_timeout=20.0):
    """Record ps, per-thread kernel states and (if gdb can attach) thread backtraces of every process still alive in
    the group. gdb attaches only where ptrace is permitted (kernel.yama.ptrace_scope=1 allows it only for processes
    that opted in, e.g. via the Task 6.2 diagnostic LD_PRELOAD shim); failures are recorded, not raised."""
    alive = [p for p in subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True).stdout.split()
             if p != str(pgid)]
    with open(out_path, 'w') as f:
        f.write(subprocess.run(['ps', '-o', 'pid,ppid,stat,wchan:32,etime,args', '-g', str(pgid)],
                               capture_output=True, text=True).stdout)
        for pid in alive:
            f.write('\n== pid %s: %s\n' % (pid, open('/proc/%s/cmdline' % pid, 'rb').read().replace(b'\0', b' ')
                                           .decode(errors='replace')[:300] if os.path.exists('/proc/' + pid) else ''))
            states = {}
            for tdir in glob.glob('/proc/%s/task/*' % pid):
                try:
                    st = open(tdir + '/stat').read().rsplit(')', 1)[1].split()[0]
                    wch = open(tdir + '/wchan').read().strip() if os.path.exists(tdir + '/wchan') else '?'
                except OSError:
                    continue
                states['%s %s' % (st, wch)] = states.get('%s %s' % (st, wch), 0) + 1
            f.write('thread states: %s\n' % states)
        f.flush()
        if not gdb:
            return alive
        procs = {pid: subprocess.Popen(['gdb', '-p', pid, '-batch', '-nx', '-ex', 'set pagination off',
                                        '-ex', 'thread apply all bt 30'], stdout=subprocess.PIPE,
                                       stderr=subprocess.STDOUT, text=True) for pid in alive}
        for pid, pr in procs.items():
            try:
                out = pr.communicate(timeout=gdb_timeout)[0]
            except subprocess.TimeoutExpired:
                pr.kill()
                out = pr.communicate()[0] + '\n(gdb timed out)'
            f.write('\n==== gdb pid %s\n%s\n' % (pid, out))
    return alive


def _running(pid):
    """True until the process has fully exited. A zombie thread-group leader whose other threads still run is still
    exiting (Task 9: the gz server spends ~50-100 ms in that state at the end of every /server_control stop; counting it
    as exited made the harness signal gz, and ros2 launch, while gz was still exiting). A zombie leader without other
    threads has exited and only awaits reaping. It may exit between the checks (Task 8 suite: ProcessLookupError from
    /proc/<pid>/stat), which counts as not running."""
    try:
        with open('/proc/%s/stat' % pid) as f:
            if f.read().rsplit(')', 1)[1].split()[0] != 'Z':
                return True
        return any(tid != str(pid) for tid in os.listdir('/proc/%s/task' % pid))
    except OSError:
        return False


ESCALATION = re.compile(r"escalating to '|sending signal '(SIGTERM|SIGKILL)'")


def launch_escalations(log_path, offset):
    """Lines written to the launch log after `offset` in which ros2 launch escalated a child or sent it SIGTERM/SIGKILL.
    Task 9: such a stop used to be reported as 'sigint' although launch had SIGKILLed gz."""
    try:
        with open(log_path, errors='replace') as f:
            f.seek(offset)
            return [ln.strip()[:200] for ln in f if ESCALATION.search(ln)]
    except OSError:
        return []


def stop_gz_server(pgid, env, timeout=GZ_STOP_TIMEOUT):
    """Stop the group's Gazebo server through its /server_control service ({stop: true}) instead of a signal.

    Task 6.2: gz-sim runs its shutdown (it joins the sensors render thread) inside the SIGINT handler. When the signal
    interrupts the simulation thread inside malloc, the render thread's free() then waits forever for the malloc lock
    held by the interrupted thread (captured backtraces, results/task6_2). The service runs the same shutdown in normal
    thread context. Returns a dict describing what happened; never raises."""
    pids = subprocess.run(['pgrep', '-g', str(pgid), '-f', GZ_SERVER_PATTERN], capture_output=True,
                          text=True).stdout.split()
    if not pids:
        return {'attempted': False, 'reason': 'no gz server in group'}
    gz = shutil.which('gz', path=env.get('PATH'))
    if gz is None or not env.get('GZ_PARTITION'):
        return {'attempted': False, 'reason': 'gz CLI or GZ_PARTITION unavailable'}
    t0 = time.monotonic()
    try:
        cp = subprocess.run([gz, 'service', '-s', '/server_control', '--reqtype', 'gz.msgs.ServerControl',
                             '--reptype', 'gz.msgs.Boolean', '--timeout', str(int(timeout * 500)),
                             '--req', 'stop: true'], env=env, capture_output=True, text=True, timeout=timeout)
        reply = cp.stdout.strip()
    except subprocess.TimeoutExpired:
        reply = 'timeout'
    while time.monotonic() - t0 < timeout and any(_running(p) for p in pids):
        time.sleep(0.1)
    alive = [p for p in pids if _running(p)]
    return {'attempted': True, 'reply': reply[:80], 'exited': not alive, 'seconds': round(time.monotonic() - t0, 2)}


def end_deadlocked_lifecycle_manager(pgid, log_path, killed_node, manager='lifecycle_manager_navigation',
                                    min_wait_s=2.0):
    """Failure-injection shutdown only (Task 6.2). After a managed Nav2 node was SIGKILLed on purpose, Nav2 1.3.13's
    lifecycle manager calls change_state on the dead node from its bond timer without a timeout; on SIGINT its
    onRclPreshutdown joins that thread, so it never exits (gdb backtraces in results/task6_2). If the launch log shows
    exactly that state (the manager's last transition is 'Deactivating <killed_node>', at least `min_wait_s` old), the
    manager is SIGKILLed before the normal SIGINT shutdown and that is returned for the record. Otherwise nothing is
    done. Never used for a normal shutdown."""
    import re
    ansi = re.compile(r'\x1b\[[0-9;]*m')
    lines = [ansi.sub('', ln) for ln in open(log_path, errors='replace')]
    mine = [ln for ln in lines if '[%s]:' % manager in ln]
    last = next((ln for ln in reversed(mine) if re.search(r'\]: (Configuring|Activating|Deactivating|Cleaning up|'
                                                         r'Shutting down|Resetting) ', ln)), None)
    state = {'manager': manager, 'killed_node': killed_node, 'last_transition': last.strip()[:200] if last else None,
             'deadlock': False, 'pid': None}
    if last is None or not last.rstrip().endswith('Deactivating %s' % killed_node):
        return state
    m = re.search(r'\[(\d+\.\d+)\]', last)
    if m and time.time() - float(m.group(1)) < min_wait_s:
        time.sleep(min_wait_s - (time.time() - float(m.group(1))))
    pids = subprocess.run(['pgrep', '-g', str(pgid), '-f', '__node:=%s' % manager], capture_output=True,
                          text=True).stdout.split()
    if len(pids) != 1:
        state['reason'] = 'expected exactly one %s process, found %s' % (manager, pids)
        return state
    state.update(deadlock=True, pid=int(pids[0]))
    os.kill(int(pids[0]), signal.SIGKILL)
    return state


class SimSession:
    """Start a command in a new session and guarantee the whole process group is stopped."""

    def __init__(self, cmd, env, log_path):
        self.cmd = cmd
        self.env = env
        self.log_path = log_path
        self.proc = None
        self.gz_stop = None
        self.escalations = []

    def start(self):
        self._log = open(self.log_path, 'w')
        self.proc = subprocess.Popen(self.cmd, env=self.env, stdout=self._log, stderr=subprocess.STDOUT,
                                     start_new_session=True,
                                     preexec_fn=_die_with_parent_hook(os.getpid()))
        return self.proc.pid

    def group_alive(self):
        if self.proc is None:
            return False
        try:
            os.killpg(self.proc.pid, 0)
            return True
        except ProcessLookupError:
            return False

    def stop(self, sigint_timeout=15.0, sigterm_timeout=5.0):
        """SIGINT (lets ros2 launch shut down cleanly), then SIGTERM, then SIGKILL. Returns how it ended: 'sigint',
        'sigterm', 'sigkill' (the harness's last signal), 'still_alive', or 'escalated' when the group ended within the
        SIGINT window but ros2 launch itself escalated a child to SIGTERM/SIGKILL (Task 9; the lines are kept in
        self.escalations). Only 'sigint' is a shutdown without forced termination.

        Diagnostics (opt-in, Task 6.2): if RAR_HANG_DIAG_DIR is set, the state of every process still alive
        RAR_HANG_DIAG_DELAY s (default 2.5) after SIGINT is written there before any escalation."""
        if self.proc is None:
            return 'not_started'
        if not self.group_alive():
            self.proc.poll()
            self._log.close()
            return 'already_exited'
        log_offset = os.path.getsize(self.log_path)
        # Gazebo first, through its service (see stop_gz_server); everything else, and Gazebo if that failed, by SIGINT.
        self.gz_stop = stop_gz_server(self.proc.pid, self.env)
        result = 'sigint'
        diag_dir = os.environ.get('RAR_HANG_DIAG_DIR')
        if diag_dir:
            os.makedirs(diag_dir, exist_ok=True)
            delay = float(os.environ.get('RAR_HANG_DIAG_DELAY', '2.5'))
            name = os.path.join(diag_dir, 'hang_%s.txt' % os.path.splitext(os.path.basename(self.log_path))[0])

            def watch(pgid=self.proc.pid):
                time.sleep(delay)
                if self.group_alive() and [p for p in subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True,
                                                                     text=True).stdout.split() if p != str(pgid)]:
                    capture_group_state(pgid, name)
            self.diag_thread = threading.Thread(target=watch, daemon=True)
            self.diag_thread.start()
        for sig, timeout in ((signal.SIGINT, sigint_timeout), (signal.SIGTERM, sigterm_timeout),
                             (signal.SIGKILL, 2.0)):
            if not self.group_alive():
                break
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                break
            result = {signal.SIGINT: 'sigint', signal.SIGTERM: 'sigterm', signal.SIGKILL: 'sigkill'}[sig]
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and self.group_alive():
                self.proc.poll()
                time.sleep(0.2)
        self.proc.poll()
        self._log.close()
        if getattr(self, 'diag_thread', None) is not None:
            self.diag_thread.join(timeout=60.0)
        if self.group_alive():
            return 'still_alive'
        self.escalations = launch_escalations(self.log_path, log_offset)
        return 'escalated' if result == 'sigint' and self.escalations else result


def leftover_sim_processes():
    """Command lines of running simulator servers started by this project's launch file.

    Anchored at the start of the command line so that unrelated processes that merely mention the world file
    name (for example a shell running a diagnostic command) are not reported.
    """
    out = subprocess.run(['pgrep', '-af', r'^gz sim -r -s -v3 \S*rar_world_'], capture_output=True, text=True)
    return [ln for ln in out.stdout.strip().splitlines() if ln]
