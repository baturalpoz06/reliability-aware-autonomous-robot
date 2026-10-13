"""Owned, bounded lifetime for a simulation launch running in its own process group."""

import ctypes
import os
import signal
import subprocess
import time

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


class SimSession:
    """Start a command in a new session and guarantee the whole process group is stopped."""

    def __init__(self, cmd, env, log_path):
        self.cmd = cmd
        self.env = env
        self.log_path = log_path
        self.proc = None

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
        """SIGINT (lets ros2 launch shut down cleanly), then SIGTERM, then SIGKILL. Returns how it ended."""
        if self.proc is None:
            return 'not_started'
        if not self.group_alive():
            self.proc.poll()
            self._log.close()
            return 'already_exited'
        result = 'sigint'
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
        return result if not self.group_alive() else 'still_alive'


def leftover_sim_processes():
    """Command lines of running simulator servers started by this project's launch file.

    Anchored at the start of the command line so that unrelated processes that merely mention the world file
    name (for example a shell running a diagnostic command) are not reported.
    """
    out = subprocess.run(['pgrep', '-af', r'^gz sim -r -s -v3 \S*rar_world_'], capture_output=True, text=True)
    return [ln for ln in out.stdout.strip().splitlines() if ln]
