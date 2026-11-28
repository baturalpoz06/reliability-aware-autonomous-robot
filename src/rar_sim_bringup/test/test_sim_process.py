"""SimSession ownership: children must not outlive a crashed or killed parent."""

import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest

from rar_sim_bringup.sim_process import SimSession


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def test_child_is_terminated_when_parent_is_sigkilled(tmp_path):
    script = textwrap.dedent('''
        import os, signal, sys
        from rar_sim_bringup.sim_process import SimSession
        s = SimSession(['sleep', '60'], dict(os.environ), sys.argv[1])
        print(s.start(), flush=True)
        os.kill(os.getpid(), signal.SIGKILL)   # simulates a native abort that cannot be caught
    ''')
    cp = subprocess.run([sys.executable, '-c', script, str(tmp_path / 'log.txt')], capture_output=True, text=True,
                        timeout=30)
    assert cp.returncode == -signal.SIGKILL
    pid = int(cp.stdout.strip())
    deadline = time.monotonic() + 5.0
    while _alive(pid) and time.monotonic() < deadline:
        time.sleep(0.1)
    if _alive(pid):
        os.killpg(pid, signal.SIGKILL)  # do not leave the test's own child behind, then report the defect
        pytest.fail('child %d survived its parent' % pid)


def test_stop_reports_how_the_group_ended(tmp_path):
    s = SimSession(['sleep', '60'], dict(os.environ), str(tmp_path / 'a.log'))
    s.start()
    assert s.group_alive()
    assert s.stop() == 'sigint'
    assert not s.group_alive()
    done = SimSession(['true'], dict(os.environ), str(tmp_path / 'b.log'))
    done.start()
    done.proc.wait()
    time.sleep(0.2)
    assert done.stop() == 'already_exited'


def test_stop_escalates_when_sigint_is_ignored(tmp_path):
    s = SimSession([sys.executable, '-c', 'import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); '
                    'time.sleep(60)'], dict(os.environ), str(tmp_path / 'c.log'))
    s.start()
    time.sleep(0.5)
    assert s.stop(sigint_timeout=1.0, sigterm_timeout=2.0) == 'sigterm'
    assert not s.group_alive()


def test_zombie_leader_with_live_threads_is_still_running():
    """Task 9: a thread-group leader in state Z whose other threads still run has not exited (the gz server is in that
    state at the end of every service stop); a zombie without other threads has exited and only awaits reaping."""
    from rar_sim_bringup.sim_process import _running
    exiting = subprocess.Popen([sys.executable, '-c', 'import ctypes, threading, time; '
                                'threading.Thread(target=time.sleep, args=(1.5,)).start(); '
                                'ctypes.CDLL(None).pthread_exit(None)'])
    unreaped = subprocess.Popen(['true'])
    try:
        time.sleep(0.5)
        with open('/proc/%d/stat' % exiting.pid) as f:
            assert f.read().rsplit(')', 1)[1].split()[0] == 'Z'
        assert _running(exiting.pid)
        assert not _running(unreaped.pid)        # zombie, not yet reaped by us, no other threads
        exiting.wait(timeout=5)
        assert not _running(exiting.pid)
    finally:
        for p in (exiting, unreaped):
            p.kill()
            p.wait()


def test_stop_reports_escalation_by_launch(tmp_path):
    """Task 9: if ros2 launch escalated a child during the stop, the group may still end inside the SIGINT window;
    that is reported as 'escalated', never as 'sigint'."""
    script = textwrap.dedent('''
        import signal, sys, time
        def on_int(*_):
            print("[ERROR] [gz-1]: process[gz-1] failed to terminate '5' seconds after receiving 'SIGINT', "
                  "escalating to 'SIGTERM'", flush=True)
            sys.exit(0)
        signal.signal(signal.SIGINT, on_int)
        print("[ERROR] [old-1]: process[old-1] failed to terminate, escalating to 'SIGTERM' (before the stop)",
              flush=True)
        time.sleep(60)
    ''')
    s = SimSession([sys.executable, '-c', script], dict(os.environ), str(tmp_path / 'd.log'))
    s.start()
    time.sleep(0.5)
    assert s.stop() == 'escalated'
    assert len(s.escalations) == 1 and 'gz-1' in s.escalations[0]   # lines before the stop are not counted
    quiet = SimSession(['sleep', '60'], dict(os.environ), str(tmp_path / 'e.log'))
    quiet.start()
    assert quiet.stop() == 'sigint' and quiet.escalations == []


def test_leftover_detector_ignores_mentions_and_finds_real_servers(tmp_path):
    from rar_sim_bringup.sim_process import leftover_sim_processes
    assert leftover_sim_processes() == []
    decoy = subprocess.Popen(['bash', '-c', 'sleep 30 # gz sim -r -s -v3 /tmp/rar_world_decoy.sdf'])
    real = subprocess.Popen(['bash', '-c', 'exec -a "gz sim -r -s -v3 /tmp/rar_world_fake.sdf" sleep 30'])
    try:
        time.sleep(0.5)
        found = leftover_sim_processes()
        assert len(found) == 1 and 'rar_world_fake' in found[0], found
    finally:
        for p in (decoy, real):
            p.kill()
            p.wait()
