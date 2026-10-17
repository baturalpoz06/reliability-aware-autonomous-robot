"""Task 6.2 process-management helpers, with dummy processes only (no ROS graph, no Gazebo)."""

import os
import signal
import subprocess
import sys
import time

from rar_sim_bringup import sim_process as sp
from rar_sim_bringup import stability_probe as probe

MANAGER_ARGS = ['--ros-args', '-r', '__node:=lifecycle_manager_navigation']


def _dummy_group():
    """A process in its own group whose command line looks like the navigation lifecycle manager."""
    p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'] + MANAGER_ARGS, start_new_session=True)
    time.sleep(0.3)
    return p


def _log(tmp_path, last_line, age_s=10.0):
    t = time.time() - age_s
    lines = ['[lifecycle_manager-18] [INFO] [%.6f] [lifecycle_manager_navigation]: Managed nodes are active' % (t - 5),
             '[lifecycle_manager-18] [INFO] [%.6f] [lifecycle_manager_navigation]: Resetting managed nodes...' % t,
             '[lifecycle_manager-18] [INFO] [%.6f] [lifecycle_manager_navigation]: \x1b[34m\x1b[1m%s\x1b[0m\x1b[0m'
             % (t, last_line)]
    path = tmp_path / 'launch.log'
    path.write_text('\n'.join(lines) + '\n')
    return str(path)


def test_deadlocked_manager_is_ended_by_pid_only_in_the_diagnosed_state(tmp_path):
    p = _dummy_group()
    try:
        st = sp.end_deadlocked_lifecycle_manager(p.pid, _log(tmp_path, 'Deactivating velocity_smoother'),
                                                 'velocity_smoother')
        assert st['deadlock'] and st['pid'] == p.pid, st
        assert p.wait(timeout=5) == -signal.SIGKILL
    finally:
        if p.poll() is None:
            p.kill()


def test_no_action_when_the_manager_is_not_stuck_on_the_killed_node(tmp_path):
    p = _dummy_group()
    try:
        for last, node in (('Deactivating collision_monitor', 'velocity_smoother'),   # different node
                           ('Activating amcl', 'velocity_smoother')):                 # not a deactivation
            st = sp.end_deadlocked_lifecycle_manager(p.pid, _log(tmp_path, last), node)
            assert not st['deadlock'] and st['pid'] is None, st
        assert p.poll() is None, 'the process must not have been touched'
    finally:
        p.kill()
        p.wait()


def test_gz_stop_is_skipped_without_a_gz_server():
    p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'], start_new_session=True)
    try:
        r = sp.stop_gz_server(p.pid, dict(os.environ, GZ_PARTITION='rar_unit'))
        assert r == {'attempted': False, 'reason': 'no gz server in group'}
    finally:
        p.kill()
        p.wait()


def test_rtps_port_classification(monkeypatch, tmp_path):
    # domain 192: metatraffic multicast 55400, user multicast 55401, metatraffic unicast 55410 + 2i, user 55411 + 2i
    rows = ['  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode ref '
            'pointer drops']
    for port, drops in ((55400, 0), (55410, 7), (55412, 3), (55411, 2), (55401, 1), (40000, 5)):
        rows.append('  1: 00000000:%04X 00000000:0000 07 00000000:00000000 00:00000000 00000000  1000        0 1 2 '
                    '0000000000000000 %d' % (port, drops))
    f = tmp_path / 'udp'
    f.write_text('\n'.join(rows) + '\n')
    real_open = open
    monkeypatch.setattr('builtins.open', lambda path, *a, **k: real_open(str(f) if path == '/proc/net/udp' else path,
                                                                         *a, **k))
    assert probe.udp_socket_drops(192) == {'meta_unicast': 10, 'user_unicast': 2, 'user_multicast': 1, 'other': 5}
