"""Task 12C.4 evidence preservation: blocked shutdown simulated deterministically (no ROS, no Gazebo)."""

import json
import os
import subprocess
import threading
import time

import pytest

from rar_sim_bringup import benchmark_core as bc
from rar_sim_bringup import benchmark_harness as bh

BLOCK = threading.Event()             # never set: a call waiting on it blocks forever


def test_bounded_call_outcomes():
    t0 = time.monotonic()
    r = bc.bounded_call(lambda: BLOCK.wait(), 0.2)
    assert r['timed_out'] and not r['ok'] and time.monotonic() - t0 < 1.0
    assert bc.bounded_call(lambda: 7, 1.0) == {'ok': True, 'timed_out': False, 'error': None, 'value': 7,
                                               'elapsed_s': pytest.approx(0.0, abs=0.2)}
    e = bc.bounded_call(lambda: 1 / 0, 1.0)
    assert not e['ok'] and not e['timed_out'] and 'ZeroDivisionError' in e['error']


class HangingSim:
    """SimSession stand-in: a real process group (sleep) whose stop() blocks forever, like the 12C.3 teardown."""

    def __init__(self, run_dir):
        self.proc = subprocess.Popen(['sleep', '300'], start_new_session=True)
        self.escalations = ['[ERROR] launch escalated']
        self.run_dir = run_dir
        self.seen_at_stop = None

    def stop(self):
        self.seen_at_stop = sorted(os.listdir(self.run_dir))      # what is on disk when cleanup starts
        BLOCK.wait()


class HangingRecorder:
    def destroy(self):
        BLOCK.wait()


def good_run():
    res = {'spec': bc.RunSpec('R1', 'M1', 'proposed', 0).as_dict(), 'failures': [], 'stops': {}, 'events': [],
           'goal': {'accepted': True, 'accepted_sim': 5.0, 'accepted_wall': 100.0, 'result_sim': 18.2,
                    'result_wall': 113.2, 'status': 6}, 'onset_sim': 17.0, 'onset_wall': 112.0}
    series = {'gt': [[5.0, -2.0, -0.5, 0.0], [18.0, -1.0, -0.5, 0.0]], 'clock': [[100.0, 5.0], [113.0, 18.0]],
              'twist': {'smoothed': [[101.0, 6.0, 0.13, 0.0]]}}
    return res, series


def test_blocked_shutdown_preserves_and_seals_evidence(tmp_path):
    d = str(tmp_path)
    open(os.path.join(d, 'events.jsonl'), 'w').write('{"name": "gates_cleared"}\n')
    json.dump({'edges': []}, open(os.path.join(d, 'stream_relay_counts.json'), 'w'))
    res, series = good_run()
    sim = HangingSim(d)

    def ros_shutdown():
        raise RuntimeError('context already shut down')
    t0 = time.monotonic()
    out = bh.finalize(d, res, series, sim, HangingRecorder(), ros_shutdown, t0,
                      limits={'sim_stop': 0.3, 'recorder_destroy': 0.3, 'ros_shutdown': 0.3}, analyze=False)
    assert time.monotonic() - t0 < 6.0                                   # bounded despite two hanging calls
    assert sim.seen_at_stop == ['events.jsonl', 'result.json', 'series.json', 'stream_relay_counts.json']
    assert sim.proc.wait(5) == -9                                        # process group SIGKILLed
    c = out['cleanup']
    assert c['sim_stop']['timed_out'] and c['forced_kill'] == 'killed' and c['recorder_destroy']['timed_out']
    assert 'RuntimeError' in c['ros_shutdown']['error'] and c['ok'] is False and c['phase'] == 'done'
    assert out['stops']['sim'] == 'timeout' and out['escalations'] == ['[ERROR] launch escalated']
    assert out['evidence_status'] == 'complete' and out['infrastructure_problems']
    on_disk = json.load(open(os.path.join(d, 'result.json')))
    assert on_disk['cleanup']['ok'] is False and on_disk['evidence_status'] == 'complete'
    assert json.load(open(os.path.join(d, 'series.json'))) == series      # telemetry survived intact
    assert on_disk['relay_counts']['stream_relay_counts.json'] == {'edges': []}
    assert bc.verify_manifest(d) == (True, [])


def test_analysis_failure_does_not_prevent_sealing(tmp_path):
    d = str(tmp_path)
    res, series = good_run()

    class QuickSim:
        proc, escalations = None, []

        def stop(self):
            return 'sigint'
    out = bh.finalize(d, res, {}, QuickSim(), None, lambda: None, time.monotonic(), analyze=True)
    assert out['cleanup']['ok'] and out['stops']['sim'] == 'sigint'
    assert out['evidence_status'] == 'incomplete'                        # goal accepted but no telemetry
    assert 'analysis_error' in out or os.path.exists(os.path.join(d, 'analysis.json'))
    assert bc.verify_manifest(d) == (True, [])


def test_evidence_classification():
    res, series = good_run()
    assert bc.classify_evidence(res, series) == 'complete'
    assert bc.classify_evidence(dict(res, failures=['RuntimeError: x']), series) == 'incomplete'
    assert bc.classify_evidence(dict(res, goal=dict(res['goal'], result_sim=None)), series) == 'incomplete'
    assert bc.classify_evidence(res, dict(series, gt=[])) == 'incomplete'
    assert bc.classify_evidence(dict(res, goal={}), series) == 'infrastructure_failure'


def test_conflicting_processes_block_a_new_run():
    procs = {10: 'gz sim -r -s -v3 /tmp/rar_world_x.sdf', 11: 'python3 -m rar_sim_bringup.stream_relay --gate-dir d',
             12: '/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge --ros-args', 13: 'bash', 14: 'vim notes.txt',
             15: 'python3 -m rar_sim_bringup.benchmark_harness run --scenario R1'}
    assert [p for p, _ in bc.conflicting_processes(procs, own_pids=[15])] == [10, 11, 12]
    assert bc.conflicting_processes({13: 'bash'}) == []


def test_shells_and_tools_mentioning_benchmark_names_are_not_conflicts():
    # 12D.0 Stage 0: a concurrent `bash -c ...` whose text contained 'gz sim' and 'stream_relay' blocked a run
    procs = {20: '/bin/bash -c source x && pytest test.py # gz sim stream_relay nav2_benchmark.launch.py',
             21: 'grep -n stream_relay benchmark_core.py', 22: 'tail -f /x/rar_velocity_limiter.log',
             23: 'python3 /opt/ros/jazzy/bin/ros2 launch rar_sim_bringup nav2_benchmark.launch.py arm:=baseline',
             24: 'gz sim -r -s -v3 /tmp/rar_world_1.sdf', 25: 'ruby /usr/bin/gz sim -r -s /tmp/rar_world_1.sdf',
             26: '/usr/bin/python3 /x/install/rar_sim_bringup/lib/rar_sim_bringup/rar_safety_supervisor --ros-args',
             27: 'python3 -m rar_sim_bringup.fault_relay --relay imu', 28: 'python3 -m pytest -k stream_relay'}
    assert [p for p, _ in bc.conflicting_processes(procs)] == [23, 24, 25, 26, 27]
