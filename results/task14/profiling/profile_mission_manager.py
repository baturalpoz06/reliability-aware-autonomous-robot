#!/usr/bin/env python3
"""Task 14: offline (ROS-only, no Gazebo) CPU profile of rar_mission_manager, clock_mode subscription vs sampled.

Synthetic load matching the live stack: /clock at R Hz (333 = harness-observed live rate, 1000), TF odom->base_footprint
and map->odom at 60 msg/s total, supervisor and limiter diagnostics at 20 Hz each (with monitor_stamp_s = synthetic sim
time). The manager runs idle (no mission), as during most of a run. CPU = utime+stime of the node process over a
measurement window after warm-up. Usage: python3 profile_mission_manager.py <out.json> [reps]
Task 14 note: a first run left orphaned node processes (terminate() reached only the ros2 run wrapper) and was
discarded; this version kills the process group and records leftover processes.
"""
import json
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster

WARM_S, MEASURE_S = 6.0, 15.0


def cpu(pid):
    f = open('/proc/%d/stat' % pid).read().rsplit(')', 1)[1].split()
    return (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK')


def child(p):
    try:
        kids = [int(x) for x in open('/proc/%d/task/%d/children' % (p.pid, p.pid)).read().split()]
    except OSError:
        kids = []
    return kids[0] if kids else p.pid


def one(mode, clock_hz):
    args = ['ros2', 'run', 'rar_sim_bringup', 'rar_mission_manager', '--ros-args', '-p', 'clock_mode:=%s' % mode,
            '-p', 'use_sim_time:=%s' % ('true' if mode == 'subscription' else 'false')]
    p = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    rclpy.init()
    n = Node('rar_profile_load')
    st = {'sim': 1.0}
    cpub = n.create_publisher(Clock, '/clock', 10)
    tfb = TransformBroadcaster(n)
    sp = n.create_publisher(DiagnosticArray, '/rar_supervisor/diagnostics', 10)
    lp = n.create_publisher(DiagnosticArray, '/rar_limiter/diagnostics', 10)
    per_tick = max(1, clock_hz // 500)

    def clock():
        for _ in range(per_tick):
            st['sim'] += 1.0 / clock_hz
            c = Clock()
            c.clock.sec, c.clock.nanosec = int(st['sim']), int((st['sim'] % 1) * 1e9)
            cpub.publish(c)

    def tf():
        s = st['sim']
        out = []
        for parent, child_ in (('odom', 'base_footprint'), ('map', 'odom')):
            t = TransformStamped()
            t.header.stamp.sec, t.header.stamp.nanosec = int(s), int((s % 1) * 1e9)
            t.header.frame_id, t.child_frame_id = parent, child_
            t.transform.rotation.w = 1.0
            out.append(t)
        tfb.sendTransform(out)

    def diag():
        now = time.monotonic()
        a = DiagnosticArray()
        a.status.append(DiagnosticStatus(name='rar_supervisor: decision', values=[
            KeyValue(key='state', value='NORMAL'), KeyValue(key='decision_wall_s', value='%.4f' % now),
            KeyValue(key='monitor_stamp_s', value='%.4f' % st['sim'])]))
        sp.publish(a)
        b = DiagnosticArray()
        b.status.append(DiagnosticStatus(name='rar_limiter: status', values=[
            KeyValue(key='envelope_reason', value='OK'), KeyValue(key='wall_s', value='%.4f' % now)]))
        lp.publish(b)
    n.create_timer(1.0 / min(clock_hz, 500), clock)
    n.create_timer(1.0 / 30.0, tf)
    n.create_timer(0.05, diag)
    th = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    th.start()
    time.sleep(WARM_S)
    pid = child(p)
    c0, t0 = cpu(pid), time.monotonic()
    time.sleep(MEASURE_S)
    c1, t1 = cpu(pid), time.monotonic()
    os.killpg(p.pid, signal.SIGTERM)          # the whole group: `ros2 run` wrapper AND the node (no orphans)
    p.wait(10)
    time.sleep(0.5)
    try:
        os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    n.destroy_node()
    rclpy.shutdown()
    time.sleep(1.0)
    return (c1 - c0) / (t1 - t0)


def main():
    out, reps = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 3
    res = {'warm_s': WARM_S, 'measure_s': MEASURE_S, 'rows': []}
    for rep in range(reps):
        for hz in (333, 1000):
            for mode in ('subscription', 'sampled'):
                v = one(mode, hz)
                res['rows'].append({'rep': rep, 'clock_hz': hz, 'mode': mode, 'cpu_cores': v})
                print(rep, hz, mode, round(v, 3), flush=True)
    left = subprocess.run(['pgrep', '-f', 'rar_sim_bringup/rar_mission_manager'], capture_output=True, text=True)
    res['orphans_after'] = left.stdout.split()
    json.dump(res, open(out, 'w'), indent=1)
    print('orphans after:', res['orphans_after'])


if __name__ == '__main__':
    main()
