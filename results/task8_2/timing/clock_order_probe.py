"""Task 8.2 §4: is the Week 1 'stamp ahead of /clock' failure a probe-side receipt-order artifact (H1) or real (H2)?

sim_headless, robot at rest, never commanded. One fresh launch per run:
  run normal  12 s sim window, nothing else in the probe
  run stall   12 s sim window, a timer in the probe busy-waits 60 ms every 0.5 s (wall), blocking the executor
For every /clock, /odom and /imu message: the DDS received_timestamp (rclpy message info) and, like the Week 1 probe
(scenario_probe.Recorder), the last /clock value the probe had *processed* when the message was handled.
  legacy lag   = processed clock - stamp                 (Week 1 metric)
  rx-order lag = (latest /clock whose received_timestamp <= the message's received_timestamp) - stamp
Output timing/clock_order_<run>.json (refuses to overwrite). Run from the repository root after sourcing the workspace:
  python3 results/task8_2/timing/clock_order_probe.py
"""

import bisect
import json
import os
import sys
import time

from rar_sim_bringup.provenance import source_identity
from rar_sim_bringup.scenario_probe import sim_env
from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = 0.0031


def _t(s):
    return s.sec + s.nanosec * 1e-9


def run(name, stall, domain, window=12.0):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    out_path = os.path.join(HERE, 'clock_order_%s.json' % name)
    if os.path.exists(out_path):
        raise SystemExit('refusing to overwrite ' + out_path)
    env = sim_env(domain, 'rar_t82_clk_%s_%d' % (name, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(HERE, 'launch_clock_order_%s.log' % name)
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py'], env, log)
    sim.start()
    res = {'run': name, 'stall': stall, 'error': None, 'source': source_identity(),
           'loadavg_at_start': open('/proc/loadavg').read().strip()}
    clock_rows, sens = [], {'odom': [], 'imu': []}
    state = {'clock': None, 'record': False}
    try:
        rclpy.init()
        n = Node('rar_t82_clock_order', parameter_overrides=[Parameter('use_sim_time', value=True)])
        q = QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE)

        def on_clock(m, info):
            state['clock'] = _t(m.clock)
            if state['record']:
                clock_rows.append((info['received_timestamp'], state['clock']))

        def on_sensor(key):
            def cb(m, info):
                if state['record'] and state['clock'] is not None:
                    sens[key].append((info['received_timestamp'], _t(m.header.stamp), state['clock']))
            return cb
        n.create_subscription(Clock, '/clock', on_clock, q)
        n.create_subscription(Odometry, '/odom', on_sensor('odom'), q)
        n.create_subscription(Imu, '/imu', on_sensor('imu'), q)
        stalls = []
        if stall:
            def busy():
                t = time.monotonic()
                while time.monotonic() - t < 0.060:
                    pass
                stalls.append(t)
            n.create_timer(0.5, busy, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        deadline = time.monotonic() + 90.0
        while (state['clock'] is None or not sens) and time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=0.05)
            if state['clock'] is not None and state['clock'] > 3.0:
                break
        if state['clock'] is None:
            raise RuntimeError('no /clock')
        t0 = state['clock']
        state['record'] = True
        guard = time.monotonic() + 4 * window + 10
        while state['clock'] < t0 + window and time.monotonic() < guard:
            rclpy.spin_once(n, timeout_sec=0.02)
        state['record'] = False
        res['stalls'] = len(stalls)
        n.destroy_node()
        rclpy.shutdown()
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    res['stop_result'] = sim.stop()
    time.sleep(0.5)
    res['leftover_processes'] = leftover_sim_processes()
    clock_rows.sort()
    rx = [c[0] for c in clock_rows]
    # running max of the clock value in received order (a reordered older clock sample must not lower it)
    cmax, m = [], -1.0
    for c in clock_rows:
        m = max(m, c[1])
        cmax.append(m)
    res['n_clock'] = len(clock_rows)
    res['clock_rx_order_inversions'] = sum(1 for a, b in zip(clock_rows, clock_rows[1:]) if b[1] < a[1])
    for key, rows in sens.items():
        legacy = [c - s for _, s, c in rows]
        rxo = []
        for r_ts, s, _ in rows:
            i = bisect.bisect_right(rx, r_ts) - 1
            if i >= 0:
                rxo.append(cmax[i] - s)
        res[key] = {'n': len(rows),
                    'legacy_lag_min': min(legacy) if legacy else None, 'legacy_lag_max': max(legacy) if legacy else None,
                    'legacy_n_ahead_gt_step': sum(1 for v in legacy if v < -STEP),
                    'rx_order_lag_min': min(rxo) if rxo else None, 'rx_order_lag_max': max(rxo) if rxo else None,
                    'rx_order_n_ahead_gt_step': sum(1 for v in rxo if v < -STEP), 'n_rx_matched': len(rxo)}
    json.dump(res, open(out_path, 'w'), indent=1)
    return res


def main():
    out = [run('normal', False, 196), run('stall', True, 197)]
    for r in out:
        print(r['run'], 'err', r['error'], 'stop', r['stop_result'], 'stalls', r.get('stalls'), 'n_clock', r.get('n_clock'),
              'clock inversions', r.get('clock_rx_order_inversions'))
        for k in ('odom', 'imu'):
            print('  ', k, r.get(k))
    return 0 if all(r['error'] is None for r in out) else 1


if __name__ == '__main__':
    sys.exit(main())
