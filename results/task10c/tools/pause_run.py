"""Task 10C clock-stall session (evidence tool, outside src/): see results/task10c/PREREGISTRATION.md section A.

sim_headless (no Nav2, no GUI) plus one rar_sensor_health node; the world is paused for 4 s of wall time and resumed.
The gz pause/resume requests run in separate processes so this recorder keeps spinning. Records every /diagnostics
array (all key/values) and every /clock message with its time.monotonic receipt time. Publishes nothing.

  python3 results/task10c/tools/pause_run.py --run-id t10c_p01 --domain 227
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'run')
PREREG = os.path.join(HERE, '..', 'PREREGISTRATION.md')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-id', required=True)
    ap.add_argument('--domain', type=int, required=True)
    a = ap.parse_args()
    if not 0 <= a.domain <= 232:
        sys.exit('invalid domain id')
    os.makedirs(OUT, exist_ok=True)
    if os.path.exists(os.path.join(OUT, a.run_id + '.json')):
        sys.exit('refusing to overwrite %s' % a.run_id)
    import hashlib
    prereg_hash = hashlib.sha256(open(PREREG, 'rb').read()).hexdigest()
    if prereg_hash not in open(os.path.join(HERE, '..', 'prereg_hash_log.txt')).read():
        sys.exit('pre-registration hash not logged')
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rosgraph_msgs.msg import Clock
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

    env = sim_env(a.domain, 'rar_t10c_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    log = lambda name: os.path.join(OUT, '%s_%s.log' % (name, a.run_id))     # noqa: E731
    res = {'run_id': a.run_id, 'domain_id': a.domain, 'source': source_identity(), 'prereg_sha256': prereg_hash,
           'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'events': [], 'error': None, 'gz_calls': []}
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py'], env, log('launch_sim'))
    mon = SimSession(['ros2', 'run', 'rar_sim_bringup', 'rar_sensor_health', '--ros-args', '-p', 'use_sim_time:=true',
                      '-p', 'diagnostic_prefix:=t10c'], env, log('monitor'))
    diag, clock = [], []
    gz_procs = []
    sim.start()
    rclpy.init()
    node = None
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 90 and 'Entity creation successful' not in open(sim.log_path, errors='replace').read():
            time.sleep(0.2)
        mon.start()
        node = rclpy.create_node('t10c_recorder')            # wall-clock node: it only records

        def on_diag(arr):
            w = time.monotonic()
            st = arr.header.stamp.sec + arr.header.stamp.nanosec * 1e-9
            diag.append({'wall': round(w, 5), 't': round(st, 6),
                         'status': {s.name.split(': ', 1)[1]: dict({x.key: x.value for x in s.values},
                                                                   level=s.level[0] if isinstance(s.level, bytes)
                                                                   else s.level) for s in arr.status}})
        node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 200)
        node.create_subscription(Clock, '/clock', lambda m: clock.append(
            (round(time.monotonic(), 5), round(m.clock.sec + m.clock.nanosec * 1e-9, 6))), 1000)

        def spin(wall_s=None, until=None, guard=120.0):
            end = time.monotonic() + (wall_s if wall_s is not None else guard)
            while time.monotonic() < end and not (until and until()):
                rclpy.spin_once(node, timeout_sec=0.005)

        def event(name, **kw):
            res['events'].append(dict(name=name, wall=round(time.monotonic(), 5), sim=clock[-1][1] if clock else None, **kw))

        def gz(req):
            p = subprocess.Popen(['gz', 'service', '-s', '/world/default/control', '--reqtype', 'gz.msgs.WorldControl',
                                  '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], env=env,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            gz_procs.append((req, time.monotonic(), p))
            return p

        def ready():
            if not clock or clock[-1][1] < 15.0 or len(diag) < 50:
                return False
            last = [d for d in diag if d['wall'] >= diag[-1]['wall'] - 2.0]
            return all(all(d['status'].get(n, {}).get('state') == 'HEALTHY' for n in ('lidar', 'imu', 'odom'))
                       and d['status'].get('yaw_rate_consistency', {}).get('state') == 'CONSISTENT' for d in last) \
                and diag[-1]['wall'] - diag[0]['wall'] > 2.0
        spin(until=ready, guard=120.0)
        if not ready():
            raise RuntimeError('monitor not HEALTHY/CONSISTENT within 120 s')
        event('ready')
        p = gz('pause: true')
        event('pause_sent')
        spin(until=lambda: p.poll() is not None, guard=10.0)
        event('pause_reply', reply=(p.stdout.read() or '').strip(), rc=p.returncode)
        spin(wall_s=4.0 - (time.monotonic() - res['events'][-2]['wall']))
        p = gz('pause: false')
        event('resume_sent')
        spin(until=lambda: p.poll() is not None, guard=10.0)
        event('resume_reply', reply=(p.stdout.read() or '').strip(), rc=p.returncode)
        spin(wall_s=6.0)
        event('end')
        res['diagnostics'] = diag
        res['clock'] = clock
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
        res['diagnostics'], res['clock'] = diag, clock
    finally:
        for req, w, p in gz_procs:
            if p.poll() is None:
                p.kill()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        res['monitor_stop'] = mon.stop()
        res['sim_stop'] = sim.stop()
        res['sim_gz_stop'] = sim.gz_stop
        res['sim_escalations'] = sim.escalations
        time.sleep(0.5)
        res['leftover_gz_servers'] = leftover_sim_processes()
        res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
        res['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        with open(os.path.join(OUT, a.run_id + '.json'), 'w') as f:
            json.dump(res, f, default=str)
        print('run %s: error=%s monitor_stop=%s sim_stop=%s diag=%d clock=%d' % (
            a.run_id, res['error'], res['monitor_stop'], res['sim_stop'], len(diag), len(clock)))


if __name__ == '__main__':
    main()
