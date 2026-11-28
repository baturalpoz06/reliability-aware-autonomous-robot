"""Task 11A demonstration D (PREREGISTRATION.md): sim_headless + sensor_health_demo (faults on /rar_fault/* only) + two
shadow-mode supervisors (live and faulted), then one 3 s world pause. Records the four diagnostics topics and /clock with
time.monotonic receipt times and the graph (publishers) before and after the supervisors start. Publishes nothing.

  python3 results/task11a/tools/shadow_demo.py --run-id t11a_d01 --domain 226
"""

import argparse
import glob
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'run')
PREREG = os.path.join(HERE, '..', 'PREREGISTRATION.md')
LIDAR = '[{"kind": "drop", "start_s": 25.0, "end_s": 27.0}]'
IMU = '[{"kind": "bias", "start_s": 33.0, "end_s": 37.0, "value": 0.1}]'
ODOM = '[{"kind": "corrupt", "start_s": 43.0, "end_s": 44.0}]'
TOPICS = ('/diagnostics', '/rar_fault/diagnostics', '/rar_supervisor/diagnostics', '/rar_fault/supervisor')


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
    h = hashlib.sha256(open(PREREG, 'rb').read()).hexdigest()
    if h not in open(os.path.join(HERE, '..', 'prereg_hash_log.txt')).read():
        sys.exit('pre-registration hash not logged')
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rosgraph_msgs.msg import Clock
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

    env = sim_env(a.domain, 'rar_t11a_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    log = lambda name: os.path.join(OUT, '%s_%s.log' % (name, a.run_id))     # noqa: E731
    res = {'run_id': a.run_id, 'domain_id': a.domain, 'source': source_identity(), 'prereg_sha256': h,
           'schedules': {'lidar': LIDAR, 'imu': IMU, 'odom': ODOM}, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
           'events': [], 'error': None}
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py'], env, log('launch_sim'))
    demo = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sensor_health_demo.launch.py', 'lidar_schedule:=' + LIDAR,
                       'imu_schedule:=' + IMU, 'odom_schedule:=' + ODOM], env, log('launch_demo'))
    sup_live = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'supervisor_shadow.launch.py'], env, log('sup_live'))
    sup_fault = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'supervisor_shadow.launch.py',
                            'input_topic:=/rar_fault/diagnostics', 'expected_prefix:=sensor_health_faulted',
                            'lidar_topic:=/rar_fault/scan', 'imu_topic:=/rar_fault/imu', 'odom_topic:=/rar_fault/odom',
                            'output_topic:=/rar_fault/supervisor', 'name:=rar_safety_supervisor_faulted'],
                           env, log('sup_faulted'))
    recs = {t: [] for t in TOPICS}
    clock, gz_procs = [], []
    sim.start()
    rclpy.init()
    node = None
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 90 and 'Entity creation successful' not in open(sim.log_path, errors='replace').read():
            time.sleep(0.2)
        node = rclpy.create_node('t11a_recorder')

        def on(topic):
            def cb(arr):
                w = time.monotonic()
                recs[topic].append({'wall': round(w, 5), 't': round(arr.header.stamp.sec + arr.header.stamp.nanosec * 1e-9, 6),
                                    'status': {s.name: dict({x.key: x.value for x in s.values},
                                                            level=s.level[0] if isinstance(s.level, bytes) else s.level)
                                               for s in arr.status}})
            return cb
        for t in TOPICS:
            node.create_subscription(DiagnosticArray, t, on(t), 200)
        node.create_subscription(Clock, '/clock', lambda m: clock.append(
            (round(time.monotonic(), 5), round(m.clock.sec + m.clock.nanosec * 1e-9, 6))), 1000)

        def spin(wall_s=None, until=None, guard=120.0):
            end = time.monotonic() + (wall_s if wall_s is not None else guard)
            while time.monotonic() < end and not (until and until()):
                rclpy.spin_once(node, timeout_sec=0.005)

        def event(name, **kw):
            res['events'].append(dict(name=name, wall=round(time.monotonic(), 5), sim=clock[-1][1] if clock else None, **kw))

        def graph():
            return {t: sorted('%s%s' % (i.node_namespace.rstrip('/') + '/', i.node_name)
                              for i in node.get_publishers_info_by_topic(t)) for t in ('/cmd_vel',) + TOPICS}

        demo.start()
        spin(wall_s=3.0)
        res['graph_before_supervisors'] = graph()
        sup_live.start()
        sup_fault.start()
        event('supervisors_started')
        spin(until=lambda: clock and clock[-1][1] >= 52.0, guard=180.0)
        res['graph_with_supervisors'] = graph()
        res['supervisor_node_publishers'] = {
            n: sorted(t for t, _ in node.get_publisher_names_and_types_by_node(n, '/'))
            for n in ('rar_safety_supervisor', 'rar_safety_supervisor_faulted')}

        def gz(req):
            p = subprocess.Popen(['gz', 'service', '-s', '/world/default/control', '--reqtype', 'gz.msgs.WorldControl',
                                  '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], env=env,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            gz_procs.append(p)
            return p
        p = gz('pause: true')
        event('pause_sent')
        spin(until=lambda: p.poll() is not None, guard=10.0)
        event('pause_reply', reply=(p.stdout.read() or '').strip())
        spin(wall_s=3.0)
        p = gz('pause: false')
        event('resume_sent')
        spin(until=lambda: p.poll() is not None, guard=10.0)
        event('resume_reply', reply=(p.stdout.read() or '').strip())
        spin(wall_s=8.0)
        event('end')
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    finally:
        for p in gz_procs:
            if p.poll() is None:
                p.kill()
        res['records'], res['clock'] = recs, clock
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        res['stop'] = {'sup_faulted': sup_fault.stop(), 'sup_live': sup_live.stop(), 'demo': demo.stop()}
        res['stop']['sim'] = sim.stop()
        res['sim_gz_stop'], res['sim_escalations'] = sim.gz_stop, sim.escalations
        time.sleep(0.5)
        res['leftover_gz_servers'] = leftover_sim_processes()
        res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
        res['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        with open(os.path.join(OUT, a.run_id + '.json'), 'w') as f:
            json.dump(res, f, default=str)
        print('run %s: error=%s stop=%s records=%s' % (a.run_id, res['error'], res['stop'],
                                                      {k: len(v) for k, v in recs.items()}))


if __name__ == '__main__':
    main()
