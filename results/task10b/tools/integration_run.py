"""Task 10B integration run (evidence tool, outside src/): see results/task10b/PREREGISTRATION.md.

One bounded simulation: sim_headless + sensor_health_demo.launch.py (semantic-fault schedules), scripted motion with the
existing rar_move helper, a 4 s world pause, two injector refusal attempts, graph checks. Records every diagnostics
message (with wall receive time) on /diagnostics and /rar_fault/diagnostics, plus raw /imu, /odom and /joint_states for
the offline experiments. Writes results/task10b/run/<run_id>.json and the launch logs.

  python3 results/task10b/tools/integration_run.py --run-id t10b_i01 --domain 223
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import tempfile
import time

OUT = os.path.join(os.path.dirname(__file__), '..', 'run')
IMU_SCHED = '[{"kind": "bias", "start_s": 14.0, "end_s": 17.0, "value": 0.1}, {"kind": "stuck", "start_s": 23.0, "end_s": 24.5}]'
ODOM_SCHED = '[{"kind": "bias", "start_s": 20.5, "end_s": 22.0, "value": -0.1}]'
WINDOWS = [('imu_bias', 14.0, 17.0, 'RESIDUAL_EXCEEDS_TOLERANCE', 0.8), ('odom_bias', 20.5, 22.0, 'RESIDUAL_EXCEEDS_TOLERANCE', 0.8),
           ('imu_stuck', 23.0, 24.5, 'IMU_VALUE_FROZEN', 0.4)]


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
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, JointState
    from rclpy.qos import qos_profile_sensor_data
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

    env = sim_env(a.domain, 'rar_t10b_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    res = {'run_id': a.run_id, 'domain_id': a.domain, 'source': source_identity(), 'windows': WINDOWS,
           'imu_schedule': IMU_SCHED, 'odom_schedule': ODOM_SCHED, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
           'events': []}
    log = lambda name: os.path.join(OUT, '%s_%s.log' % (name, a.run_id))     # noqa: E731
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py'], env, log('launch_sim'))
    demo = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sensor_health_demo.launch.py', 'lidar_schedule:=[]',
                       'imu_schedule:=' + IMU_SCHED, 'odom_schedule:=' + ODOM_SCHED], env, log('launch_demo'))
    sim.start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 90 and 'Entity creation successful' not in open(sim.log_path, errors='replace').read():
        time.sleep(0.2)
    demo.start()
    rclpy.init()
    node = rclpy.create_node('t10b_recorder', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    clock = {'t': 0.0}
    diag, imu, odom, js = [], [], [], []
    node.create_subscription(Clock, '/clock', lambda m: clock.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)

    def st(h):
        return round(h.stamp.sec + h.stamp.nanosec * 1e-9, 6)

    def on_diag(topic):
        def cb(arr):
            wall = time.monotonic()
            for s in arr.status:
                kv = {x.key: x.value for x in s.values}
                diag.append({'topic': topic, 't': st(arr.header), 'wall': round(wall, 4), 'name': s.name,
                             'level': s.level[0] if isinstance(s.level, bytes) else s.level, 'state': kv.get('state'),
                             'reasons': kv.get('reasons'), 'residual': kv.get('residual_rad_s'),
                             'clock_stalled': kv.get('clock_stalled')})
        return cb
    node.create_subscription(DiagnosticArray, '/diagnostics', on_diag('/diagnostics'), 100)
    node.create_subscription(DiagnosticArray, '/rar_fault/diagnostics', on_diag('/rar_fault/diagnostics'), 100)
    node.create_subscription(Imu, '/imu', lambda m: imu.append((st(m.header), m.angular_velocity.z)),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', lambda m: odom.append((st(m.header), m.twist.twist.angular.z,
                                                                        m.twist.twist.linear.x)), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states',
                             lambda m: js.append((st(m.header), list(m.name), list(m.velocity))), qos_profile_sensor_data)

    def spin_until(t_sim=None, wall_s=None):
        end = time.monotonic() + (wall_s if wall_s is not None else 120)
        while time.monotonic() < end and (t_sim is None or clock['t'] < t_sim):
            rclpy.spin_once(node, timeout_sec=0.02)

    def event(name, **kw):
        res['events'].append(dict(name=name, sim=round(clock['t'], 3), wall=round(time.monotonic(), 4), **kw))

    def gz(req):
        return subprocess.run(['gz', 'service', '-s', '/world/default/control', '--reqtype', 'gz.msgs.WorldControl',
                               '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], env=env,
                              capture_output=True, text=True, timeout=6).stdout.strip()

    moves = []
    try:
        spin_until(12.0)
        moves.append(subprocess.Popen(['ros2', 'run', 'rar_sim_bringup', 'rar_move', '--angular', '0.5', '--duration', '6'],
                                      env=env, stdout=open(log('rar_move_rotate'), 'w'), stderr=subprocess.STDOUT))
        event('rotate_started')
        spin_until(20.0)
        moves.append(subprocess.Popen(['ros2', 'run', 'rar_sim_bringup', 'rar_move', '--linear', '0.1', '--angular', '0.3',
                                       '--duration', '6'], env=env, stdout=open(log('rar_move_arc'), 'w'),
                                      stderr=subprocess.STDOUT))
        event('arc_started')
        spin_until(28.0)
        for p in moves:
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                p.kill()
        res['rar_move_returncodes'] = [p.returncode for p in moves]
        res['graph_before_pause'] = graph(node)
        reply = gz('pause: true')
        event('paused', reply=reply)
        spin_until(wall_s=4.0)
        reply = gz('pause: false')
        event('resumed', reply=reply)
        spin_until(wall_s=3.0)
        res['refusals'] = []
        for label, extra in (('remap_to_scan', ['-p', 'sensor:=lidar', '-p', 'output_topic:=/rar_fault/t10b_x',
                                                '-r', '/rar_fault/t10b_x:=/scan']),
                             ('param_imu', ['-p', 'sensor:=imu', '-p', 'output_topic:=/imu'])):
            before = {t: node.count_publishers(t) for t in ('/scan', '/imu')}
            t_start = time.monotonic()
            try:
                cp = subprocess.run(['ros2', 'run', 'rar_sim_bringup', 'rar_sensor_fault_injector', '--ros-args',
                                     '-p', 'use_sim_time:=true'] + extra, env=env, capture_output=True, text=True,
                                    timeout=15)
                rc, text = cp.returncode, (cp.stdout + cp.stderr)
            except subprocess.TimeoutExpired as e:
                rc, text = 'TIMEOUT', str(e.stdout or '') + str(e.stderr or '')
            spin_until(wall_s=0.5)
            after = {t: node.count_publishers(t) for t in ('/scan', '/imu')}
            res['refusals'].append({'case': label, 'returncode': rc, 'seconds': round(time.monotonic() - t_start, 2),
                                    'refused_message': 'must be below /rar_fault/' in text, 'publishers_before': before,
                                    'publishers_after': after, 'output_tail': text[-400:]})
        res['graph_end'] = graph(node)
        spin_until(clock['t'] + 2.0)
        res['end_sim_s'] = clock['t']
    finally:
        node.destroy_node()
        rclpy.shutdown()
        res['demo_stop'] = demo.stop()
        res['demo_escalations'] = demo.escalations
        res['sim_stop'] = sim.stop()
        res['sim_gz_stop'] = sim.gz_stop
        res['sim_escalations'] = sim.escalations
        time.sleep(0.5)
        res['leftover_gz_servers'] = leftover_sim_processes()
        res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
                                        - worlds_before)
        res['diagnostics'] = diag
        res['raw'] = {'imu': imu, 'odom': odom, 'joint_states': js}
        res['analysis'] = analyse(res)
        with open(os.path.join(OUT, a.run_id + '.json'), 'w') as f:
            json.dump(res, f)
    print(json.dumps({k: res.get(k) for k in ('end_sim_s', 'rar_move_returncodes', 'demo_stop', 'sim_stop', 'sim_gz_stop',
                                              'leftover_gz_servers', 'new_world_files')}, indent=1))
    print(json.dumps(res['analysis'], indent=1))


def graph(node):
    out = {}
    for n in ('sensor_health_live', 'sensor_health_faulted', 'fault_injector_imu', 'fault_injector_odom'):
        try:
            out[n] = sorted(t for t, _ in node.get_publisher_names_and_types_by_node(n, '/'))
        except Exception as e:  # noqa: BLE001
            out[n] = 'NOT DISCOVERED: %s' % type(e).__name__
    for t in ('/diagnostics', '/rar_fault/diagnostics', '/cmd_vel', '/scan', '/imu', '/odom'):
        out['publishers ' + t] = node.count_publishers(t)
    return out


def analyse(res):
    d = res['diagnostics']
    ev = {e['name']: e for e in res['events']}
    out = {}
    # E3 separation
    out['E3_separation'] = {
        'faulted_on_diagnostics': sum(1 for r in d if r['topic'] == '/diagnostics' and r['name'].startswith('sensor_health_faulted')),
        'live_on_rar_fault_diagnostics': sum(1 for r in d if r['topic'] == '/rar_fault/diagnostics' and r['name'].startswith('sensor_health_live'))}
    # E1 clock stall
    if 'paused' in ev and 'resumed' in ev:
        p, q = ev['paused']['wall'], ev['resumed']['wall']
        e1 = {}
        for prefix, topic in (('sensor_health_live', '/diagnostics'), ('sensor_health_faulted', '/rar_fault/diagnostics')):
            for s in ('lidar', 'imu', 'odom'):
                rows = [r for r in d if r['name'] == '%s: %s' % (prefix, s)]
                stall = next((r for r in rows if r['wall'] >= p and r['reasons'] == 'CLOCK_STALLED'), None)
                back = next((r for r in rows if r['wall'] >= q and r['state'] == 'HEALTHY'), None)
                e1['%s/%s' % (prefix, s)] = {'stalled_after_pause_wall_s': stall and round(stall['wall'] - p, 3),
                                             'healthy_after_resume_wall_s': back and round(back['wall'] - q, 3)}
            rows = [r for r in d if r['name'] == '%s: yaw_rate_consistency' % prefix]
            during = {r['state'] for r in rows if p + 2.6 <= r['wall'] < q}
            back = next((r for r in rows if r['wall'] >= q and r['state'] == 'CONSISTENT'), None)
            e1['%s/consistency' % prefix] = {'states_during_stall': sorted(during),
                                             'consistent_after_resume_wall_s': back and round(back['wall'] - q, 3)}
        out['E1_clock_stall'] = e1
    # E4 live consistency
    live = [r for r in d if r['name'] == 'sensor_health_live: yaw_rate_consistency']
    first_ok = next((r['t'] for r in live if r['state'] == 'CONSISTENT'), None)
    after = [r for r in live if first_ok is not None and r['t'] >= first_ok]
    out['E4_live_consistency'] = {'first_consistent_t': first_ok,
                                  'states_after': {s: sum(1 for r in after if r['state'] == s) for s in
                                                   ('CONSISTENT', 'SUSPECT', 'UNAVAILABLE')},
                                  'suspect_records': [r for r in after if r['state'] == 'SUSPECT'][:5],
                                  'max_abs_residual': max((abs(float(r['residual'])) for r in after if r['residual']),
                                                          default=None)}
    # E5 / E6 faulted
    fc = [r for r in d if r['name'] == 'sensor_health_faulted: yaw_rate_consistency']
    e5 = []
    for label, start, end, reason, bound in res['windows']:
        det = next((r for r in fc if r['t'] >= start and r['state'] == 'SUSPECT'), None)
        rec = next((r for r in fc if r['t'] >= end and r['state'] == 'CONSISTENT'), None)
        before = [r for r in fc if first_ok is not None and first_ok <= r['t'] < start and r['state'] == 'SUSPECT'
                  and not any(s0 <= r['t'] < e0 + 1.0 for _, s0, e0, _, _ in res['windows'])]
        sensors = {s: sorted({r['state'] for r in d if r['name'] == 'sensor_health_faulted: %s' % s and start <= r['t'] < end})
                   for s in ('lidar', 'imu', 'odom')}
        e5.append({'window': label, 'start': start, 'end': end, 'expected_reason': reason, 'bound_s': bound,
                   'detected_t': det and det['t'], 'latency_s': det and round(det['t'] - start, 3),
                   'reasons': det and det['reasons'], 'residual_at_detection': det and det['residual'],
                   'recovered_t': rec and rec['t'], 'recovery_latency_s': rec and round(rec['t'] - end, 3),
                   'per_sensor_states_in_window': sensors, 'suspect_outside_windows_before_this': len(before)})
    out['E5_E6_faulted'] = e5
    out['faulted_suspect_outside_windows'] = sum(
        1 for r in fc if first_ok is not None and r['t'] >= first_ok and r['state'] == 'SUSPECT'
        and not any(s0 <= r['t'] < e0 + 1.0 for _, s0, e0, _, _ in res['windows']))
    out['E2_refusals'] = [{k: v for k, v in x.items() if k != 'output_tail'} for x in res.get('refusals', [])]
    out['raw_counts'] = {k: len(v) for k, v in res['raw'].items()}
    return out


if __name__ == '__main__':
    main()
