"""Task 11B Gazebo sessions (evidence tool, outside src/): see results/task11b/PREREGISTRATION.md.

  python3 results/task11b/tools/enforce_run.py --session A --run-id t11b_a01 --domain 225
  python3 results/task11b/tools/enforce_run.py --session B --run-id t11b_b01 --domain 224

nav2_enforced.launch.py (start_reliability_nodes:=false) plus monitor / supervisor / limiter as separate processes so
that each can be killed. Test commands on /cmd_vel_nav only (smoother input); records every stage of the command chain,
the actuator input (gz /cmd_vel_guarded), ground truth, decisions, limiter status and the topic graph.
"""

import argparse
import glob
import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'run')
PREREG = os.path.join(HERE, '..', 'PREREGISTRATION.md')
CHAIN = ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_limited', '/cmd_vel')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--session', choices=['A', 'B'], required=True)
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
    from geometry_msgs.msg import Twist
    from rar_sim_bringup import nav2_checks as nc
    from rar_sim_bringup import nav2_experiment as ne
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes

    A = a.session == 'A'
    start = (-2.0, -0.5, 0.0) if A else (-1.75, 0.0, 0.0)
    env = sim_env(a.domain, 'rar_t11b_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    log = lambda name: os.path.join(OUT, '%s_%s.log' % (name, a.run_id))     # noqa: E731
    res = {'run_id': a.run_id, 'session': a.session, 'domain_id': a.domain, 'source': source_identity(),
           'prereg_sha256': h, 'start_pose': start, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'events': [],
           'error': None, 'graph': {}, 'stops': {}}
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'nav2_enforced.launch.py', 'start_reliability_nodes:=false',
                      'x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2]], env, log('launch_nav2'))
    procs = {}

    def run(name, cmd):
        s = SimSession(cmd, env, log(name))
        s.start()
        procs[name] = s
        return s

    def ros_run(name, exe, *params, node_name=None):
        args = ['ros2', 'run', 'rar_sim_bringup', exe, '--ros-args']
        if node_name:
            args += ['-r', '__node:=' + node_name]
        for p in params:
            args += ['-p', p]
        return run(name, args)

    rec = {'smoothed': [], 'limited': [], 'cmd_vel': [], 'nav': [], 'decision': [], 'decision_live': [], 'limiter': [],
           'monitor': []}
    sim.start()
    rclpy.init()
    r = p = None
    try:
        r = Recorder()
        p = ne.Nav2Probe(r)
        node = r.node
        if _wait_ready(r, True, 90.0) is None:
            raise RuntimeError('sensor streams not ready')
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline:
            r.spin(1.0)
            if open(log('launch_nav2'), errors='replace').read().count('Managed nodes are active') >= 2:
                break

        def twist_cb(key):
            return lambda m: rec[key].append((round(time.monotonic(), 5), round(r.clock or 0.0, 4), m.linear.x,
                                              m.angular.z))
        for key, topic in (('smoothed', '/cmd_vel_smoothed'), ('limited', '/cmd_vel_limited'), ('cmd_vel', '/cmd_vel'),
                           ('nav', '/cmd_vel_nav')):
            node.create_subscription(Twist, topic, twist_cb(key), 200)

        def diag_cb(key, name):
            def cb(arr):
                for s in arr.status:
                    if name is None or s.name == name:
                        kv = {x.key: x.value for x in s.values}
                        rec[key].append((round(time.monotonic(), 5), round(r.clock or 0.0, 4), s.name,
                                         {k: kv.get(k) for k in ('state', 'reasons', 'triggers', 'envelope_reason',
                                                                  'v_max_mps', 'w_max_radps', 'decision_state',
                                                                  'decision_wall_s', 'stop_required', 'clock_stalled')}))
            return cb
        node.create_subscription(DiagnosticArray, '/rar_supervisor/diagnostics',
                                 diag_cb('decision', 'rar_supervisor: decision'), 100)
        node.create_subscription(DiagnosticArray, '/rar_limiter/diagnostics', diag_cb('limiter', 'rar_limiter: status'), 100)
        node.create_subscription(DiagnosticArray, '/rar_fault/diagnostics' if A else '/diagnostics',
                                 diag_cb('monitor', None), 100)
        if A:
            node.create_subscription(DiagnosticArray, '/rar_supervisor_live/diagnostics',
                                     diag_cb('decision_live', 'rar_supervisor: decision'), 100)
        cmd_pub = node.create_publisher(Twist, '/cmd_vel_nav', 10)

        def event(name, **kw):
            res['events'].append(dict(name=name, wall=round(time.monotonic(), 5), sim=round(r.clock or 0.0, 4), **kw))

        def graph(tag):
            own = node.get_name()
            g = {}
            for t in CHAIN:
                g[t] = {'types': sorted({x.topic_type for x in node.get_publishers_info_by_topic(t)}
                                        | {x.topic_type for x in node.get_subscriptions_info_by_topic(t)}),
                        'publishers': sorted(x.node_name for x in node.get_publishers_info_by_topic(t) if x.node_name != own),
                        'subscribers': sorted(x.node_name for x in node.get_subscriptions_info_by_topic(t)
                                              if x.node_name != own)}
            res['graph'][tag] = g

        def spin_until(t_sim, guard=300.0):
            end = time.monotonic() + guard
            while (r.clock or 0.0) < t_sim and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)

        def decision_state():
            return rec['decision'][-1][3]['state'] if rec['decision'] else None

        # reliability processes
        sched = {}
        if A:
            c0 = r.clock
            T0 = round(c0 + 15.0, 1)
            sched = {'odom': '[{"kind": "corrupt", "start_s": %.1f, "end_s": %.1f}]' % (T0 + 2.0, T0 + 3.0),
                     'imu': '[{"kind": "bias", "start_s": %.1f, "end_s": %.1f, "value": 0.1}]' % (T0 + 10.0, T0 + 14.0),
                     'lidar': '[{"kind": "drop", "start_s": %.1f, "end_s": %.1f}]' % (T0 + 26.0, T0 + 28.0)}
            run('demo', ['ros2', 'launch', 'rar_sim_bringup', 'sensor_health_demo.launch.py',
                         'lidar_schedule:=' + sched['lidar'], 'imu_schedule:=' + sched['imu'],
                         'odom_schedule:=' + sched['odom']])
            ros_run('supervisor', 'rar_safety_supervisor', 'mode:=shadow', 'input_topic:=/rar_fault/diagnostics',
                    'expected_prefix:=sensor_health_faulted', 'lidar_topic:=/rar_fault/scan',
                    'imu_topic:=/rar_fault/imu', 'odom_topic:=/rar_fault/odom')
            ros_run('supervisor_live', 'rar_safety_supervisor', 'mode:=shadow', 'expected_prefix:=sensor_health_live',
                    'output_topic:=/rar_supervisor_live/diagnostics', node_name='rar_safety_supervisor_live')
        else:
            ros_run('monitor', 'rar_sensor_health', 'use_sim_time:=true')
            ros_run('supervisor', 'rar_safety_supervisor', 'mode:=shadow')
        ros_run('limiter', 'rar_velocity_limiter')
        res['schedules'] = sched
        end = time.monotonic() + 60.0
        while time.monotonic() < end and decision_state() != 'NORMAL':
            rclpy.spin_once(node, timeout_sec=0.01)
        if decision_state() != 'NORMAL':
            raise RuntimeError('connected supervisor never NORMAL')
        r.spin(2.0)
        graph('enforced_ready')
        if not A:
            T0 = round(r.clock + 1.0, 1)
        res['T0'] = T0
        event('T0_planned', T0=T0)
        spin_until(T0)

        state = {'last_pub': -1.0}

        def drive(v, w, t_end, actions=()):
            """Publish (v, w) on /cmd_vel_nav at 20 Hz of simulation time until t_end; actions: [(t, fn)]."""
            todo = sorted(actions, key=lambda x: x[0])
            tw = Twist()
            tw.linear.x, tw.angular.z = v, w
            event('drive', v=v, w=w, t_end=t_end)
            while r.clock < t_end:
                while todo and r.clock >= todo[0][0]:
                    todo.pop(0)[1]()
                if r.clock - state['last_pub'] >= 0.05:
                    cmd_pub.publish(tw)
                    state['last_pub'] = r.clock
                rclpy.spin_once(node, timeout_sec=0.005)
            for t, fn in todo:
                fn()

        def rest(t_end):
            drive(0.0, 0.0, min(t_end, r.clock + 0.5))
            event('rest_until', t_end=t_end)
            spin_until(t_end)

        def kill(name):
            s = procs[name]
            event('kill', target=name, pgid=s.proc.pid)
            try:
                os.killpg(s.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            s.proc.poll()

        killed = []

        def restart(name, exe, *params):
            event('restart', target=name)
            killed.append(procs.pop(name))             # its group was SIGKILLed; kept for the final leftover check
            ros_run(name, exe, *params)

        if A:
            drive(0.10, 0.0, T0 + 5.0)
            rest(T0 + 8.0)
            drive(0.0, 0.5, T0 + 22.0)
            rest(T0 + 24.0)
            drive(0.0, 0.5, T0 + 34.0)
            rest(T0 + 37.0)
        else:
            drive(0.0, 0.5, T0 + 7.0, [(T0 + 3.0, lambda: kill('supervisor')),
                                       (T0 + 7.0, lambda: restart('supervisor', 'rar_safety_supervisor', 'mode:=shadow'))])
            drive(0.0, 0.5, T0 + 19.0, [(T0 + 16.0, lambda: kill('limiter'))])
            rest(T0 + 20.0)
            restart('limiter', 'rar_velocity_limiter')
            drive(0.0, 0.5, T0 + 30.0, [(T0 + 23.0, lambda: kill('monitor')),
                                        (T0 + 26.0, lambda: restart('monitor', 'rar_sensor_health', 'use_sim_time:=true'))])
            gz = []

            def pause():
                gz.append(subprocess.Popen(['gz', 'service', '-s', '/world/default/control', '--reqtype',
                                            'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                                            '--req', 'pause: true'], env=env, stdout=subprocess.DEVNULL,
                                           stderr=subprocess.DEVNULL))
                event('pause_sent')
                t1 = time.monotonic()
                while time.monotonic() - t1 < 3.4:
                    rclpy.spin_once(node, timeout_sec=0.005)
                gz.append(subprocess.Popen(['gz', 'service', '-s', '/world/default/control', '--reqtype',
                                            'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                                            '--req', 'pause: false'], env=env, stdout=subprocess.DEVNULL,
                                           stderr=subprocess.DEVNULL))
                event('resume_sent')
            drive(0.0, 0.5, T0 + 40.0, [(T0 + 33.0, pause)])
            rest(r.clock + 3.0)
            # Collision Monitor test: turn back to yaw 0 (closed loop on ground truth), then drive at the pillar
            event('align_start')
            tw = Twist()
            ok_since, t_guard = None, time.monotonic() + 40.0
            while time.monotonic() < t_guard:
                g = r.gt_copy()[-1]
                err = math.atan2(math.sin(g[3]), math.cos(g[3]))
                if abs(err) < 0.03:
                    ok_since = ok_since or r.clock
                    if r.clock - ok_since > 1.0:
                        break
                else:
                    ok_since = None
                tw.angular.z = max(-0.4, min(0.4, -1.5 * err))
                if r.clock - state['last_pub'] >= 0.05:
                    cmd_pub.publish(tw)
                    state['last_pub'] = r.clock
                rclpy.spin_once(node, timeout_sec=0.005)
            event('align_end', yaw=r.gt_copy()[-1][3])
            rest(r.clock + 2.0)
            graph('before_cm_test')
            t_cm = r.clock
            guard = {'min': None}

            def cm_guard():
                c = nc.footprint_pillar_clearance([tuple(r.gt_copy()[-1][1:4])])[0]
                guard['min'] = c if guard['min'] is None else min(guard['min'], c)
                return c < 0.03
            tw = Twist()
            tw.linear.x = 0.10
            event('cm_drive_start')
            while r.clock < t_cm + 8.0:
                if cm_guard():
                    event('cm_guard_tripped', clearance=guard['min'])
                    break
                if r.clock - state['last_pub'] >= 0.05:
                    cmd_pub.publish(tw)
                    state['last_pub'] = r.clock
                rclpy.spin_once(node, timeout_sec=0.005)
            event('cm_drive_end', min_clearance=guard['min'])
            rest(r.clock + 2.0)
            for q in gz:
                if q.poll() is None:
                    q.kill()
        graph('end')
        event('end')
        res['cm_states'] = p.cm_state
        res['wd_status'] = p.wd_status
        res['act'] = p.act_copy()
        res['gt'] = [g[:4] for g in r.gt_copy()]
        res['clock_series'] = r.clock_series[::5]
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    finally:
        res['rec'] = rec
        if p is not None:
            p.stop_injecting()
        if r is not None:
            r.release_cmd()
            r.destroy()
        rclpy.try_shutdown()
        for name, s in list(procs.items()):
            res['stops'][name] = s.stop()
        res['stops']['killed_groups_alive'] = [k.group_alive() for k in killed] if 'killed' in dir() else []
        res['stops']['sim'] = sim.stop()
        res['sim_gz_stop'], res['sim_escalations'] = sim.gz_stop, sim.escalations
        time.sleep(0.5)
        res['leftover_gz_servers'] = leftover_sim_processes()
        res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
        res['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        with open(os.path.join(OUT, a.run_id + '.json'), 'w') as f:
            json.dump(res, f, default=str)
        print('run %s: error=%s stops=%s counts=%s' % (a.run_id, res['error'], res['stops'],
                                                       {k: len(v) for k, v in rec.items()}))


if __name__ == '__main__':
    main()
