"""Task 10B.1 measured session (evidence tool, outside src/): see results/task10b_1/PREREGISTRATION.md.

One launch of nav2_headless.launch.py plus sensor_health_demo.launch.py (live monitor, isolated fault injectors, faulted
monitor), the Gazebo GUI client and RViz. Phase 1: two in-place rotations on /cmd_vel_nav with an IMU bias (segment A) and
an odometry offset (segment B) on the isolated /rar_fault/* streams. Phase 2: one Nav2 goal (scenario 'around') after the
diagnostics recovered. Both GUI windows are captured to H.264 with xcapture.py. Nothing here publishes on /cmd_vel,
/scan, /imu or /odom; the only command source is the existing /cmd_vel_nav test-injection convention.

  python3 results/task10b_1/tools/session_run.py --run-id t10b1_r01 --domain 225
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
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
OUT = os.path.join(HERE, '..', 'run')
VID = os.path.join(HERE, '..', 'video')
XCAP = os.path.join(HERE, 'xcapture.py')
PREREG = os.path.join(HERE, '..', 'PREREGISTRATION.md')
WARMUP_S, SEG_A, SEG_B = 20.0, 10.5, 10.5
IMU_WIN, ODOM_WIN = (4.0, 8.0, 0.10), (18.0, 22.0, -0.10)         # offsets from T_m: start, end, value
SEG_B_START = 14.0
W_CMD = 0.5
GOAL_SCENARIO = 'around'
WHITE, GREEN, RED, YELLOW = [255, 255, 255], [120, 255, 120], [120, 120, 255], [0, 255, 255]   # r02: brighter (BGR)


def sha256(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run-id', required=True)
    ap.add_argument('--domain', type=int, required=True)
    ap.add_argument('--nav-only', action='store_true', help='r02: no fault injection and no Phase 1 motion, goal only')
    a = ap.parse_args()
    if not 0 <= a.domain <= 232:
        sys.exit('invalid domain id')
    os.makedirs(OUT, exist_ok=True)
    if os.path.exists(os.path.join(OUT, a.run_id + '.json')) or glob.glob(os.path.join(VID, a.run_id + '*')):
        sys.exit('refusing to overwrite %s' % a.run_id)
    prereg_hash = sha256(PREREG)
    if prereg_hash not in open(os.path.join(HERE, '..', 'prereg_hash_log.txt')).read():
        sys.exit('pre-registration hash %s is not in prereg_hash_log.txt' % prereg_hash)
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseStamped, Twist
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rar_sim_bringup import nav2_checks as nc
    from rar_sim_bringup import nav2_experiment as ne
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    from ament_index_python.packages import get_package_share_directory

    share = get_package_share_directory('rar_sim_bringup')
    omap = nc.OccupancyMap(os.path.join(share, 'maps', 'tb3_sandbox.yaml'))
    env = sim_env(a.domain, 'rar_t10b1_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    log = lambda name: os.path.join(OUT, '%s_%s.log' % (name, a.run_id))     # noqa: E731
    src_ok = subprocess.run(['sha256sum', '--quiet', '-c', 'results/task10b/final_source/file_sha256.txt'], cwd=ROOT,
                            capture_output=True, text=True)
    res = {'run_id': a.run_id, 'domain_id': a.domain, 'source': source_identity(), 'prereg_sha256': prereg_hash,
           'task10b_source_hashes_match': src_ok.returncode == 0, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
           'gui_config_sha256': sha256(os.path.join(VID, 'gz_gui.config')),
           'rviz_config_sha256': sha256(os.path.join(VID, 'rviz_view.rviz')),
           'events': [], 'error': None, 'captures': {}, 'screenshots': []}
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py'], env, log('launch_nav2'))
    demo = None
    procs = {}
    hud_path = os.path.join(tempfile.gettempdir(), 'rar_t10b1_hud_%s.json' % a.run_id)

    def spawn(name, cmd, **kw):
        procs[name] = subprocess.Popen(cmd, env=env, stdout=open(log(name), 'w'), stderr=subprocess.STDOUT,
                                       start_new_session=True, **kw)

    st = {'phase': 'Start-up', 'goal': None, 'result': None, 'stop': False, 'shots': set(), 'goal_t0': None, 'T_m': None}
    latest, diag = {}, []
    sim.start()
    rclpy.init()
    r = p = node = None
    try:
        r = Recorder()
        p = ne.Nav2Probe(r)
        node = r.node

        def event(name, **kw):
            res['events'].append(dict(name=name, sim=round(r.clock or 0.0, 3), wall=round(time.monotonic(), 4), **kw))

        def on_diag(topic):
            def cb(arr):
                wall = time.monotonic()
                for s in arr.status:
                    kv = {x.key: x.value for x in s.values}
                    rec = {'topic': topic, 't': round(arr.header.stamp.sec + arr.header.stamp.nanosec * 1e-9, 6),
                           'wall': round(wall, 4), 'name': s.name, 'state': kv.get('state'), 'reasons': kv.get('reasons'),
                           'residual': kv.get('residual_rad_s'), 'clock_stalled': kv.get('clock_stalled')}
                    diag.append(rec)
                    if s.name.endswith('yaw_rate_consistency'):
                        latest[topic] = rec
            return cb
        node.create_subscription(DiagnosticArray, '/diagnostics', on_diag('/diagnostics'), 100)
        node.create_subscription(DiagnosticArray, '/rar_fault/diagnostics', on_diag('/rar_fault/diagnostics'), 100)
        marker_pub = node.create_publisher(PoseStamped, '/rar_demo/goal_marker', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cmd_pub = node.create_publisher(Twist, '/cmd_vel_nav', 10)

        t_launch = time.monotonic()
        if _wait_ready(r, True, 90.0) is None:
            raise RuntimeError('sensor streams not ready within 90 s')
        deadline = time.monotonic() + 90.0
        while time.monotonic() < deadline:
            r.spin(1.0)
            if open(log('launch_nav2'), errors='replace').read().count('Managed nodes are active') >= 2:
                break
        res['nav2_active_s'] = time.monotonic() - t_launch
        # GUI client and RViz (display only), then wait for the windows
        spawn('gz_gui', ['gz', 'sim', '-g', '--gui-config', os.path.join(VID, 'gz_gui.config')])
        spawn('rviz', ['ros2', 'run', 'rviz2', 'rviz2', '-d', os.path.join(VID, 'rviz_view.rviz'),
                       '--ros-args', '-p', 'use_sim_time:=true'])
        sys.path.insert(0, HERE)
        import xcapture
        d = xcapture.open_display()
        t0 = time.monotonic()
        wins = {}
        while time.monotonic() - t0 < 60 and len(wins) < 2:
            r.spin(0.5)
            for key, name in (('gazebo', 'Gazebo Sim'), ('rviz', 'RViz')):
                w = xcapture.find(d, name)
                if w:
                    wins[key] = w
        res['windows'] = {k: [hex(v[0]), v[1], v[2], v[3]] for k, v in wins.items()}
        if len(wins) < 2:
            raise RuntimeError('GUI windows not found: %s' % sorted(wins))
        r.spin(8.0)                                               # let both GUIs finish loading
        m, ac = ne.stationary(r, p, omap, log('launch_nav2'))
        res['stationary_checks'] = nc.evaluate_stationary(m)
        res['stationary_gate_passed'] = nc.gate_passes(res['stationary_checks'])
        if not res['stationary_gate_passed']:
            raise RuntimeError('stationary gate failed')
        own = node.get_name()
        res['cmd_routing'] = {t: sorted(x.node_name for x in node.get_publishers_info_by_topic(t) if x.node_name != own)
                              for t in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel')}

        # schedules from the clock now; T_m is the start of segment A
        T_m = round(r.clock + (12.0 if a.nav_only else WARMUP_S), 1)
        st['T_m'] = None if a.nav_only else T_m
        res['nav_only'] = a.nav_only
        imu_sched = json.dumps([{'kind': 'bias', 'start_s': T_m + IMU_WIN[0], 'end_s': T_m + IMU_WIN[1], 'value': IMU_WIN[2]}])
        odom_sched = json.dumps([{'kind': 'bias', 'start_s': T_m + ODOM_WIN[0], 'end_s': T_m + ODOM_WIN[1],
                                  'value': ODOM_WIN[2]}])
        if a.nav_only:
            imu_sched = odom_sched = '[]'
        res.update({'T_m': T_m, 'imu_schedule': imu_sched, 'odom_schedule': odom_sched,
                    'windows_sim': None if a.nav_only else {'imu_bias': [T_m + IMU_WIN[0], T_m + IMU_WIN[1], IMU_WIN[2]],
                                    'odom_bias': [T_m + ODOM_WIN[0], T_m + ODOM_WIN[1], ODOM_WIN[2]],
                                    'segment_a': [T_m, T_m + SEG_A, +W_CMD],
                                    'segment_b': [T_m + SEG_B_START, T_m + SEG_B_START + SEG_B, -W_CMD]}})
        demo = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'sensor_health_demo.launch.py', 'lidar_schedule:=[]',
                           'imu_schedule:=' + imu_sched, 'odom_schedule:=' + odom_sched], env, log('launch_demo'))
        demo.start()
        event('demo_started', T_m=T_m)

        def rtf():
            cs = r.clock_series[-600:]
            return (cs[-1][1] - cs[0][1]) / max(cs[-1][0] - cs[0][0], 1e-6) if len(cs) > 10 else 0.0

        def gt_rate():
            g = r.gt_copy()
            if len(g) < 5:
                return 0.0
            j = max((i for i in range(len(g) - 1) if g[-1][0] - g[i][0] >= 0.4), default=0)
            dy = math.atan2(math.sin(g[-1][3] - g[j][3]), math.cos(g[-1][3] - g[j][3]))
            return dy / max(g[-1][0] - g[j][0], 1e-6)

        def fmt(rec):
            if not rec:
                return 'n/a'
            x = float(rec['residual']) if rec['residual'] not in (None, '') else None
            return '%s%s' % (rec['state'], ' r=%+.3f' % x if x is not None else '')

        def hud_loop():
            while not st['stop']:
                try:
                    t = r.clock or 0.0
                    od = r.odom[-1] if r.odom else None
                    g = r.gt_copy()[-1] if r.gt_copy() else None
                    Tm = st['T_m']
                    fault = 'none active'
                    col = WHITE
                    if Tm and Tm + IMU_WIN[0] <= t < Tm + IMU_WIN[1]:
                        fault, col = 'IMU yaw-rate bias +0.10 rad/s ACTIVE (on isolated /rar_fault/imu)', RED
                    elif Tm and Tm + ODOM_WIN[0] <= t < Tm + ODOM_WIN[1]:
                        fault, col = 'odometry yaw-rate offset -0.10 rad/s ACTIVE (on isolated /rar_fault/odom)', RED
                    live, flt = latest.get('/diagnostics'), latest.get('/rar_fault/diagnostics')
                    l1 = '%s   sim t=%.1f s   RTF %.2f' % (st['phase'], t, rtf())
                    if st['goal'] is not None and g is not None:
                        gx, gy, _ = st['goal']
                        l1 = '%s   sim t=%.1f s' % (st['phase'], t)
                        l1b = 'goal (%.2f, %.2f): GT distance %.2f m   Nav2 action result: %s   RTF %.2f' % (
                            gx, gy, math.hypot(gx - g[1], gy - g[2]), st['result'] or 'running', rtf())
                    else:
                        l1b = None
                    l2 = 'odometry yaw rate %+.2f rad/s | ground-truth yaw rate %+.2f rad/s' % (od[5] if od else 0.0, gt_rate())
                    l3 = 'injected fault: ' + fault
                    l4 = 'consistency  clean stream: %s | faulted stream: %s' % (fmt(live), fmt(flt))
                    bad = flt and flt['state'] == 'SUSPECT'
                    lines = [[l1, YELLOW]] + ([[l1b, YELLOW]] if l1b else []) + [
                        [l2, WHITE], [l3, col], [l4, RED if bad else GREEN]]
                    tmp = hud_path + '.tmp'
                    json.dump({'lines': lines}, open(tmp, 'w'))
                    os.replace(tmp, hud_path)
                    # screenshots at fixed moments (visual material only)
                    shots = []
                    if Tm and st['phase'].startswith('Phase 1') and t >= Tm + 6.5:
                        shots.append('p1_imu_fault_active')
                    if Tm and st['phase'].startswith('Phase 1') and t >= Tm + 20.0:
                        shots.append('p1_odom_fault_active')
                    if st['goal_t0'] is not None and t >= st['goal_t0'] + 8.0 and st['result'] is None:
                        shots.append('p2_nav2_en_route')
                    for nm in shots:
                        if nm not in st['shots']:
                            st['shots'].add(nm)
                            for key, title in (('gazebo', 'Gazebo Sim'), ('rviz', 'RViz')):
                                fn = os.path.join(VID, '%s_%s_%s.png' % (a.run_id, nm, key))
                                subprocess.Popen([sys.executable, XCAP, 'shot', title, fn], env=env,
                                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                                res['screenshots'].append(fn)
                except Exception:  # noqa: BLE001 - display only
                    pass
                time.sleep(0.2)
        json.dump({'lines': [['starting', WHITE]]}, open(hud_path, 'w'))
        hud = threading.Thread(target=hud_loop, daemon=True)
        hud.start()

        def spin_until(t_sim):
            guard = time.monotonic() + 600
            while (r.clock or 0.0) < t_sim and time.monotonic() < guard:
                rclpy.spin_once(node, timeout_sec=0.02)

        st['phase'] = 'Warm-up: robot at rest, monitors starting'
        spin_until(T_m - 5.0)
        st['phase'] = 'Nav2 demonstration: robot at rest, monitors running (no fault injected)' if a.nav_only else st['phase']
        res['demo_ready_before_T_m'] = {k: bool(latest.get(k)) for k in ('/diagnostics', '/rar_fault/diagnostics')}
        for key in ('gazebo', 'rviz'):                       # start capture 5 s before the first motion
            base = os.path.join(VID, '%s_%s' % (a.run_id, key))
            spawn('cap_' + key, [sys.executable, XCAP, 'record', {'gazebo': 'Gazebo Sim', 'rviz': 'RViz'}[key],
                                 base + '.mp4', '0', '--fps', '10', '--width', '1280', '--times', base + '_frames.csv',
                                 '--hud', hud_path])
            res['captures'][key] = {'mp4': base + '.mp4', 'frames_csv': base + '_frames.csv'}
        event('capture_started')
        spin_until(T_m)

        def rotate(w, duration, label):
            st['phase'] = 'Phase 1: sustained in-place turn (%s)' % label
            tw = Twist()
            tw.angular.z = w
            t_start = r.clock
            event('segment_start', label=label, w_cmd=w, t_cmd_start=t_start)
            last = -1.0
            while r.clock < t_start + duration:
                if r.clock - last >= 0.05:
                    cmd_pub.publish(tw)
                    last = r.clock
                rclpy.spin_once(node, timeout_sec=0.01)
            tw.angular.z = 0.0
            t1 = r.clock
            while r.clock < t1 + 1.0:
                if r.clock - last >= 0.05:
                    cmd_pub.publish(tw)
                    last = r.clock
                rclpy.spin_once(node, timeout_sec=0.01)
            event('segment_end', label=label)
        if a.nav_only:
            spin_until(T_m + 6.0)
        else:
            rotate(+W_CMD, SEG_A, 'segment A, IMU fault test')
            st['phase'] = 'Phase 1: rest between segments'
            spin_until(T_m + SEG_B_START)
            rotate(-W_CMD, SEG_B, 'segment B, odometry fault test')
        st['phase'] = 'Waiting for diagnostics to recover (robot at rest)'
        t_rest = r.clock
        ok_since = None
        while r.clock < t_rest + 25.0:
            rclpy.spin_once(node, timeout_sec=0.02)
            a_, b_ = latest.get('/diagnostics'), latest.get('/rar_fault/diagnostics')
            rest = r.odom and abs(r.odom[-1][5]) < 0.01 and abs(r.odom[-1][4]) < 0.01
            if a_ and b_ and a_['state'] == b_['state'] == 'CONSISTENT' and rest:
                ok_since = ok_since if ok_since is not None else r.clock
                if r.clock - ok_since >= 2.0:
                    break
            else:
                ok_since = None
        res['recovered_before_goal'] = ok_since is not None and r.clock - ok_since >= 2.0
        event('phase1_done', recovered=res['recovered_before_goal'])
        res['pre_goal_gt'] = list(r.gt_copy()[-1][:4])
        if res['recovered_before_goal']:
            sc = nc.SCENARIOS[GOAL_SCENARIO]
            gp = PoseStamped()
            gp.header.frame_id = 'map'
            gp.pose.position.x, gp.pose.position.y = sc['goal'][0], sc['goal'][1]
            gp.pose.orientation.z, gp.pose.orientation.w = math.sin(sc['goal'][2] / 2), math.cos(sc['goal'][2] / 2)
            marker_pub.publish(gp)
            st['phase'] = ('Nav2 NavigateToPose (no fault injected in this run)' if a.nav_only
                           else 'Phase 2: Nav2 NavigateToPose (no fault active)')
            st['goal'] = sc['goal']
            st['goal_t0'] = r.clock
            event('goal_sent', goal=list(sc['goal']))
            # scenario() = footprint check, goal, ground-truth validation (as in Tasks 7-8.3); no spawn, no params change
            gm = ne.scenario(r, p, ac, sc, omap, log('launch_nav2'), None)
            st['result'] = gm.get('status')
            res['goal'] = gm
            res['scenario_checks'] = nc.evaluate_scenario(gm) if gm.get('accepted') else []
            event('goal_result', status=gm.get('status'))
        else:
            st['phase'] = 'Phase 2 skipped: diagnostics did not recover'
        r.spin(0.5)
        st['phase'] = 'Finished'
        r.spin(2.0)
        for nm in ('final',):
            for key, title in (('gazebo', 'Gazebo Sim'), ('rviz', 'RViz')):
                fn = os.path.join(VID, '%s_%s_%s.png' % (a.run_id, nm, key))
                subprocess.run([sys.executable, XCAP, 'shot', title, fn], env=env, capture_output=True, timeout=20)
                res['screenshots'].append(fn)
        # raw data for the analysis
        res['raw'] = {'imu': [(x[0], x[3], x[9]) for x in r.imu], 'odom': [(x[0], x[4], x[5], x[7], x[3]) for x in r.odom],
                      'gt': [x[:4] for x in r.gt_copy()], 'clock_series': r.clock_series[::5]}
        res['diagnostics'] = diag
        res['cmd_vel_nav_pubs_end'] = sorted(x.node_name for x in node.get_publishers_info_by_topic('/cmd_vel_nav'))
        res['end_sim_s'] = r.clock
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    finally:
        st['stop'] = True
        for key in ('gazebo', 'rviz'):
            pr = procs.get('cap_' + key)
            if pr is not None and pr.poll() is None:
                pr.send_signal(signal.SIGINT)
        for key in ('gazebo', 'rviz'):
            pr = procs.get('cap_' + key)
            if pr is not None:
                try:
                    pr.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    pr.kill()
                res['captures'].setdefault(key, {})['returncode'] = pr.returncode
        for name in ('gz_gui', 'rviz'):
            pr = procs.get(name)
            if pr is not None and pr.poll() is None:
                os.killpg(pr.pid, signal.SIGTERM)
        time.sleep(1.0)
        if p is not None:
            p.stop_injecting()
        if r is not None:
            r.release_cmd()
            r.destroy()
        rclpy.shutdown()
        if demo is not None:
            res['demo_stop'] = demo.stop()
            res['demo_escalations'] = demo.escalations
        res['sim_stop'] = sim.stop()
        res['sim_gz_stop'] = sim.gz_stop
        res['sim_escalations'] = sim.escalations
        for _ in range(25):                       # the GUI processes need a moment to exit after SIGTERM
            if not [x for x in subprocess.run(['pgrep', '-af', 'gz sim -g|rviz2'], capture_output=True,
                                              text=True).stdout.splitlines() if 'pgrep' not in x]:
                break
            time.sleep(0.5)
        res['leftover_gz_servers'] = leftover_sim_processes()
        res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
        res['gui_leftovers'] = [x for x in subprocess.run(['pgrep', '-af', 'gz sim -g|rviz2'], capture_output=True,
                                                          text=True).stdout.splitlines() if 'pgrep' not in x]
        res['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        with open(os.path.join(OUT, a.run_id + '.json'), 'w') as f:
            json.dump(res, f, indent=1, default=str)
        print('run %s: error=%s, stationary_gate=%s, recovered=%s, goal=%s' % (
            a.run_id, res['error'], res.get('stationary_gate_passed'), res.get('recovered_before_goal'),
            (res.get('goal') or {}).get('status')))


if __name__ == '__main__':
    main()
