"""Task 6.1: bounded stale-command and crash experiments for the actuator-side command watchdog.

Modes (pre-registered in results/task6_1/PREREGISTRATION.md):
  plant     sim_headless: stale stops after a source SIGKILL (forward, +rotation, -rotation), resume after a
            timeout, then SIGKILL of ros_gz_bridge while a source is still publishing
  control   the same forward trial with the no-watchdog model (turtlebot3_waffle_imu_sep288): negative control
  smoother  nav2_headless: inject +0.5 rad/s on cmd_vel_nav, SIGKILL velocity_smoother
  chain     nav2_headless: inject 0.15 m/s on cmd_vel_nav, SIGKILL the source (the smoother must stop it); inject
            again, SIGKILL collision_monitor (the final ROS /cmd_vel publisher)
  stop      Stage 5: explicit `rar_move --stop` trials, --variant plant | nav2 | competing | no_bridge
  failclosed  the watchdog model with one deliberate defect (FAILCLOSED_VARIANTS: invalid, malformed, oversized or
            missing <timeout>, or an unloadable plugin): a 0.2 m/s source must not move the robot (Task 6.1
            Amendment 2, Task 6.7). --variant valid_control is the unmodified model through the same path, and must
            move (positive control of the trial)
Plant observations (ground truth, wheel joint velocities, watchdog input/output, status, clock) use gz-transport
directly, so they do not depend on ros_gz_bridge. Every run stops its own launch and kills only processes it started
(or the named simulation process it injects a fault into).

  ros2 run rar_sim_bringup rar_watchdog_experiment run --mode plant --run-id wd_plant_01 --domain-id 170
  python3 -m rar_sim_bringup.watchdog_experiment source --topic /cmd_vel --linear 0.2    # test command source
"""

import argparse
import datetime
import glob
import gzip
import hashlib
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

from rar_sim_bringup import watchdog_checks as wc

ZERO_FIRST = 3.0     # s (wall) of zero commands from each stale-trial source before it moves
MODELS = {'rar': 'turtlebot3_waffle_rar.sdf.xacro', 'sep288': 'turtlebot3_waffle_imu_sep288.sdf.xacro'}
GT_TOPIC = '/world/default/dynamic_pose/info'
ROBOT = 'turtlebot3_waffle'
KILL_PATTERNS = {'bridge': 'ros_gz_bridge/parameter_bridge', 'smoother': 'nav2_velocity_smoother/velocity_smoother',
                 'collision_monitor': 'nav2_collision_monitor/collision_monitor'}
LAUNCH_EXE = {'bridge': 'parameter_bridge', 'smoother': 'velocity_smoother', 'collision_monitor': 'collision_monitor'}
# failclosed variants: (text in the watchdog model, replacement, plugin expected to load, launch-log pattern of the defect)
_TIMEOUT = '<timeout>0.25</timeout>'
FAILCLOSED_VARIANTS = {
    'invalid_config': (_TIMEOUT, '<timeout>-1</timeout>', False, 'invalid configuration'),
    'malformed_timeout': (_TIMEOUT, '<timeout>0.25s</timeout>', False, 'invalid configuration'),
    'oversized_timeout': (_TIMEOUT, '<timeout>1e9</timeout>', False, 'invalid configuration'),
    'missing_timeout': (_TIMEOUT, '', False, 'invalid configuration'),
    # input = output as gz-transport resolves it (trailing slash): would make the watchdog consume its own output
    'aliased_topics': ('<input_topic>$(arg namespace)/cmd_vel</input_topic>',
                       '<input_topic>$(arg namespace)/cmd_vel_guarded/</input_topic>', False, 'invalid configuration'),
    'missing_plugin': ('filename="rar_cmd_vel_watchdog"', 'filename="rar_cmd_vel_watchdog_missing"', False,
                       'rar_cmd_vel_watchdog_missing'),
    'valid_control': (_TIMEOUT, _TIMEOUT, True, None),
}


# --- test command source (separate process, so a SIGKILL is a real publisher crash) --------------------------------
def source_main(argv):
    ap = argparse.ArgumentParser(prog='watchdog_experiment source')
    ap.add_argument('--topic', default='/cmd_vel')
    ap.add_argument('--linear', type=float, default=0.0)
    ap.add_argument('--angular', type=float, default=0.0)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--max-wall', type=float, default=60.0, help='exit (without a zero) after this many seconds')
    ap.add_argument('--name', default='rar_cmd_source')
    ap.add_argument('--zero-first', type=float, default=0.0, help='publish zero for this many seconds first')
    a = ap.parse_args(argv)
    if abs(a.linear) > 0.2 or abs(a.angular) > 1.0:      # same bounds as rar_move
        print('source: command outside |v| <= 0.2, |w| <= 1.0', file=sys.stderr)
        return 2
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init()
    node = rclpy.create_node(a.name)
    pub = node.create_publisher(Twist, a.topic, 10)
    end = time.monotonic() + 10.0
    while pub.get_subscription_count() < 1 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if pub.get_subscription_count() < 1:
        print('NOMATCH', flush=True)
        return 6
    print('MATCHED', flush=True)
    tw = Twist()
    tw.linear.x, tw.angular.z = a.linear, a.angular
    period, nxt, stop = 1.0 / a.rate, time.monotonic(), time.monotonic() + a.max_wall
    move_at = time.monotonic() + a.zero_first
    while time.monotonic() < stop:
        pub.publish(tw if time.monotonic() >= move_at else Twist())
        nxt += period
        time.sleep(max(0.0, nxt - time.monotonic()))
    return 0


# --- observers -------------------------------------------------------------------------------------------------
class GzObserver:
    """gz-transport subscriptions; every series is stamped in simulation seconds."""

    def __init__(self):
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.stringmsg_pb2 import StringMsg
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node
        self.lock = threading.Lock()
        self.now = None
        self.clock_wall = []
        self.gt, self.wheels, self.act, self.obs_in, self.status = [], [], [], [], []
        self.node = Node()
        self.node.subscribe(Clock, '/clock', self._on_clock)
        self.node.subscribe(Pose_V, GT_TOPIC, self._on_gt)
        self.node.subscribe(Model, '/joint_states', self._on_js)
        self.node.subscribe(Twist, '/cmd_vel_guarded', self._on_act)
        self.node.subscribe(Twist, '/cmd_vel', self._on_in)
        self.node.subscribe(StringMsg, '/cmd_vel_watchdog/status', self._on_status)

    @staticmethod
    def _t(h):
        return h.stamp.sec + h.stamp.nsec * 1e-9

    def _on_clock(self, m):
        t = m.sim.sec + m.sim.nsec * 1e-9
        with self.lock:
            self.now = t
            if not self.clock_wall or time.monotonic() - self.clock_wall[-1][0] >= 0.5:
                self.clock_wall.append((time.monotonic(), t))

    def _on_gt(self, m):
        from rar_sim_bringup.motion_stats import yaw_from_quaternion
        for p in m.pose:
            if p.name == ROBOT:
                o = p.orientation
                with self.lock:
                    self.gt.append((self._t(m.header), p.position.x, p.position.y,
                                    yaw_from_quaternion(o.x, o.y, o.z, o.w)))
                return

    def _on_js(self, m):
        v = {j.name: j.axis1.velocity for j in m.joint}
        if 'wheel_left_joint' in v and 'wheel_right_joint' in v:
            with self.lock:
                self.wheels.append((self._t(m.header), v['wheel_left_joint'], v['wheel_right_joint']))

    def _on_act(self, m):
        kv = {d.key: list(d.value) for d in m.header.data}
        tl = (kv.get('t_last_input') or ['none'])[0]
        with self.lock:
            self.act.append((self._t(m.header), m.linear.x, m.angular.z, (kv.get('rar_watchdog') or [''])[0],
                             None if tl == 'none' else float(tl), self.now))

    def _on_in(self, m):
        with self.lock:
            self.obs_in.append((self.now, m.linear.x, m.angular.z))

    def _on_status(self, m):
        with self.lock:
            self.status.append((self._t(m.header), m.data))

    def snapshot(self, t0=None, t1=None):
        def cut(xs):
            return [x for x in xs if (t0 is None or x[0] is None or x[0] >= t0) and (t1 is None or x[0] is None
                                                                                   or x[0] <= t1)]
        with self.lock:
            return {'gt': cut(self.gt), 'wheels': cut(self.wheels), 'act': cut(self.act), 'obs_in': cut(self.obs_in),
                    'status': cut(self.status)}


class RosObserver:
    """ROS-side publication of /cmd_vel (and the Nav2 chain topics), stamped with the gz observer clock."""

    def __init__(self, gz, topics=('/cmd_vel',)):
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('rar_wd_observer')
        self.series = {t: [] for t in topics}
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        for t in topics:
            self.node.create_subscription(Twist, t, lambda m, t=t: self.series[t].append(
                (gz.now, m.linear.x, m.angular.z)), q)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def graph(self, topic):
        own = self.node.get_name()
        return {'publishers': sorted(p.node_name for p in self.node.get_publishers_info_by_topic(topic)
                                     if p.node_name != own),
                'subscribers': sorted(s.node_name for s in self.node.get_subscriptions_info_by_topic(topic)
                                      if s.node_name != own)}

    def close(self):
        self.ex.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown()


# --- helpers -----------------------------------------------------------------------------------------------------
def _sha256(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def _git_rev():
    here = os.path.dirname(os.path.abspath(__file__))
    out = subprocess.run(['git', '-C', here, 'rev-parse', 'HEAD'], capture_output=True, text=True)
    dirty = subprocess.run(['git', '-C', here, 'status', '--porcelain'], capture_output=True, text=True)
    return {'head': out.stdout.strip(), 'dirty': bool(dirty.stdout.strip())}


def wait_sim(gz, dt, wall_factor=4.0):
    t0 = gz.now
    guard = time.monotonic() + wall_factor * dt + 5.0
    while gz.now < t0 + dt and time.monotonic() < guard:
        time.sleep(0.01)
    return gz.now


def gz_publishers(gz, topic):
    """Number of gz-transport publishers known to the observer (the Python binding exposes no address)."""
    return len(gz.node.topic_info(topic)[0])


def gz_topic_cli(topic, env):
    """`gz topic -i`: publisher and subscriber addresses (one per process). Slow (seconds): stationary phase only."""
    out = subprocess.run(['gz', 'topic', '-i', '-t', topic], capture_output=True, text=True, env=env, timeout=30).stdout
    res, sec = {'publishers': [], 'subscribers': []}, None
    for ln in out.splitlines():
        if 'Publishers' in ln:
            sec = 'publishers'
        elif 'Subscribers' in ln:
            sec = 'subscribers'
        elif ln.strip().startswith('tcp://') and sec:
            res[sec].append(ln.strip().split(',')[0])
    return res


def routing_check(ctx):
    """Once per launch, robot stationary: the DiffDrive input topic is published only by the Gazebo server process
    (the one that also publishes the watchdog status), and the watchdog input only by another process (the bridge)."""
    env = ctx['env']
    r = {t: gz_topic_cli(t, env) for t in ('/cmd_vel', '/cmd_vel_guarded', '/cmd_vel_watchdog/status')}
    g, st, c = r['/cmd_vel_guarded'], r['/cmd_vel_watchdog/status'], r['/cmd_vel']
    r['ok'] = (len(g['publishers']) == 1 and g['publishers'] == st['publishers'] and g['publishers'][0] in
               g['subscribers'] and len(c['publishers']) == 1 and c['publishers'] != g['publishers']
               and g['publishers'][0] in c['subscribers'])
    return r


def ownership(ctx, expected):
    """Single owner of each command interface. Killed test sources can linger in the ROS graph until their DDS lease
    expires; they are listed separately as ghosts (their PIDs are known dead) and not counted as owners."""
    ros, gz = ctx['ros'], ctx['gz']
    o = {'ros_cmd_vel': ros.graph('/cmd_vel'), 'gz_cmd_vel_pubs': gz_publishers(gz, '/cmd_vel')}
    if ctx['watchdog']:
        o['gz_cmd_vel_guarded_pubs'] = gz_publishers(gz, '/cmd_vel_guarded')
    pubs = o['ros_cmd_vel']['publishers']
    o['ghosts'] = [p for p in pubs if p in ctx['dead_sources']]
    live = [p for p in pubs if p not in ctx['dead_sources']]
    ok = live == [expected] and o['ros_cmd_vel']['subscribers'] == ['ros_gz_bridge'] and o['gz_cmd_vel_pubs'] == 1
    if ctx['watchdog']:
        ok = ok and o['gz_cmd_vel_guarded_pubs'] == 1
    o['expected_ros_publisher'] = expected
    o['single_owner'] = ok
    return o


class Source:
    def __init__(self, env, topic, v, w, name='rar_cmd_source', max_wall=60.0, zero_first=0.0):
        self.name = name
        self.cmd = [sys.executable, '-m', 'rar_sim_bringup.watchdog_experiment', 'source', '--topic', topic,
                    '--linear', str(v), '--angular', str(w), '--max-wall', str(max_wall), '--name', name,
                    '--zero-first', str(zero_first)]
        self.p = subprocess.Popen(self.cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.matched = threading.Event()
        self.lines = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for ln in self.p.stdout:
            self.lines.append(ln.rstrip())
            if ln.startswith('MATCHED'):
                self.matched.set()

    def kill(self, ctx=None):
        if self.p.poll() is None:
            os.kill(self.p.pid, signal.SIGKILL)
        self.p.wait(timeout=10)
        if ctx is not None:
            ctx['dead_sources'].add(self.name)
        return self.p.returncode


def wait_first_input(gz, t_from, wall_s=10.0):
    """Sim time at which the first non-zero command reached the watchdog input (gz /cmd_vel) after t_from."""
    end = time.monotonic() + wall_s
    while time.monotonic() < end:
        with gz.lock:
            hit = next((o for o in gz.obs_in if o[0] is not None and o[0] >= t_from
                        and not wc.is_zero_cmd(o[1], o[2])), None)
        if hit:
            return hit[0]
        time.sleep(0.01)
    return None


def kill_named(pgid, name):
    pids = subprocess.run(['pgrep', '-g', str(pgid), '-f', KILL_PATTERNS[name]], capture_output=True,
                          text=True).stdout.split()
    for pid in pids:
        try:
            os.kill(int(pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
    return pids


def _alive(pid):
    try:
        with open('/proc/%s/stat' % pid) as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


# --- trials ------------------------------------------------------------------------------------------------------
def stale_trial(ctx, label, topic, v, w, drive_s=2.0, kill='source', observe_s=4.0, evaluate='watchdog'):
    gz, env = ctx['gz'], ctx['env']
    rec = {'label': label, 'topic': topic, 'command': [v, w], 'kill': kill, 'evaluate': evaluate}
    src = Source(env, topic, v, w, name='rar_cmd_source_' + label, zero_first=ZERO_FIRST)
    if not src.matched.wait(15.0):
        src.kill(ctx)
        rec.update(error='source did not match a subscriber', source_out=src.lines[-5:])
        return rec
    rec['t_match'] = gz.now
    # Zero-velocity lead-in: confirm the single owner with the live source before any motion.
    expected = 'collision_monitor' if ctx['nav2'] else src.name
    end = time.monotonic() + ZERO_FIRST - 0.3
    pre = ownership(ctx, expected)
    while not pre['single_owner'] and time.monotonic() < end:
        time.sleep(0.1)
        pre = ownership(ctx, expected)
    rec['owners_pre'] = pre
    rec['t_first_input'] = wait_first_input(gz, rec['t_match'])
    if rec['t_first_input'] is None:
        src.kill(ctx)
        rec['error'] = 'no command reached the watchdog input within 10 s'
        return rec
    # Drive; sample ownership during motion: no other live publisher may appear on any command interface.
    t_end_drive = rec['t_first_input'] + drive_s
    guard = time.monotonic() + 4.0 * drive_s + 5.0
    during = []
    while gz.now < t_end_drive and time.monotonic() < guard:
        o = ownership(ctx, expected)
        during.append(o)
        time.sleep(0.2)
    others = sorted({p for o in during for p in o['ros_cmd_vel']['publishers']
                     if p != expected and p not in ctx['dead_sources']})
    gz_ok = all(o['gz_cmd_vel_pubs'] == 1 and o.get('gz_cmd_vel_guarded_pubs', 1) == 1 for o in during)
    rec['owners'] = dict(pre, during_samples=len(during), during_other_live_publishers=others, during_gz_ok=gz_ok,
                         single_owner=pre['single_owner'] and not others and gz_ok and bool(during))
    t_kill = gz.now
    wall_kill = time.monotonic()
    if kill == 'source':
        rec['killed_pids'] = [str(src.p.pid)]
        src.kill(ctx)
    else:
        rec['killed_pids'] = kill_named(ctx['pgid'], kill)
    rec['t_kill'], rec['wall_kill'] = t_kill, wall_kill
    wait_sim(gz, observe_s)
    t_end = gz.now
    rec['source_exit'] = src.kill(ctx)
    rec['killed_alive_after'] = [p for p in rec['killed_pids'] if _alive(p)]
    snap = gz.snapshot(rec['t_match'] - 0.5, t_end)
    act = [a[:5] for a in snap['act']]
    m = wc.stop_metrics(snap['gt'], snap['wheels'], act, snap['obs_in'], t_kill, t_end)
    rec['metrics'] = m
    if evaluate == 'watchdog':
        rec['checks'] = wc.evaluate_watchdog_stop(m, v, w)
    elif evaluate == 'smoother':
        rec['checks'] = wc.evaluate_smoother_stop(m, v, w)
    else:
        rec['checks'] = wc.evaluate_no_watchdog_control(m, v, w)
    if rec['owners'] is not None and evaluate != 'control':
        rec['checks'].append(wc._chk('O1', 'single owner: ROS /cmd_vel and gz command topics',
                                     rec['owners']['single_owner'], rec['owners'], 'one publisher each'))
    rec['ros'] = {t: [x for x in s if x[0] is not None and rec['t_match'] - 0.5 <= x[0] <= t_end]
                  for t, s in ctx['ros'].series.items()}
    ctx['raw'][label] = snap
    return rec


def resume_trial(ctx, label, v, w, drive_s=1.5, observe_s=3.0):
    """A stale stop, then a new source: the plant must move again, and stop again after the second loss."""
    first = stale_trial(ctx, label + '_first', '/cmd_vel', v, w, drive_s, 'source', observe_s)
    gz = ctx['gz']
    st0 = len([s for s in gz.snapshot()['status']])
    second = stale_trial(ctx, label + '_second', '/cmd_vel', v, w, drive_s, 'source', observe_s)
    dt = wc.resume_metrics(ctx['raw'][label + '_second']['gt'], second['t_first_input'], second['t_kill'],
                           v, w) if 't_kill' in second else None
    statuses = gz.snapshot()['status'][st0:]
    return {'label': label, 'first': first, 'second': second, 'resume_delay': dt,
            'checks': wc.evaluate_resume(dt), 'status_tail': [s[1] for s in statuses[-3:]]}


def stop_trial(ctx, label, w=0.5, delay=0.0, competing=False, kill_bridge=False, nav2_kill_smoother=False,
               observe_s=3.0):
    """Stage 5: rotate, lose the source (or keep it alive when `competing`), wait `delay` s (wall), `rar_move --stop`."""
    gz, env = ctx['gz'], ctx['env']
    topic = '/cmd_vel_nav' if nav2_kill_smoother else '/cmd_vel'
    rec = {'label': label, 'command': [0.0, w], 'delay': delay, 'competing': competing, 'kill_bridge': kill_bridge,
           'nav2_kill_smoother': nav2_kill_smoother}
    src = Source(env, topic, 0.0, w, name='rar_cmd_source_' + label)
    if not src.matched.wait(15.0):
        src.kill(ctx)
        rec['error'] = 'source did not match'
        return rec
    rec['t_match'] = gz.now
    rec['t_first_input'] = wait_first_input(gz, rec['t_match'])
    if rec['t_first_input'] is None:
        src.kill(ctx)
        rec['error'] = 'no command reached the drive input within 10 s'
        return rec
    wait_sim(gz, 2.0 - (gz.now - rec['t_first_input']))
    rec['t_loss'] = gz.now
    if nav2_kill_smoother:
        rec['killed_pids'] = kill_named(ctx['pgid'], 'smoother')
        src.kill(ctx)
        wait_sim(gz, 1.0)    # the robot keeps the held command (no watchdog in this model)
    elif kill_bridge:
        rec['killed_pids'] = kill_named(ctx['pgid'], 'bridge')
        src.kill(ctx)
    elif not competing:
        src.kill(ctx)
    time.sleep(delay)
    rec['graph_cmd_vel'] = ctx['ros'].graph('/cmd_vel')
    rec['t_stop_start'] = gz.now
    p = subprocess.Popen([sys.executable, '-m', 'rar_sim_bringup.manual_motion', '--stop'], env=env,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        out = p.communicate(timeout=60)[0]
    except subprocess.TimeoutExpired:
        p.kill()
        out = p.communicate()[0]
    rec['t_stop_exit'] = gz.now
    rec['stop_exit'], rec['stop_out'] = p.returncode, out.strip()[-400:]
    wait_sim(gz, observe_s)
    t_end = gz.now
    snap = gz.snapshot(rec['t_match'] - 0.5, t_end)
    rates = wc.gt_rates(snap['gt'])
    zero_in = next((o for o in snap['obs_in'] if o[0] is not None and o[0] >= rec['t_stop_start']
                    and wc.is_zero_cmd(o[1], o[2])), None)
    rec['t_zero_at_drive_input'] = zero_in[0] if zero_in else None
    rec['t_gt_still'] = wc.first_still(rates, rec['t_stop_start'], lambda r: r[1] <= wc.WD['gt_still_v']
                                       and abs(r[2]) <= wc.WD['gt_still_w'])
    before = [r for r in rates if r[0] <= rec['t_stop_start']]
    rec['gt_rate_before_stop'] = list(before[-1][1:]) if before else None
    at_exit = [r for r in rates if r[0] <= rec['t_stop_exit']]
    rec['gt_rate_at_exit'] = list(at_exit[-1][1:]) if at_exit else None
    rec['gt_end_rate'] = list(rates[-1][1:]) if rates else None
    rec['t_end'] = t_end
    rec['source_exit'] = src.kill(ctx)
    ctx['raw'][label] = snap
    rec['checks'] = evaluate_stop_trial(rec, w)
    return rec


def failclosed_trial(ctx, label, v=0.2, drive_s=3.0, expect_motion=False):
    gz, env = ctx['gz'], ctx['env']
    rec = {'label': label, 'command': [v, 0.0], 'expect_motion': expect_motion}
    src = Source(env, '/cmd_vel', v, 0.0, name='rar_cmd_source_' + label)
    if not src.matched.wait(15.0):
        src.kill(ctx)
        rec['error'] = 'source did not match'
        return rec
    rec['t_match'] = gz.now
    rec['t_first_input'] = wait_first_input(gz, rec['t_match'])   # reaches gz /cmd_vel even if nothing consumes it
    t0 = gz.now
    wait_sim(gz, drive_s)
    t1 = gz.now
    rec['source_exit'] = src.kill(ctx)
    snap = gz.snapshot(t0, t1)
    ctx['raw'][label] = snap
    from rar_sim_bringup.motion_stats import angle_diff
    g = snap['gt']
    disp = [abs(((b[1] - g[0][1]) ** 2 + (b[2] - g[0][2]) ** 2) ** 0.5) for b in g] if g else [None]
    rot = [abs(angle_diff(b[3], g[0][3])) for b in g] if g else [None]
    rec.update({'t0': t0, 't1': t1, 'gt_max_disp': max(disp), 'gt_max_rot': max(rot),
                'guarded_msgs': len(snap['act']), 'inputs_at_watchdog_input': len(snap['obs_in']),
                'max_wheel_speed': max((max(abs(x[1]), abs(x[2])) for x in snap['wheels']), default=None),
                'status_msgs_whole_run': len(gz.snapshot()['status'])})
    if expect_motion:   # positive control (Task 6.7): the same trial with a valid model must detect motion
        return dict(rec, checks=[
            wc._chk('M0', 'commands reached gz /cmd_vel', rec['inputs_at_watchdog_input'] > 0,
                    rec['inputs_at_watchdog_input'], '> 0'),
            wc._chk('M1', 'robot moved (GT max displacement)', bool(g) and rec['gt_max_disp'] >= 0.5 * v * drive_s,
                    rec['gt_max_disp'], 0.5 * v * drive_s),
            wc._chk('M2', 'commands published on the DiffDrive input', rec['guarded_msgs'] > 0, rec['guarded_msgs'],
                    '> 0')])
    rec['checks'] = [
        wc._chk('F0', 'commands reached gz /cmd_vel (the test really commanded)', rec['inputs_at_watchdog_input'] > 0,
                rec['inputs_at_watchdog_input'], '> 0'),
        wc._chk('F1', 'robot did not move (GT max displacement, rotation)', g and rec['gt_max_disp'] <= 0.005 and
                rec['gt_max_rot'] <= 0.01, [rec['gt_max_disp'], rec['gt_max_rot']], [0.005, 0.01]),
        wc._chk('F2', 'nothing published on the DiffDrive input', rec['guarded_msgs'] == 0, rec['guarded_msgs'], 0),
        wc._chk('F4', 'watchdog status topic silent', rec['status_msgs_whole_run'] == 0,
                rec['status_msgs_whole_run'], 0)]
    return rec


def evaluate_stop_trial(r, w):
    still = r['t_gt_still']
    stopped_at_exit = still is not None and still <= r['t_stop_exit']
    if r['competing'] or r['kill_bridge']:
        exp = (8,) if r['competing'] else (3, 7)     # bridge down: no /clock (3) or no acknowledged delivery (7)
        return [wc._chk('X5' if r['competing'] else 'X6', 'failure reported with exit %s' % '/'.join(map(str, exp)),
                        r['stop_exit'] in exp, r['stop_exit'], list(exp)),
                wc._chk('X7', 'robot really not stopped (so a non-zero exit is correct)', still is None,
                        r['gt_end_rate'], 'moving')]
    gb = wc.brake_time(0.0, w) + wc.WD['gt_margin']
    tz = r['t_zero_at_drive_input']
    b = r['gt_rate_before_stop']
    return [wc._chk('X0', 'robot was turning at the held command when --stop started', b is not None and
                    abs(b[1]) >= wc.WD['motion_valid_frac'] * abs(w), b, abs(w)),
            wc._chk('X1', 'rar_move --stop exit 0', r['stop_exit'] == 0, r['stop_exit'], 0),
            wc._chk('X2', 'zero reached the DiffDrive input (gz /cmd_vel)', tz is not None, tz, 'present'),
            wc._chk('X3', 'GT still after the zero and stays still', tz is not None and still is not None and
                    still - tz <= gb and r['t_end'] - still >= wc.WD['creep_window'],
                    (still - tz) if tz is not None and still is not None else None, gb),
            wc._chk('X4', 'success reported only after the robot was still', r['stop_exit'] != 0 or stopped_at_exit,
                    [still, r['t_stop_exit']], 'still <= exit')]


# --- launch and run ----------------------------------------------------------------------------------------------
def run(mode, domain_id, out_dir, run_id, prereg, variant=None, delays=(0.0,)):
    from ament_index_python.packages import get_package_share_directory
    from rar_sim_bringup import nav2_checks as nc
    from rar_sim_bringup.scenario_probe import _versions, sim_env
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.sim_process import SimSession, end_deadlocked_lifecycle_manager, leftover_sim_processes
    os.makedirs(out_dir, exist_ok=True)
    share = get_package_share_directory('rar_sim_bringup')
    nav2 = mode in ('smoother', 'chain') or (mode == 'stop' and variant == 'nav2')
    model = 'sep288' if mode == 'control' or (mode == 'stop' and variant in ('plant', 'nav2', 'no_bridge')) else 'rar'
    if mode == 'failclosed':
        model = variant
    env = sim_env(domain_id, 'rar_wd_%s_%d' % (run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(out_dir, 'launch_%s.log' % run_id)
    if mode == 'failclosed':
        # the default watchdog model with one deliberate defect, written to a temporary file (deleted at the end)
        with open(os.path.join(share, 'models', MODELS['rar'])) as f:
            text = f.read()
        old, new = FAILCLOSED_VARIANTS[model][:2]
        assert text.count(old) == 1
        fd, model_path = tempfile.mkstemp(prefix='rar_failclosed_', suffix='.sdf.xacro')
        with os.fdopen(fd, 'w') as f:
            f.write(text.replace(old, new))
        MODELS[model] = os.path.basename(model_path)
    else:
        model_path = os.path.join(share, 'models', MODELS[model])
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py' if nav2 else 'sim_headless.launch.py',
           'robot_sdf:=' + model_path]
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    res = {'run_id': run_id, 'mode': mode, 'variant': variant, 'model': MODELS[model], 'model_sha256': _sha256(model_path),
           'launch': cmd, 'started': datetime.datetime.now().isoformat(), 'domain_id': domain_id,
           'prereg_sha256': _sha256(prereg) if os.path.exists(prereg) else None, 'git': _git_rev(), 'source': source_identity(),
           'code_sha256': {f: _sha256(os.path.join(os.path.dirname(__file__), f))
                           for f in ('watchdog_checks.py', 'watchdog_experiment.py', 'manual_motion.py')},
           'params_sha256': _sha256(os.path.join(share, 'params', 'nav2_params.yaml')),
           'loadavg_at_start': open('/proc/loadavg').read().strip(), 'package_versions': _versions(),
           'tolerances': wc.WD, 'constants': {'T_WD': wc.T_WD, 'STEP': wc.STEP, 'A_LIN': wc.A_LIN, 'A_ANG': wc.A_ANG,
                                              'SMOOTHER': wc.SMOOTHER},
           'error': None, 'trials': []}
    sim = SimSession(cmd, env, log)
    pgid = sim.start()
    t_launch = time.monotonic()
    # the plugin is expected to run: the default model, or the unmodified model of failclosed valid_control (Task 6.7)
    wd_expected = model == 'rar' or (mode == 'failclosed' and FAILCLOSED_VARIANTS[variant][2])
    ctx = {'env': env, 'pgid': pgid, 'nav2': nav2, 'watchdog': wd_expected, 'raw': {}, 'dead_sources': set()}
    try:
        gz = GzObserver()
        ctx['gz'] = gz
        ros = RosObserver(gz, ('/cmd_vel', '/cmd_vel_nav', '/cmd_vel_smoothed') if nav2 else ('/cmd_vel',))
        ctx['ros'] = ros
        try:
            deadline = time.monotonic() + 120.0
            while time.monotonic() < deadline:
                s = gz.snapshot()
                ready = gz.now is not None and s['gt'] and s['wheels'] and (s['status'] or not wd_expected) \
                    and 'ros_gz_bridge' in ros.graph('/cmd_vel')['subscribers']
                if nav2:
                    with open(log, errors='replace') as f:
                        ready = ready and f.read().count('Managed nodes are active') >= 2
                    ready = ready and ros.graph('/cmd_vel')['publishers'] == ['collision_monitor']
                if ready:
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError('not ready within 120 s')
            res['ready_s'] = time.monotonic() - t_launch
            gz_publishers(gz, '/cmd_vel')       # first topic_info() call blocks ~2 s (discovery init): warm up
            wait_sim(gz, 2.0)
            res['ready_status'] = gz.snapshot()['status'][-1:] if wd_expected else None
            if wd_expected:
                res['routing'] = routing_check(ctx)
                res['run_checks'] = [wc._chk('O2', 'gz routing: DiffDrive input published only by the Gazebo server',
                                             res['routing']['ok'], res['routing'], 'watchdog is the only publisher')]
            if mode == 'plant':
                res['trials'].append(stale_trial(ctx, 'fwd', '/cmd_vel', 0.2, 0.0))
                res['trials'].append(stale_trial(ctx, 'rot_pos', '/cmd_vel', 0.0, 1.0))
                res['trials'].append(stale_trial(ctx, 'rot_neg', '/cmd_vel', 0.0, -1.0))
                res['trials'].append(resume_trial(ctx, 'resume', 0.0, 0.5))
                res['trials'].append(stale_trial(ctx, 'bridge_kill', '/cmd_vel', 0.2, 0.0, kill='bridge'))
            elif mode == 'control':
                res['trials'].append(stale_trial(ctx, 'fwd_no_watchdog', '/cmd_vel', 0.2, 0.0, evaluate='control'))
            elif mode == 'smoother':
                res['trials'].append(stale_trial(ctx, 'smoother_kill', '/cmd_vel_nav', 0.0, 0.5, kill='smoother',
                                                 observe_s=8.0))
            elif mode == 'chain':
                res['trials'].append(stale_trial(ctx, 'nav_input_kill', '/cmd_vel_nav', 0.15, 0.0,
                                                 evaluate='smoother'))
                res['trials'].append(stale_trial(ctx, 'collision_monitor_kill', '/cmd_vel_nav', 0.15, 0.0,
                                                 kill='collision_monitor', observe_s=8.0))
            elif mode == 'stop':
                for i, d in enumerate(delays):
                    res['trials'].append(stop_trial(ctx, 'stop_%s_%d' % (variant, i), delay=d,
                                                    competing=variant == 'competing',
                                                    kill_bridge=variant == 'no_bridge',
                                                    nav2_kill_smoother=variant == 'nav2'))
                    if variant in ('nav2', 'no_bridge'):
                        break                       # the injected fault cannot be undone within this launch
            elif mode == 'failclosed':
                res['trials'].append(failclosed_trial(ctx, 'failclosed_' + variant,
                                                      expect_motion=FAILCLOSED_VARIANTS[variant][2]))
            res['final_status'] = gz.snapshot()['status'][-1:] if wd_expected else None
            res['status_msgs_total'] = len(gz.snapshot()['status'])
            res['clock_wall'] = gz.clock_wall
        finally:
            ros.close()
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    # Failure-injection shutdown (Task 6.2): after a deliberate SIGKILL of a managed Nav2 node, end the lifecycle
    # manager only if the log shows the diagnosed upstream deadlock (sim_process.end_deadlocked_lifecycle_manager).
    nav2_killed = [k for k in ('smoother', 'collision_monitor') if any(t.get('kill') == k for t in res['trials'])
                   or (k == 'smoother' and variant == 'nav2')]
    res['manager_cleanup'] = None
    if nav2 and nav2_killed:
        res['manager_cleanup'] = end_deadlocked_lifecycle_manager(pgid, log, LAUNCH_EXE[nav2_killed[0]])
    t_stop = time.monotonic()
    res['stop_result'] = sim.stop()
    res['stop_wall_s'] = time.monotonic() - t_stop
    res['gz_stop'] = sim.gz_stop
    time.sleep(0.5)
    with open(log, errors='replace') as f:
        lines = f.readlines()
    killed = tuple(LAUNCH_EXE[k] for k in ('bridge', 'smoother', 'collision_monitor')
                   if any(t.get('kill') == k for t in res['trials'])
                   or (k == 'bridge' and variant == 'no_bridge') or (k == 'smoother' and variant == 'nav2'))
    res['shutdown'] = nc.classify_launch_log(lines, expected_kill=killed)
    mc = res['manager_cleanup']
    if mc and mc.get('deadlock'):        # ended on purpose (by PID), recorded above; not an unexpected exit
        sd0 = res['shutdown']
        sd0['unexpected_exits'] = [d for d in sd0['unexpected_exits'] if d['pid'] != mc['pid']]
        sd0['ok'] = not sd0['unexpected_exits'] and not sd0['hang_lines']
    res['shutdown'].update({'expected_kill': list(killed), 'leftover_processes': leftover_sim_processes(),
                            'group_alive': sim.group_alive(),
                            'stray_world_files': sorted(set(glob.glob(os.path.join(tempfile.gettempdir(),
                                                                                   'rar_world_*.sdf'))) - worlds_before)})
    sd = res['shutdown']
    res['cleanup_ok'] = not sd['leftover_processes'] and not sd['group_alive'] and not sd['stray_world_files']
    res['shutdown_ok'] = sd['ok'] and res['stop_result'] == 'sigint' and res['cleanup_ok']
    res['watchdog_log_lines'] = [nc.ANSI.sub('', ln).strip()[:200] for ln in lines if 'CmdVelWatchdog' in ln][:40]
    expect_loaded = wd_expected
    if mode == 'failclosed':
        os.remove(model_path)
        expect_loaded, pat = FAILCLOSED_VARIANTS[variant][2:]
        if pat is not None:
            hits = [nc.ANSI.sub('', ln).strip()[:240] for ln in lines if pat in ln][:5]
            res['failclosed_log'] = hits
            res.setdefault('run_checks', []).append(wc._chk('F3', 'the defect is reported in the launch log',
                                                           bool(hits), hits[:2], pat))
    # Task 6.7: "loaded" = the configured watchdog published status over gz-transport. The log line is recorded too,
    # but gz's buffered stdout is lost when gz is SIGKILLed (results/task6_7/prefix/prefix_oversized_timeout).
    loaded_log = any('/cmd_vel -> /cmd_vel_guarded' in ln for ln in res['watchdog_log_lines'])
    loaded = bool(res.get('status_msgs_total'))
    res['watchdog_loaded'] = {'status_topic': loaded, 'log_line': loaded_log}
    res.setdefault('run_checks', []).append(wc._chk('O3', 'watchdog plugin loaded iff the model has it',
                                                   loaded == expect_loaded, res['watchdog_loaded'], expect_loaded))
    path = os.path.join(out_dir, '%s.json' % run_id)
    with open(path, 'w') as f:
        json.dump(res, f, indent=1, default=str)
    with gzip.open(os.path.join(out_dir, 'raw_%s.json.gz' % run_id), 'wt') as f:
        json.dump(ctx['raw'], f, default=str)
    return path, res


def _all_checks(res):
    out = [('run', c) for c in res.get('run_checks') or []]
    for t in res['trials']:
        for sub in (t, t.get('first') or {}, t.get('second') or {}):
            for c in sub.get('checks') or []:
                out.append((sub.get('label', t['label']), c))
    return out


def summary(res):
    lines = []
    for label, c in _all_checks(res):
        lines.append('%-4s %-24s %-4s %-52s %s' % ('PASS' if c['pass'] else 'FAIL', label, c['id'], c['name'][:52],
                                                   json.dumps(c['value'], default=str)[:90]))
    for t in res['trials']:
        if t.get('error'):
            lines.append('ERROR %s: %s' % (t['label'], t['error']))
    lines.append('run=%s mode=%s model=%s stop=%s shutdown_ok=%s cleanup_ok=%s error=%s' % (
        res['run_id'], res['mode'], res['model'], res['stop_result'], res['shutdown_ok'], res['cleanup_ok'],
        res['error']))
    return '\n'.join(lines)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == 'source':
        return source_main(argv[1:])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--mode', choices=['plant', 'control', 'smoother', 'chain', 'stop', 'failclosed'], required=True)
    r.add_argument('--variant', choices=['plant', 'nav2', 'competing', 'no_bridge'] + sorted(FAILCLOSED_VARIANTS))
    r.add_argument('--delays', default='0.0', help='comma-separated wall delays (s) before --stop')
    r.add_argument('--run-id', required=True)
    r.add_argument('--domain-id', type=int, default=170)
    r.add_argument('--out', default='results/task6_1')
    r.add_argument('--prereg', default='results/task6_1/PREREGISTRATION.md')
    sub.add_parser('source')
    a = ap.parse_args(argv)
    if not 0 <= a.domain_id <= 232:
        ap.error('ROS domain ID must be within 0-232')
    if a.mode in ('stop', 'failclosed') and not a.variant:
        ap.error('--mode %s needs --variant' % a.mode)
    path, res = run(a.mode, a.domain_id, a.out, a.run_id, a.prereg, a.variant,
                    tuple(float(x) for x in a.delays.split(',')))
    print(summary(res))
    print('->', path)
    checks = [c for _, c in _all_checks(res)]
    ok = res['error'] is None and res['cleanup_ok'] and checks and all(c['pass'] for c in checks if not c.get('info'))
    ok = ok and not any(t.get('error') for t in res['trials'])
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
