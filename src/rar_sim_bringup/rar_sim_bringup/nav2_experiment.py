"""Task 6: bounded Nav2 bring-up experiment against a fresh headless simulation.

Modes (pre-registered in results/task6/PREREGISTRATION.md):
  goal   stationary checks (A) -> command-freshness test (B) -> one NavigateToPose goal (C); motion only if the
         previous stage passed.
  crash  stationary checks, then the descriptive crash characterization (E): inject a turn on cmd_vel_nav, SIGKILL
         velocity_smoother, observe, then send an explicit zero with `rar_move --stop`.

  ros2 run rar_sim_bringup rar_nav2_experiment --mode goal --run-id nav2_goal_01 --domain-id 160
"""

import argparse
import datetime
import glob
import hashlib
import json
import math
import os
import signal
import subprocess
import tempfile
import threading
import time

from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup import watchdog_checks as wc
from rar_sim_bringup.motion_stats import angle_diff, hold, settle_time, yaw_from_quaternion

GOAL_STATUS = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def _sha256(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


class Nav2Probe:
    """Extra subscriptions on the scenario Recorder's node. Never creates a /cmd_vel publisher."""

    def __init__(self, r):
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import OccupancyGrid, Path
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from tf2_msgs.msg import TFMessage
        self.r, n = r, r.node
        self.Twist = Twist
        self.cmd_vel, self.tf, self.plans = [], [], []
        self.amcl = None
        self.amcl_stamps = []
        self.map_msg = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(Twist, '/cmd_vel', lambda m: self.cmd_vel.append(
            (r.clock or 0.0, m.linear.x, m.angular.z, time.monotonic())), q)
        n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, latched)
        n.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_msg', m), latched)
        n.create_subscription(Path, '/plan', lambda m: self.plans.append((r.clock or 0.0, len(m.poses))), q)
        n.create_subscription(TFMessage, '/tf', self._on_tf, QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE))
        self.inject_pub = None
        # Task 6.1: messages on the DiffDrive input (published only by the actuator-side watchdog), gz-side
        from gz.msgs10.twist_pb2 import Twist as GzTwist
        self.act = []
        r.gz.subscribe(GzTwist, '/cmd_vel_guarded', self._on_act)

    def _on_act(self, m):
        reason = next((d.value[0] for d in m.header.data if d.key == 'rar_watchdog' and d.value), '')
        with self.r.lock:
            self.act.append((m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.linear.x, m.angular.z, reason))

    def act_copy(self):
        with self.r.lock:
            return list(self.act)

    def _on_amcl(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.amcl = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw_from_quaternion(o.x, o.y, o.z, o.w))
        self.amcl_stamps.append(self.amcl[0])

    def _on_tf(self, m):
        c = self.r.clock or 0.0
        for t in m.transforms:
            self.tf.append((c, t.header.frame_id, t.child_frame_id, t.header.stamp.sec + t.header.stamp.nanosec * 1e-9))

    # --- test injection on cmd_vel_nav (smoother input), never on /cmd_vel ---------------------------
    def inject(self, v, w, sim_seconds, rate_hz=20.0, until=None):
        if self.inject_pub is None:
            self.inject_pub = self.r.node.create_publisher(self.Twist, '/cmd_vel_nav', 10)
        tw = self.Twist()
        tw.linear.x, tw.angular.z = v, w
        t0, last = self.r.clock, None
        guard = time.monotonic() + 4.0 * sim_seconds + 5.0
        while self.r.clock < t0 + sim_seconds and time.monotonic() < guard and not (until and until()):
            self.inject_pub.publish(tw)
            last = self.r.clock
            self.r.spin(1.0 / rate_hz)
        return t0, last

    def stop_injecting(self):
        if self.inject_pub is not None:
            self.r.node.destroy_publisher(self.inject_pub)
            self.inject_pub = None


def _lifecycle_states(node, timeout_s=5.0):
    from lifecycle_msgs.srv import GetState
    import rclpy
    out = {}
    for name in nc.MANAGED_NODES:
        cli = node.create_client(GetState, '/%s/get_state' % name)
        state = None
        if cli.wait_for_service(timeout_sec=timeout_s):
            fut = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
            if fut.done() and fut.result() is not None:
                state = fut.result().current_state.label
        node.destroy_client(cli)
        out[name] = state
    return out


def _graph(node, topic, own):
    pubs = [p for p in node.get_publishers_info_by_topic(topic) if p.node_name != own]
    subs = [s for s in node.get_subscriptions_info_by_topic(topic) if s.node_name != own]
    return pubs, subs


def _map_info(msg, omap):
    if msg is None:
        return None
    w, h = msg.info.width, msg.info.height
    match = None
    if (w, h) == (omap.w, omap.h):
        expected = [0] * (w * h)
        for rb in range(h):
            for c in range(w):
                s = omap.state[(h - 1 - rb) * w + c]
                expected[rb * w + c] = 100 if s == 2 else (0 if s == 1 else -1)
        match = list(msg.data) == expected
    return {'width': w, 'height': h, 'resolution': msg.info.resolution,
            'origin': [msg.info.origin.position.x, msg.info.origin.position.y], 'data_matches_file': match}


def stationary(r, p, omap, log_path, window_s=10.0):
    import rclpy.duration
    import rclpy.time
    own = r.node.get_name()
    lc = _lifecycle_states(r.node)
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    ac = ActionClient(r.node, NavigateToPose, 'navigate_to_pose')
    action_ok = ac.wait_for_server(timeout_sec=20.0)
    # observation window
    n_cmd, n_tf = len(p.cmd_vel), len(p.tf)
    g0 = r.gt_copy()[-1]
    w0, s0 = time.monotonic(), r.clock
    r.spin_sim(window_s)
    w1, s1 = time.monotonic(), r.clock
    g1 = r.gt_copy()[-1]
    tfw = p.tf[n_tf:]
    parents, counts, odom_lag, map_odom = {}, {}, [], []
    for c, parent, child, stamp in tfw:
        parents.setdefault(child, set()).add(parent)
        counts[child] = counts.get(child, 0) + 1
        if child == 'base_footprint' and parent == 'odom':
            odom_lag.append(c - stamp)
        if child == 'odom' and parent == 'map':
            map_odom.append(stamp - c)
    lookups = {}
    for a, b in (('map', 'base_footprint'), ('odom', 'base_footprint'), ('base_link', 'base_scan')):
        lookups['%s->%s' % (a, b)] = r.tf_buffer.can_transform(a, b, rclpy.time.Time())
    sc = r.scan
    gt_pose = (g1[1], g1[2], g1[3])
    sv = nc.scan_vs_map(omap, gt_pose, sc.angle_min, sc.angle_increment, list(sc.ranges), sc.range_min, sc.range_max)
    amcl = p.amcl
    # diagnostics (not pass/fail): stamp pairing with source data, probe-side clock skew, signed scan errors
    scan_stamps = sorted({round(s_[0], 6) for s_ in r.scan_series})
    odom_stamps = {round(o[0], 6) for o in r.odom}
    pair = [round(st - 1.0, 6) in scan_stamps for c, pa, ch, st in tfw if ch == 'odom' and pa == 'map']
    odom_tf = [round(st, 6) in odom_stamps for c, pa, ch, st in tfw if ch == 'base_footprint']
    skew = [c - st for c, pa, ch, st in tfw if ch == 'base_footprint']
    diag = {'map_odom_stamp_eq_scan_stamp_plus_1s': [sum(pair), len(pair)],
            'odom_tf_stamp_in_odom_msgs': [sum(odom_tf), len(odom_tf)],
            'clock_at_rx_minus_odom_tf_stamp': [min(skew), sorted(skew)[len(skew) // 2], max(skew)] if skew else None,
            'map_base_scan_at_scan_stamp': r.tf_buffer.can_transform(
                'map', 'base_scan', rclpy.time.Time.from_msg(sc.header.stamp), timeout=rclpy.duration.Duration(seconds=0.5)),
            'scan_signed': nc.scan_vs_map_signed(omap, gt_pose, sc.angle_min, sc.angle_increment, list(sc.ranges),
                                                 sc.range_min, sc.range_max)}
    pubs, subs = _graph(r.node, '/cmd_vel', own)
    spubs, ssubs = _graph(r.node, '/scan', own)
    with open(log_path, errors='replace') as f:
        lines = f.readlines()
    m = {
        'lifecycle': lc, 'action_available': action_ok, 'map': _map_info(p.map_msg, omap),
        'scan_vs_map': sv, 'gt_pose': gt_pose, 'amcl_pose': amcl, 'diagnostics': diag,
        'amcl_vs_gt_init': nc.pose_error(amcl[1:], gt_pose) if amcl else (float('inf'), float('inf')),
        'tf': {'lookups': lookups, 'parents': {k: sorted(v) for k, v in parents.items()},
               'multi_parent': sorted(k for k, v in parents.items() if len(v) > 1),
               'child_rates': {k: v / (s1 - s0) for k, v in counts.items()},
               'odom_lag': max(odom_lag) if odom_lag else None,
               'map_odom_minus_clock': max(map_odom) if map_odom else None,
               'map_odom_minus_clock_min': min(map_odom) if map_odom else None},
        'cmd_vel_graph': {'publishers': sorted(x.node_name for x in pubs), 'types': sorted({x.topic_type for x in pubs}),
                          'subscribers': sorted(x.node_name for x in subs)},
        'scan_qos': {'publisher': [x.qos_profile.reliability.name for x in spubs],
                     'subscribers': [x.qos_profile.reliability.name for x in ssubs],
                     'subscriber_nodes': [x.node_name for x in ssubs]},
        'message_filter': nc.message_filter_warnings(lines),
        'rtf': (s1 - s0) / (w1 - w0), 'window_sim_s': s1 - s0,
        'rest_disp': math.hypot(g1[1] - g0[1], g1[2] - g0[2]),
        'nonzero_cmd_vel': sum(1 for c in p.cmd_vel[n_cmd:] if not nc.is_zero(c)),
    }
    return m, ac


def watchdog(r, p, v=0.05, seconds=2.0, observe=3.0):
    n_cmd = len(p.cmd_vel)
    g_start = r.gt_copy()[-1]
    t0, t_last = p.inject(v, 0.0, seconds)
    g_last = hold([(g[0], g[1], g[2], g[3]) for g in r.gt_copy()], t_last)
    p.stop_injecting()
    r.spin_sim(observe)
    cmds = p.cmd_vel[n_cmd:]
    zero_after = next((c for c in cmds if c[0] >= t_last and nc.is_zero(c)), None)
    nonzero_after = sum(1 for c in cmds if zero_after and c[0] > zero_after[0] and not nc.is_zero(c))
    gt4 = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy()]
    st = settle_time(gt4, t_last, nc.NAV['settle_v'], 0.02, timeout_s=observe, t_end=r.clock)
    held = None
    if st is not None:
        a, b = hold(gt4, t_last + st), hold(gt4, min(t_last + st + nc.NAV['wd_hold'], r.clock))
        held = math.hypot(b[1] - a[1], b[2] - a[2]) <= 0.005
    return {'injected': [v, 0.0, seconds], 't_first_input': t0, 't_last_input': t_last,
            'zero_after_last_input': (zero_after[0] - t_last) if zero_after else None,
            'nonzero_after_zero': nonzero_after, 'gt_settle_after_last_input': st, 'gt_held_still': bool(held),
            'gt_disp_during': math.hypot(g_last[1] - g_start[1], g_last[2] - g_start[2]),
            'max_cmd': nc.max_abs_cmd(cmds), 'n_cmd_vel_msgs': len(cmds)}


def goal(r, p, ac, pose=nc.GOAL_POSE, sim_timeout=60.0, wall_timeout=150.0, observe=4.0):
    from nav2_msgs.action import NavigateToPose
    import rclpy
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = pose[0], pose[1]
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    fb = []
    n_cmd, n_plan = len(p.cmd_vel), len(p.plans)
    pre_gt = r.gt_copy()[-1]
    pre_amcl = p.amcl
    t_send, w_send = r.clock, time.monotonic()
    send = ac.send_goal_async(g, feedback_callback=lambda m: fb.append((r.clock, m.feedback.distance_remaining)))
    rclpy.spin_until_future_complete(r.node, send, timeout_sec=20.0)
    handle = send.result() if send.done() else None
    if handle is None or not handle.accepted:
        return {'accepted': False, 'status': 'NOT_ACCEPTED'}
    res = handle.get_result_async()
    while not res.done() and r.clock - t_send < sim_timeout and time.monotonic() - w_send < wall_timeout:
        r.spin(0.05)
    timed_out = not res.done()
    if timed_out:
        cf = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(r.node, cf, timeout_sec=10.0)
        r.spin(2.0)
    status = GOAL_STATUS.get(res.result().status, str(res.result().status)) if res.done() else 'TIMEOUT'
    t_res, w_res = r.clock, time.monotonic()
    r.spin_sim(observe)
    gt = r.gt_copy()
    gt4 = [(x[0], x[1], x[2], x[3]) for x in gt]
    fin = gt4[-1]
    amcl = p.amcl
    import rclpy.time
    try:
        tr = r.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        tf_est = (tr.translation.x, tr.translation.y,
                  yaw_from_quaternion(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w))
    except Exception:  # noqa: BLE001 - recorded as missing
        tf_est = None
    cmds = p.cmd_vel[n_cmd:]
    path = [(x[1], x[2]) for x in gt4 if x[0] >= t_send]
    act = [a for a in p.act_copy() if a[0] >= t_send]
    during = [a for a in act if a[0] <= t_res]
    fwd = [a[0] for a in during if a[3] == 'input']             # commands forwarded = arrivals at the watchdog
    actuator = {'msgs_during_goal': len(during), 'nonzero_during_goal': sum(1 for a in during if a[1] or a[2]),
                'max_input_gap_during_goal': max((b - a for a, b in zip(fwd, fwd[1:])), default=None),
                'timeouts_during_goal': sum(1 for a in during if a[3] == 'timeout'),
                'reasons_during_goal': sorted({a[3] for a in during}),
                'last_cmd_after_result': list(act[-1][:4]) if act else None,
                'nonzero_after_quiet': sum(1 for a in act if a[0] > t_res + nc.NAV['post_quiet'] and (a[1] or a[2]))}
    return {
        'accepted': True, 'goal': list(pose), 'status': status, 'timed_out': timed_out,
        'start_gt': [pre_gt[1], pre_gt[2], pre_gt[3]], 'start_amcl': list(pre_amcl[1:]) if pre_amcl else None,
        'time_to_goal': (t_res - t_send) if status == 'SUCCEEDED' else None, 'wall_to_goal': w_res - w_send,
        'rtf': (t_res - t_send) / max(w_res - w_send, 1e-6),
        'final_gt': list(fin[1:4]), 'final_gt_vs_goal': nc.pose_error(fin[1:4], pose),
        'gt_at_result_vs_goal': nc.pose_error(hold(gt4, t_res)[1:4], pose),
        'final_amcl': list(amcl[1:]) if amcl else None, 'amcl_stamp': amcl[0] if amcl else None,
        'final_amcl_vs_gt': nc.pose_error(amcl[1:], fin[1:4]) if amcl else (float('inf'), float('inf')),
        'amcl_vs_gt_time_matched': nc.pose_error(amcl[1:], hold(gt4, amcl[0])[1:4]) if amcl else None,
        'tf_estimate': list(tf_est) if tf_est else None,
        'tf_estimate_vs_gt': nc.pose_error(tf_est, fin[1:4]) if tf_est else None,
        'amcl_updates_during_goal': sum(1 for st in p.amcl_stamps if st >= t_send),
        'gt_path_length': sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])),
        'clearance': nc.path_clearance(path) if path else None,
        'post_settle': settle_time([x for x in gt4], t_res, nc.NAV['settle_v'], 0.02, timeout_s=observe, t_end=r.clock),
        'last_cmd_zero': bool(cmds) and nc.is_zero(cmds[-1]),
        'nonzero_after_quiet': sum(1 for c in cmds if c[0] > t_res + nc.NAV['post_quiet'] and not nc.is_zero(c)),
        'max_cmd': nc.max_abs_cmd(cmds), 'n_cmd_vel_msgs': len(cmds),
        'plans': len(p.plans) - n_plan, 'plan_poses': p.plans[-1][1] if len(p.plans) > n_plan else 0,
        'feedback': len(fb), 'feedback_first_last': [fb[0][1], fb[-1][1]] if fb else None,
        't_send': t_send, 't_result': t_res, 'actuator': actuator,
    }


def crash(r, p, pgid, env, w=0.3, before_kill=1.5, observe=8.0, after_stop=3.0):
    def rate(t0, t1):
        a, b = hold(gt4(), t0), hold(gt4(), t1)
        return angle_diff(b[3], a[3]) / max(t1 - t0, 1e-6)

    def gt4():
        return [(g[0], g[1], g[2], g[3]) for g in r.gt_copy()]
    n_cmd = len(p.cmd_vel)
    t0, _ = p.inject(0.0, w, before_kill)
    pids = subprocess.run(['pgrep', '-g', str(pgid), '-f', 'nav2_velocity_smoother/velocity_smoother'],
                          capture_output=True, text=True).stdout.split()
    t_kill = r.clock
    for pid in pids:
        os.kill(int(pid), signal.SIGKILL)
    p.stop_injecting()
    rates = []
    for k in range(int(observe)):
        a = r.clock
        r.spin_sim(1.0)
        rates.append([a - t_kill, rate(a, r.clock)])
    # explicit zero from the manual helper; keep spinning while it runs so the probe clock stays current
    n_before = len(p.cmd_vel)
    proc = subprocess.Popen(['ros2', 'run', 'rar_sim_bringup', 'rar_move', '--stop'], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    deadline = time.monotonic() + 60.0
    while proc.poll() is None and time.monotonic() < deadline:
        r.spin(0.05)
    if proc.poll() is None:
        proc.kill()
    out = proc.communicate()[0]
    zeros = [c for c in p.cmd_vel[n_before:] if nc.is_zero(c)]
    t_zero = zeros[0][0] if zeros else None
    if t_zero is not None:
        while r.clock < t_zero + after_stop:
            r.spin(0.05)
    g = gt4()
    st = settle_time(g, t_zero, 0.01, 0.02, timeout_s=after_stop, t_end=r.clock) if t_zero is not None else None
    cmds = p.cmd_vel[n_cmd:]
    return {'injected_w': w, 'killed_pids': pids, 't_kill': t_kill, 'yaw_rate_after_kill_per_s': rates,
            'cmd_vel_after_kill': [[c[0] - t_kill, c[1], c[2]] for c in cmds if c[0] >= t_kill][:20],
            'rar_move_stop_exit': proc.returncode, 'rar_move_stop_out': out.strip()[-200:],
            'zero_received_after_kill': (t_zero - t_kill) if t_zero is not None else None,
            'yaw_rate_1_to_3s_after_zero': rate(t_zero + 1.0, t_zero + after_stop) if t_zero is not None else None,
            'settle_after_zero': st}


def _hang_watch(pgid, out_path, delay=4.0):
    """If any process of the group is still alive `delay` s after SIGINT (launch escalates at 5 s), record the
    group's state, with per-thread states of gz sim and of nav2 lifecycle managers."""
    def run():
        time.sleep(delay)
        alive = subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True).stdout.split()
        alive = [x for x in alive if x != str(pgid)]          # the launch process itself is still waiting
        if not alive:
            return
        gz = subprocess.run(['pgrep', '-g', str(pgid), '-f', '^gz sim|lifecycle_manager'], capture_output=True,
                            text=True).stdout.split()
        with open(out_path, 'w') as f:
            f.write(subprocess.run(['ps', '-o', 'pid,ppid,stat,wchan:32,etime,args', '-g', str(pgid)],
                                   capture_output=True, text=True).stdout)
            for pid in gz:
                f.write('\n== /proc/%s/status\n' % pid)
                try:
                    f.write(open('/proc/%s/status' % pid).read())
                    states = {}
                    for tdir in glob.glob('/proc/%s/task/*' % pid):
                        st = open(tdir + '/stat').read().rsplit(')', 1)[1].split()[0]
                        wch = open(tdir + '/wchan').read().strip() if os.path.exists(tdir + '/wchan') else '?'
                        states['%s %s' % (st, wch)] = states.get('%s %s' % (st, wch), 0) + 1
                    f.write('thread states: %s\n' % states)
                except OSError as e:
                    f.write('unreadable: %r\n' % e)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    return th


def run(mode, domain_id, out_dir, run_id, prereg):
    from ament_index_python.packages import get_package_share_directory
    from rar_sim_bringup.scenario_probe import Recorder, _versions, sim_env, _wait_ready
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    os.makedirs(out_dir, exist_ok=True)
    share = get_package_share_directory('rar_sim_bringup')
    omap = nc.OccupancyMap(os.path.join(share, 'maps', 'tb3_sandbox.yaml'))
    env = sim_env(domain_id, 'rar_nav2_%s_%d' % (run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    log = os.path.join(out_dir, 'launch_%s.log' % run_id)
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    sim = SimSession(['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py'], env, log)
    res = {'run_id': run_id, 'mode': mode, 'started': datetime.datetime.now().isoformat(), 'domain_id': domain_id,
           'prereg_sha256': _sha256(prereg), 'params_sha256': _sha256(os.path.join(share, 'params', 'nav2_params.yaml')),
           'map_pgm_sha256': _sha256(os.path.join(share, 'maps', 'tb3_sandbox.pgm')),
           'loadavg_at_start': open('/proc/loadavg').read().strip(), 'package_versions': _versions(),
           'tolerances': nc.NAV, 'error': None, 'stage_reached': 'launch', 'source': source_identity()}
    pgid = sim.start()
    t_launch = time.monotonic()
    try:
        import rclpy
        rclpy.init()
        r = Recorder()
        p = Nav2Probe(r)
        try:
            if _wait_ready(r, True, 90.0) is None:
                raise RuntimeError('sensor streams not ready within 90 s')
            res['streams_ready_s'] = time.monotonic() - t_launch
            # wait for both lifecycle managers (bounded), then the stationary window
            deadline = time.monotonic() + 90.0
            while time.monotonic() < deadline:
                r.spin(1.0)
                with open(log, errors='replace') as f:
                    txt = f.read()
                if txt.count('Managed nodes are active') >= 2:
                    break
            res['nav2_active_s'] = time.monotonic() - t_launch
            m, ac = stationary(r, p, omap, log)
            res['stationary'] = m
            res['stationary_checks'] = nc.evaluate_stationary(m)
            res['stage_reached'] = 'stationary'
            if not nc.gate_passes(res['stationary_checks']):
                res['stopped_before_motion'] = 'stationary checks failed'
            elif mode == 'goal':
                wd = watchdog(r, p)
                res['watchdog'] = wd
                res['watchdog_checks'] = nc.evaluate_watchdog(wd)
                res['stage_reached'] = 'watchdog'
                if not nc.gate_passes(res['watchdog_checks']):
                    res['stopped_before_motion'] = 'command-freshness checks failed'
                else:
                    r.spin_sim(1.0)
                    gm = goal(r, p, ac)
                    res['goal'] = gm
                    res['goal_checks'] = nc.evaluate_goal(gm) if gm.get('accepted') else []
                    res['actuator_checks'] = wc.evaluate_actuator_goal(gm['actuator']) if gm.get('accepted') else []
                    res['stage_reached'] = 'goal'
            elif mode == 'crash':
                res['crash'] = crash(r, p, pgid, env)
                res['stage_reached'] = 'crash'
        finally:
            p.stop_injecting()
            r.release_cmd()
            r.destroy()
            rclpy.shutdown()
    except Exception as e:  # noqa: BLE001 - recorded
        res['error'] = repr(e)
    watch = _hang_watch(pgid, os.path.join(out_dir, 'hang_diag_%s.txt' % run_id))
    t_stop = time.monotonic()
    res['stop_result'] = sim.stop()
    res['gz_stop'] = sim.gz_stop
    res['stop_wall_s'] = time.monotonic() - t_stop
    watch.join(timeout=6.0)
    time.sleep(0.5)
    with open(log, errors='replace') as f:
        lines = f.readlines()
    res['shutdown'] = nc.classify_launch_log(lines, expected_kill=('velocity_smoother',) if mode == 'crash' else ())
    res['shutdown'].update({'leftover_processes': leftover_sim_processes(), 'group_alive': sim.group_alive(),
                            'stray_world_files': sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
                                                        - worlds_before),
                            'hang_diag_captured': os.path.exists(os.path.join(out_dir, 'hang_diag_%s.txt' % run_id))})
    sd = res['shutdown']
    res['shutdown_ok'] = (sd['ok'] and res['stop_result'] == 'sigint' and not sd['leftover_processes']
                          and not sd['group_alive'] and not sd['stray_world_files'])
    path = os.path.join(out_dir, '%s.json' % run_id)
    with open(path, 'w') as f:
        json.dump(res, f, indent=2, default=str)
    return path, res


def summary(res):
    out = []
    for key in ('stationary_checks', 'watchdog_checks', 'goal_checks', 'actuator_checks'):
        for c in res.get(key) or []:
            out.append('%-4s %-9s %-40s %s' % (('PASS' if c['pass'] else 'FAIL') + ('*' if c.get('info') else ''),
                                                 c['id'], c['name'], c['value']))
    out.append('(* = informational, superseded by Amendment 1; not part of the gate)')
    out.append('stage=%s stop=%s shutdown_ok=%s error=%s' % (res['stage_reached'], res['stop_result'],
                                                              res['shutdown_ok'], res['error']))
    return '\n'.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['goal', 'crash'], default='goal')
    ap.add_argument('--run-id', required=True)
    ap.add_argument('--domain-id', type=int, default=160)
    ap.add_argument('--out', default='results/task6')
    ap.add_argument('--prereg', default='results/task6/PREREGISTRATION.md')
    a = ap.parse_args(argv)
    if not 0 <= a.domain_id <= 232:
        ap.error('ROS domain ID must be within 0-232')
    path, res = run(a.mode, a.domain_id, a.out, a.run_id, a.prereg)
    print(summary(res))
    print('->', path)
    checks = [c for k in ('stationary_checks', 'watchdog_checks', 'goal_checks', 'actuator_checks')
              for c in res.get(k) or []]
    ok = res['error'] is None and res['shutdown_ok'] and nc.gate_passes(checks)
    if a.mode == 'goal':
        ok = ok and res['stage_reached'] == 'goal'
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
