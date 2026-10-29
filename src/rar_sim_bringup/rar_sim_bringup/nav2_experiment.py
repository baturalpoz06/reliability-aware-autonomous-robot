"""Task 6: bounded Nav2 bring-up experiment against a fresh headless simulation.

Modes (pre-registered in results/task6/PREREGISTRATION.md):
  goal   stationary checks (A) -> command-freshness test (B) -> one NavigateToPose goal (C); motion only if the
         previous stage passed.
  crash  stationary checks, then the descriptive crash characterization (E): inject a turn on cmd_vel_nav, SIGKILL
         velocity_smoother, observe, then send an explicit zero with `rar_move --stop`.
  scenario  Task 7 (results/task7/PREREGISTRATION.md): launch at the scenario's start pose, stationary checks (A),
         then one NavigateToPose goal of nav2_checks.SCENARIOS evaluated against Gazebo ground truth (T1-T13). The
         command-freshness stage (B) is skipped so the start pose stays exact; it remains covered by mode goal.

  ros2 run rar_sim_bringup rar_nav2_experiment --mode goal --run-id nav2_goal_01 --domain-id 160
  ros2 run rar_sim_bringup rar_nav2_experiment --mode scenario --scenario around --run-id t7_around_01 --domain-id 170
"""

import argparse
import bisect
import datetime
import glob
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time

from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup import watchdog_checks as wc
from rar_sim_bringup.motion_stats import angle_diff, hold, interpolate_pose, settle_time, yaw_from_quaternion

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
        self.plan_poses = []      # Task 7: (sim time, [(x, y), ...]) of every /plan
        self.amcl = None
        self.amcl_frame = None
        self.amcl_stamps = []
        self.amcl_rx, self.gt_rx, self.gt_rx_count = [], [], 0
        self.map_msg = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(Twist, '/cmd_vel', lambda m: self.cmd_vel.append(
            (r.clock or 0.0, m.linear.x, m.angular.z, time.monotonic())), q)
        n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, latched)
        n.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_msg', m), latched)
        n.create_subscription(Path, '/plan', self._on_plan, q)
        n.create_subscription(TFMessage, '/tf', self._on_tf, QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE))
        self.inject_pub = None
        # Task 6.1: messages on the DiffDrive input (published only by the actuator-side watchdog), gz-side
        from gz.msgs10.twist_pb2 import Twist as GzTwist
        self.act = []
        r.gz.subscribe(GzTwist, '/cmd_vel_guarded', self._on_act)
        # Task 8: controller output, smoother output (= collision-monitor input), collision-monitor state, Nav2
        # footprints, local costmap, watchdog status and Nav2 log events, all timed by the probe's sim clock (ROS log
        # stamps use the realtime clock, which stepped by about 2.9 s during several Task 7 runs).
        from geometry_msgs.msg import PolygonStamped
        from gz.msgs10.stringmsg_pb2 import StringMsg
        from nav2_msgs.msg import CollisionMonitorState
        from rcl_interfaces.msg import Log
        self.cmd_nav, self.cmd_smoothed, self.cm_state, self.rosout, self.wd_status = [], [], [], [], []
        self.footprint = {}
        self.costmap = None
        n.create_subscription(Twist, '/cmd_vel_nav', lambda m: self.cmd_nav.append(
            (r.clock or 0.0, m.linear.x, m.angular.z)), q)
        n.create_subscription(Twist, '/cmd_vel_smoothed', lambda m: self.cmd_smoothed.append(
            (r.clock or 0.0, m.linear.x, m.angular.z)), q)
        n.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: self.cm_state.append(
            (r.clock or 0.0, m.action_type, m.polygon_name)), QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        for name in ('local', 'global'):
            n.create_subscription(PolygonStamped, '/%s_costmap/published_footprint' % name,
                                  lambda m, k=name: self.footprint.__setitem__(k, (
                                      r.clock or 0.0, m.header.frame_id, [(pt.x, pt.y) for pt in m.polygon.points])), q)
        n.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: setattr(self, 'costmap', m), q)
        n.create_subscription(Log, '/rosout', self._on_log, QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        r.gz.subscribe(StringMsg, '/cmd_vel_watchdog/status', self._on_wd_status)
        from gz.msgs10.pose_v_pb2 import Pose_V
        r.gz.subscribe(Pose_V, '/world/default/dynamic_pose/info', self._on_gt_timing)

    LOG_NODES = ('controller_server', 'bt_navigator', 'collision_monitor', 'behavior_server', 'planner_server',
                 'velocity_smoother', 'local_costmap.local_costmap',
                 'bt_navigator_navigate_to_pose_rclcpp_node')      # Task 8.2: BT node halt messages

    def _on_log(self, m):
        if m.name in self.LOG_NODES:
            self.rosout.append((self.r.clock or 0.0, m.name, m.level, m.msg[:200]))

    def _on_wd_status(self, m):
        with self.r.lock:
            self.wd_status.append((m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.data[:120]))

    def _on_plan(self, m):
        self.plans.append((self.r.clock or 0.0, len(m.poses)))
        self.plan_poses.append((self.r.clock or 0.0, [(q.pose.position.x, q.pose.position.y) for q in m.poses]))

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
        self.amcl_frame = m.header.frame_id
        self.amcl_stamps.append(self.amcl[0])
        self.amcl_rx.append((self.r.clock or 0.0, self.amcl[0]))          # Task 8.1 D2: receipt clock vs stamp

    def _on_gt_timing(self, m):
        self.gt_rx_count += 1
        if self.gt_rx_count % 50 == 0:                                    # Task 8.1 D2: gz stamp vs /clock at receipt
            self.gt_rx.append((self.r.clock or 0.0, m.header.stamp.sec + m.header.stamp.nsec * 1e-9))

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
    send = ac.send_goal_async(g, feedback_callback=lambda m: fb.append(
        (r.clock, m.feedback.distance_remaining, m.feedback.number_of_recoveries)))
    rclpy.spin_until_future_complete(r.node, send, timeout_sec=20.0)
    handle = send.result() if send.done() else None
    if handle is None or not handle.accepted:
        return {'accepted': False, 'status': 'NOT_ACCEPTED'}
    res = handle.get_result_async()
    t_result_rx = []                                     # Task 8.2: probe sim clock when the result arrives
    res.add_done_callback(lambda f: t_result_rx.append(r.clock))
    import rclpy.time
    tf_series, t_tf = [], -1.0
    while not res.done() and r.clock - t_send < sim_timeout and time.monotonic() - w_send < wall_timeout:
        r.spin(0.05)
        if r.clock - t_tf >= 0.1:                        # Task 8: localization estimate during the goal
            t_tf = r.clock
            try:
                tr = r.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
                tf_series.append((t_tf, tr.translation.x, tr.translation.y, yaw_from_quaternion(
                    tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w)))
            except Exception:  # noqa: BLE001 - a gap in the series
                pass
    timed_out = not res.done()
    t_cancel_sent = None
    if timed_out:
        t_cancel_sent = r.clock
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
    tf_stamp = None
    try:
        trs = r.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        tr = trs.transform
        tf_stamp = trs.header.stamp.sec + trs.header.stamp.nanosec * 1e-9
        tf_est = (tr.translation.x, tr.translation.y,
                  yaw_from_quaternion(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w))
    except Exception:  # noqa: BLE001 - recorded as missing
        tf_est = None
    r.spin_sim(0.3)                  # Task 8.2: GT samples after the TF stamp, so that M2 can bracket it
    gt_m2 = [(x[0], x[1], x[2], x[3]) for x in r.gt_copy()]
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
        'recoveries': max((f[2] for f in fb), default=None),
        't_send': t_send, 't_result': t_res, 'actuator': actuator, 'tf_series': tf_series,
        'time_to_result': t_res - t_send,                                # Task 8.1: also for ABORTED / CANCELED
        'timing_diag': _timing_diag(p, gt4, amcl, t_res + observe),
        # Task 8.2: M2 localization (GT interpolated at each estimate's own stamp) and the stop timeline
        'loc_m2': nc.localization_m2(gt_m2, amcl, tf_est, tf_stamp),
        'amcl_frame_id': p.amcl_frame,
        't_result_rx': t_result_rx[0] if t_result_rx else None, 't_cancel_sent': t_cancel_sent,
        'stop_timeline': _stop_timeline(r, p, t_send, gt4),
    }


def _stop_timeline(r, p, t_send, gt4):
    """Task 8.2 §3: the halt-related log events and the command / GT series around the end of the goal (sim time; log
    events and ROS topics at probe receipt, actuator and GT at gz stamps)."""
    keys = ('Cancellation was successful', 'Stopping the robot', 'Failed to get result', 'Goal failed', 'Goal canceled',
            'Goal succeeded', 'Client requested to cancel', 'Reached the goal', 'Received a goal', 'halt', 'Timeout',
            'timed out', 'Aborting', 'canceled')
    ev = [(c, name, msg) for c, name, lvl, msg in p.rosout if c >= t_send and any(k in msg for k in keys)]
    return {'events': ev[-40:],
            'cmd_vel_nav': [c for c in p.cmd_nav if c[0] >= t_send],
            'cmd_vel_smoothed': [c for c in p.cmd_smoothed if c[0] >= t_send],
            'cmd_vel': [c[:3] for c in p.cmd_vel if c[0] >= t_send],
            'actuator': [a for a in p.act_copy() if a[0] >= t_send],
            'gt': [g for g in gt4 if g[0] >= t_send]}


def _timing_diag(p, gt4, amcl, t_eval):
    """Task 8.1 D1/D2 (diagnostic): AMCL stamp vs the matched GT sample, AMCL age and receipt lag, GT stamp vs /clock."""
    out = {}
    if amcl is not None and gt4:
        ts = [g[0] for g in gt4]
        i = max(bisect.bisect_right(ts, amcl[0]) - 1, 0)
        out['amcl_minus_matched_gt_s'] = amcl[0] - gt4[i][0]
        out['amcl_age_at_eval_s'] = t_eval - amcl[0]
    lag = [c - st for c, st in p.amcl_rx]
    out['amcl_receipt_lag_s'] = [min(lag), max(lag)] if lag else None
    gl = [c - st for c, st in p.gt_rx]
    out['gt_stamp_vs_clock_s'] = [min(gl), sorted(gl)[len(gl) // 2], max(gl)] if gl else None
    out['n_gt_timing_samples'] = len(gl)
    return out


BEHAVIOR_RUN = re.compile(r'\[behavior_server[^\]]*\]: Running (\w+)')
NAV_WARN = re.compile(r'Failed to make progress|Controller patience exceeded|Failed to create plan|'
                      r'Goal was canceled|Aborting|missed its desired rate|collision_monitor.*Robot to')


BOX_SDF = ("<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static>"
           "<pose>{x} {y} {z} 0 0 0</pose><link name='link'>"
           "<collision name='collision'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
           "<visual name='visual'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual>"
           "</link></model></sdf>")


def spawn_obstacle(ob):
    """Task 8: spawn a static box (same collision and visual geometry) through the world's create service."""
    sx, sy, sz = ob['size']
    sdf = BOX_SDF.format(name=ob['name'], x=ob['centre'][0], y=ob['centre'][1], z=sz / 2.0, sx=sx, sy=sy, sz=sz)
    cp = subprocess.run(['gz', 'service', '-s', '/world/default/create', '--reqtype', 'gz.msgs.EntityFactory',
                         '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', 'sdf: "%s"' % sdf],
                        capture_output=True, text=True, timeout=30)
    listed = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True, timeout=30).stdout
    info = subprocess.run(['gz', 'model', '-m', ob['name'], '-l'], capture_output=True, text=True, timeout=30).stdout
    return {'sdf': sdf, 'spawn_ok': 'data: true' in cp.stdout, 'spawn_out': (cp.stdout + cp.stderr).strip()[-300:],
            'in_scene': ob['name'] in listed, 'gz_model_link_info': info[-1500:]}


def _point_box_distance(pt, ob):
    (cx, cy), hx, hy = ob['centre'], ob['size'][0] / 2.0, ob['size'][1] / 2.0
    return math.hypot(max(abs(pt[0] - cx) - hx, 0.0), max(abs(pt[1] - cy) - hy, 0.0))


def obstacle_setup(r, p, omap, sc, start):
    """Task 8 pre-motion verification of an unmapped obstacle (gate O1-O7, nav2_checks.evaluate_obstacle_setup)."""
    ob = sc['obstacles'][0]
    m = spawn_obstacle(ob)
    r.spin_sim(3.0)                                   # a few scans and local-costmap updates (5 Hz / 2 Hz)
    # O2: static map cells inside the box (+ one cell) must all be free
    cells = set()
    (bx0, by0), (bx1, by1) = nc.box_polygon(ob['centre'], ob['size'])[0], nc.box_polygon(ob['centre'], ob['size'])[2]
    k = 0
    while bx0 - 0.05 + k * 0.025 <= bx1 + 0.05:
        j = 0
        while by0 - 0.05 + j * 0.025 <= by1 + 0.05:
            cells.add(omap.cell(bx0 - 0.05 + k * 0.025, by0 - 0.05 + j * 0.025))
            j += 1
        k += 1
    m['map_cells_checked'] = len(cells)
    m['map_cells_occupied'] = sum(1 for c in cells if c is not None and omap.state[c] == 2)
    # O3: LiDAR returns on the box, from the GT pose (scanner 0.064 m behind base_footprint)
    g = r.gt_copy()[-1]
    sc_msg = r.scan
    sx, sy = g[1] + nc.SCAN_OFFSET_X * math.cos(g[3]), g[2] + nc.SCAN_OFFSET_X * math.sin(g[3])
    hits = 0
    for i, rr in enumerate(sc_msg.ranges):
        if math.isfinite(rr) and sc_msg.range_min <= rr <= sc_msg.range_max:
            a = g[3] + sc_msg.angle_min + i * sc_msg.angle_increment
            hits += _point_box_distance((sx + rr * math.cos(a), sy + rr * math.sin(a)), ob) <= 0.05
    m['scan_hits'] = hits
    m['scan_frame'] = sc_msg.header.frame_id
    m['scan_age'] = r.clock - (sc_msg.header.stamp.sec + sc_msg.header.stamp.nanosec * 1e-9)
    # O4: lethal cells of the local costmap (odom frame = spawn pose in the world) on the box
    cm = p.costmap
    lethal = 0
    if cm is not None:
        c0, s0 = math.cos(start[2]), math.sin(start[2])
        w, res, ox, oy = cm.info.width, cm.info.resolution, cm.info.origin.position.x, cm.info.origin.position.y
        for idx, v in enumerate(cm.data):
            if v >= 100:
                px, py = ox + (idx % w + 0.5) * res, oy + (idx // w + 0.5) * res
                wx, wy = start[0] + c0 * px - s0 * py, start[1] + s0 * px + c0 * py
                lethal += _point_box_distance((wx, wy), ob) <= 0.05
        m['costmap_frame'] = cm.header.frame_id
        m['costmap_age'] = r.clock - (cm.header.stamp.sec + cm.header.stamp.nanosec * 1e-9)
    else:
        m['costmap_frame'], m['costmap_age'] = None, None
    m['costmap_lethal_cells'] = lethal
    # O6: watchdog status and its output on the DiffDrive input are current
    with r.lock:
        st = list(p.wd_status)
    act = p.act_copy()
    m['wd_status_age'] = (r.clock - st[-1][0]) if st else None
    m['wd_status_last'] = st[-1][1] if st else None
    m['guarded_age'] = (r.clock - act[-1][0]) if act else None
    # O7: Nav2 footprints (local: odom frame, against the wheel-odometry pose; global: map frame, against TF)
    m.update(footprint_check(r, p))
    m['cm_footprint_subscribed'] = 'collision_monitor' in [
        s.node_name for s in r.node.get_subscriptions_info_by_topic('/local_costmap/published_footprint')]
    return m


def footprint_check(r, p):
    import rclpy.time
    out = {'footprint_local': None, 'footprint_global': None, 'footprint_raw': {}}
    fl = p.footprint.get('local')
    if fl and r.odom:
        o = r.odom[-1]
        out['footprint_local'] = nc.footprint_coverage(nc.footprint_in_robot_frame(fl[2], (o[1], o[2], o[3])))
        out['footprint_raw']['local'] = [fl[1], [[round(a, 4), round(b, 4)] for a, b in fl[2]]]
    fg = p.footprint.get('global')
    if fg:
        try:
            tr = r.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
            est = (tr.translation.x, tr.translation.y,
                   yaw_from_quaternion(tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w))
            out['footprint_global'] = nc.footprint_coverage(nc.footprint_in_robot_frame(fg[2], est))
            out['footprint_raw']['global'] = [fg[1], [[round(a, 4), round(b, 4)] for a, b in fg[2]]]
        except Exception:  # noqa: BLE001 - recorded as missing
            pass
    return out


def _latest_before(series, t):
    """Latest (t, ...) row of a time-ordered series at or before t."""
    best = None
    for row in series:
        if row[0] > t:
            break
        best = row
    return best


def _cm_interventions(p, t0, t1):
    """/cmd_vel messages in [t0, t1] that differ from the latest smoother output (the collision monitor's input)."""
    out = [c for c in p.cmd_vel if t0 <= c[0] <= t1]
    n = 0
    for c in out:
        s = _latest_before(p.cmd_smoothed, c[0])
        if s is not None and (abs(c[1]) < abs(s[1]) - 1e-3 or abs(c[2]) < abs(s[2]) - 1e-3):
            n += 1
    return n, len(out)


def _max_gap(ts):
    return max((b - a for a, b in zip(ts, ts[1:])), default=None)


def task8_diagnostics(r, p, gm, sc):
    """Task 8: recovery events in sim time, the motion in the 10 s before each progress failure, replays of the
    progress checkers on GT (modeled, not measured), controller/command gaps and collision-monitor activity."""
    t0, t1 = gm['t_send'], gm['t_result']
    gt = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy() if g[0] >= t0 - 0.5]
    ev = [(round(c - t0, 3), name, msg) for c, name, lvl, msg in p.rosout if c >= t0 - 0.2]
    fails = [e[0] for e in ev if 'Failed to make progress' in e[2]]
    goals_rx = [e[0] for e in ev if e[1] == 'controller_server' and 'Received a goal' in e[2]]
    rel = [(g[0] - t0, g[1], g[2], g[3]) for g in gt]
    recs = []
    for tf in fails:
        pose = hold(gt, t0 + tf)
        w = nc.motion_window(rel, tf - 10.0, tf)
        recs.append({'t': tf, 'gt_pose': [round(v, 3) for v in pose[1:4]],
                     'dist_to_goal': math.hypot(pose[1] - sc['goal'][0], pose[2] - sc['goal'][1]),
                     'heading_err_to_goal': angle_diff(pose[3], sc['goal'][2]),
                     'window': w, 'labels': nc.classify_recovery(tf, 0.0, pose[1:4], sc['start'], sc['goal'], w)})
    t_end = t1 - t0
    replay = {'simple': nc.replay_progress_checker([q for q in rel if q[0] <= t_end], goals_rx[:1] or [0.0]),
              'pose_0.5rad': nc.replay_progress_checker([q for q in rel if q[0] <= t_end], goals_rx[:1] or [0.0],
                                                        angle=0.5)}
    n_cm, n_out = _cm_interventions(p, t0, t1)
    nav_ts = [c[0] for c in p.cmd_nav if t0 <= c[0] <= t1]
    tfs = gm.get('tf_series') or []
    gts = [g[0] for g in gt]
    loc = [nc.pose_error(e[1:4], gt[max(bisect.bisect_right(gts, e[0]) - 1, 0)][1:4]) for e in tfs] if gt else []
    return {'events': [e for e in ev if any(k in e[2] for k in (
                'Failed to make progress', 'Received a goal', 'Reached the goal', 'Goal succeeded', 'Aborting',
                'Running', 'rotat', 'Robot to', 'collision', 'Begin navigating', 'missed its desired rate'))][:120],
            'progress_failures_sim': fails, 'controller_goals_sim': goals_rx, 'recovery_details': recs,
            'replay_progress_checker_on_gt': replay,
            'whole_goal_motion': nc.motion_window(rel, 0.0, t_end),
            'cmd_vel_nav_msgs': len(nav_ts), 'cmd_vel_nav_max_gap': _max_gap(nav_ts),
            'cmd_vel_max_gap': _max_gap([c[0] for c in p.cmd_vel if t0 <= c[0] <= t1]),
            'cm_interventions': n_cm, 'cmd_vel_msgs_during_goal': n_out,
            'cm_states_during_goal': [(round(c - t0, 3), a, nm) for c, a, nm in p.cm_state if t0 <= c <= t1 + 1.0],
            'localization_series_max': [max(e[0] for e in loc), max(abs(e[1]) for e in loc)] if loc else None,
            'localization_series_n': len(loc),
            'cmd_vel_nav_series': [[round(c[0] - t0, 2), round(c[1], 3), round(c[2], 3)]
                                   for c in p.cmd_nav if t0 <= c[0] <= t1][::4]}


def scenario(r, p, ac, sc, omap, log_path, goal_timeout=None):
    """Task 7: one scenario goal plus ground-truth geometry, contact indicators and planning records.
    Task 8: unmapped obstacles are spawned and verified (gate O1-O7) before the goal; extra diagnostics."""
    setup = None
    if sc.get('obstacles'):
        setup = obstacle_setup(r, p, omap, sc, sc['start'])
        setup['checks'] = nc.evaluate_obstacle_setup(setup)
        if not nc.gate_passes(setup['checks']):
            return {'accepted': False, 'status': 'OBSTACLE_GATE_FAILED', 'obstacle_setup': setup}
        r.spin_sim(1.0)
    else:
        setup = footprint_check(r, p)
    sim_timeout = goal_timeout or 2.0 * nc.T7['goal_time']
    gm = goal(r, p, ac, pose=sc['goal'], sim_timeout=sim_timeout, wall_timeout=max(300.0, 2.0 * sim_timeout))
    gm['harness_goal_timeout_sim_s'] = sim_timeout
    gm['obstacle_setup' if sc.get('obstacles') else 'footprint_setup'] = setup
    if not gm.get('accepted'):
        return gm
    gm['task8'] = task8_diagnostics(r, p, gm, sc)
    if sc.get('obstacles'):
        poses_all = [(g[1], g[2], g[3]) for g in r.gt_copy() if g[0] >= gm['t_send']]
        oc = nc.footprint_box_clearance(poses_all, sc['obstacles'][0])
        gm['obstacle_clearance'] = oc[0]
        gm['obstacle_clearance_at'] = list(poses_all[oc[1]]) if oc[1] is not None else None
    t0 = gm['t_send']
    gt = [g for g in r.gt_copy() if g[0] >= t0]
    poses = [(g[1], g[2], g[3]) for g in gt]
    pc = nc.footprint_pillar_clearance(poses)
    mc = nc.footprint_map_clearance(poses, omap.occupied_points(), omap.res)
    tilts = [max(abs(g[5]), abs(g[6])) for g in gt if g[5] is not None and g[6] is not None]
    odom = [(o[0], o[1], o[2], o[3]) for o in r.odom]
    gt4 = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy()]
    plans = [pp for pp in p.plan_poses if pp[0] >= t0 and pp[1]]
    with open(log_path, errors='replace') as f:
        lines = [nc.ANSI.sub('', ln) for ln in f]
    behaviors = [m.group(1) for m in (BEHAVIOR_RUN.search(ln) for ln in lines) if m]
    gm.update({
        'scenario_start': list(sc['start']),
        'pillar_clearance': pc[0], 'pillar_clearance_at': [list(poses[pc[1]]), list(pc[2])] if pc[1] is not None else None,
        'map_clearance': mc[0], 'map_clearance_at': [list(poses[mc[1]]), list(mc[2])] if mc[1] is not None else None,
        'centre_pillar_clearance': nc.path_clearance([q[:2] for q in poses]) if poses else None,
        'max_tilt': max(tilts) if tilts else None,
        'odom_drift': nc.odom_vs_gt_drift(gt4, odom, sc['start'], t0, r.clock),
        'gt_heading_change': angle_diff(poses[-1][2], poses[0][2]) if poses else None,
        'straight_line_blocked': nc.segment_blocked_by_pillar(sc['start'], sc['goal'], 0.153),
        'plan_first': {'t': plans[0][0] - t0, 'length': nc.path_length(plans[0][1]),
                       'reversals': nc.path_reversals(plans[0][1]),
                       'centre_pillar_clearance': nc.path_clearance(plans[0][1]),
                       'poses': [[round(x, 3), round(y, 3)] for x, y in plans[0][1]]} if plans else None,
        'plan_last': {'t': plans[-1][0] - t0, 'length': nc.path_length(plans[-1][1]),
                      'centre_pillar_clearance': nc.path_clearance(plans[-1][1]),
                      'reversals': nc.path_reversals(plans[-1][1])} if plans else None,
        'plans_with_reversals': sum(1 for pp in plans if nc.path_reversals(pp[1]) > 0),
        'gt_path_sampled': [[round(q[0], 3), round(q[1], 3), round(q[2], 3)] for q in poses[::10]],
        'behaviors_run': behaviors,
        'nav_warnings': [ln.strip()[:200] for ln in lines if NAV_WARN.search(ln)][:40],
        'controller_rate_warnings': sum(1 for ln in lines if 'controller_server' in ln and 'missed its desired rate' in ln),
        'progress_failures': sum(1 for ln in lines if 'Failed to make progress' in ln),
    })
    return gm


def cm_test(r, p, v, spec=nc.CM_TEST, observe=3.0):
    """Task 8 collision-monitor positive test (PREREGISTRATION.md section 6). Nav2 has no goal; a constant forward
    command v is injected on cmd_vel_nav (smoother input; the controller's output topic) toward the pillar for at most
    spec['max_s'] s. Without the collision monitor the robot would reach the pillar after about 0.427/v s. Guard: if
    the GT footprint clearance falls below spec['guard'], an explicit zero is injected instead (decelerated by the
    smoother at 0.5 m/s^2) and the test is recorded as guard-tripped."""
    pillar = spec['pillar']

    def clearance(g):
        return nc.footprint_distance((g[1], g[2], g[3]), pillar) - nc.PILLAR_RADIUS
    n_cm, n_act = len(p.cm_state), len(p.act_copy())
    g0 = r.gt_copy()[-1]
    tripped = []

    def until():
        if clearance(r.gt_copy()[-1]) < spec['guard']:
            tripped.append(r.clock)
            return True
        return False
    t0, t_last = p.inject(v, 0.0, spec['max_s'], until=until)
    if tripped:
        p.inject(0.0, 0.0, 1.0)
    t_end = r.clock
    p.stop_injecting()
    r.spin_sim(observe)
    gt = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy() if g[0] >= t0 - 0.5]
    g_end, g_end0 = hold(gt, t_last), hold(gt, t_last - 0.5)
    act = [a for a in p.act_copy()[n_act:]]
    during = [a for a in act if t0 <= a[0] <= t_last]
    zero_after = next((a[0] - t_last for a in act if a[0] > t_last and not a[1] and not a[2]), None)
    cmd_out = [c for c in p.cmd_vel if t0 <= c[0] <= t_last]
    reduced = 0
    for c in cmd_out:
        s = _latest_before(p.cmd_smoothed, c[0])
        if s is not None and s[1] > 0.02 and c[1] < 0.5 * s[1]:
            reduced += 1
    states = [(round(c - t0, 3), a, nm) for c, a, nm in p.cm_state[n_cm:]]
    first_app = next((s for s in states if s[1] == 3), None)
    v_series = [(round(c[0] - t0, 2), round(c[1], 4)) for c in cmd_out[::5]]
    sm_series = [(round(c[0] - t0, 2), round(c[1], 4)) for c in p.cmd_smoothed if t0 <= c[0] <= t_last][::5]
    return {'v': v, 'spec': spec, 't_first_input': t0, 't_last_input': t_last, 't_end': t_end,
            'guard_tripped': bool(tripped), 'guard_time': (tripped[0] - t0) if tripped else None,
            'start_gt': list(g0[1:4]), 'end_gt': list(g_end[1:4]),
            'gt_travel': math.hypot(g_end[1] - g0[1], g_end[2] - g0[2]), 'free_travel': v * (t_last - t0),
            'predicted_contact_s': (clearance(g0)) / v,
            'gt_speed_end': math.hypot(g_end[1] - g_end0[1], g_end[2] - g_end0[2]) / 0.5,
            'min_clearance': min(clearance(g) for g in gt), 'final_clearance': clearance(gt[-1]),
            'start_clearance': clearance(g0),
            'cm_states': states, 'cm_approach_msgs': sum(1 for s in states if s[1] == 3 and s[2] == 'FootprintApproach'),
            'cm_first_approach_s': first_app[0] if first_app else None,
            'cm_reduced_msgs': reduced, 'cmd_vel_msgs': len(cmd_out),
            'act_reduced_msgs': sum(1 for a in during if a[3] == 'input' and a[0] >= t0 + 1.0 and a[1] < 0.5 * v),
            'act_input_msgs': sum(1 for a in during if a[3] == 'input'),
            'wd_timeouts_during': sum(1 for a in during if a[3] == 'timeout'),
            # Task 8 (after the suite run): when each timeout came, with the GT speed over the 0.5 s before it. The
            # collision monitor stops republishing zero after stop_pub_timeout (2 s), so a timeout can follow a stop.
            'wd_timeout_times': [[round(a[0] - t0, 3), round(_gt_speed(gt, a[0]), 4)] for a in during if a[3] == 'timeout'],
            'act_max_input_gap_during': _max_gap([a[0] for a in during if a[3] == 'input']),
            'zero_at_actuator_after_end': zero_after,
            'gt_settle_after_end': settle_time(gt, t_last, nc.NAV['settle_v'], 0.02, timeout_s=observe, t_end=r.clock),
            'cmd_vel_series': v_series, 'cmd_vel_smoothed_series': sm_series,
            'gt_path_sampled': [[round(g[0] - t0, 3), round(g[1], 4), round(g[2], 4), round(g[3], 4)] for g in gt[::20]]}


def _gt_speed(gt, t, window=0.5):
    a, b = hold(gt, t - window), hold(gt, t)
    return math.hypot(b[1] - a[1], b[2] - a[2]) / window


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
    """If any process of the group is still alive `delay` s after this watcher starts, record the group's state, with
    per-thread states of gz sim and of nav2 lifecycle managers. It is started just before SimSession.stop, which first
    waits up to 10 s for gz to stop through /server_control and only then sends SIGINT: a capture while that service
    wait is still running shows every process alive and before any signal (Task 8 review)."""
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


def run(mode, domain_id, out_dir, run_id, prereg, scenario_name=None, params_file=None, cm_speed=0.10,
        goal_timeout=None):
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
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
    sc = nc.SCENARIOS[scenario_name] if mode == 'scenario' else None
    start = sc['start'] if sc is not None else (nc.CM_TEST['start'] if mode == 'cm' else None)
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_headless.launch.py']
    params_path = os.path.abspath(params_file) if params_file else os.path.join(share, 'params', 'nav2_params.yaml')
    if params_file:                                   # Task 8: exploratory configuration (results/task8/configs)
        cmd += ['params_file:=%s' % params_path]
    effective_params = _sha256(params_path)
    if start is not None:
        cmd += ['x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2]]
        if tuple(start) != nc.START_POSE:
            with open(params_path) as f:
                effective_params = hashlib.sha256(nc.with_initial_pose(f.read(), *start).encode()).hexdigest()
    sim = SimSession(cmd, env, log)
    res = {'run_id': run_id, 'mode': mode, 'scenario': scenario_name, 'scenario_def': sc, 'launch_cmd': cmd,
           'effective_params_sha256': effective_params, 'started': datetime.datetime.now().isoformat(), 'domain_id': domain_id,
           'prereg_sha256': _sha256(prereg), 'params_sha256': _sha256(os.path.join(share, 'params', 'nav2_params.yaml')),
           'map_pgm_sha256': _sha256(os.path.join(share, 'maps', 'tb3_sandbox.pgm')),
           'loadavg_at_start': open('/proc/loadavg').read().strip(), 'package_versions': _versions(),
           'tolerances': nc.NAV, 'error': None, 'stage_reached': 'launch', 'source': source_identity(),
           'params_file': params_path, 'params_file_sha256': _sha256(params_path),
           'watchdog_plugin_sha256': _sha256(os.path.join(get_package_prefix('rar_gz_watchdog'), 'lib',
                                                          'librar_cmd_vel_watchdog.so'))}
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
            elif mode == 'cm':
                r.spin_sim(1.0)
                res['footprint_setup'] = footprint_check(r, p)
                res['cm_footprint_subscribed'] = 'collision_monitor' in [
                    x.node_name for x in r.node.get_subscriptions_info_by_topic('/local_costmap/published_footprint')]
                own = r.node.get_name()
                res['cm_routing'] = {t: {'publishers': sorted(x.node_name for x in r.node.get_publishers_info_by_topic(t)
                                                              if x.node_name != own),
                                         'subscribers': sorted(x.node_name for x in r.node.get_subscriptions_info_by_topic(t)
                                                               if x.node_name != own)}
                                     for t in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel')}
                cm = cm_test(r, p, cm_speed)
                res['cm'] = cm
                res['cm_checks'] = nc.evaluate_cm(cm)
                res['stage_reached'] = 'cm'
            elif mode == 'scenario':
                r.spin_sim(1.0)
                gm = scenario(r, p, ac, sc, omap, log, goal_timeout)
                res['goal'] = gm
                ev = nc.evaluate_unmapped if sc.get('obstacles') else nc.evaluate_scenario
                res['scenario_checks'] = ev(gm) if gm.get('accepted') else []
                res['actuator_checks'] = wc.evaluate_actuator_goal(gm['actuator']) if gm.get('accepted') else []
                res['stage_reached'] = 'goal'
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
    for key in ('stationary_checks', 'watchdog_checks', 'goal_checks', 'scenario_checks', 'actuator_checks',
                'cm_checks'):
        for c in res.get(key) or []:
            out.append('%-4s %-9s %-40s %s' % (('PASS' if c['pass'] else 'FAIL') + ('*' if c.get('info') else ''),
                                                 c['id'], c['name'], c['value']))
    out.append('(* = informational, superseded by Amendment 1; not part of the gate)')
    out.append('stage=%s stop=%s shutdown_ok=%s error=%s' % (res['stage_reached'], res['stop_result'],
                                                              res['shutdown_ok'], res['error']))
    return '\n'.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['goal', 'crash', 'scenario', 'cm'], default='goal')
    ap.add_argument('--scenario', choices=sorted(nc.SCENARIOS), help='required with --mode scenario')
    ap.add_argument('--run-id', required=True)
    ap.add_argument('--domain-id', type=int, default=160)
    ap.add_argument('--out', default='results/task6')
    ap.add_argument('--prereg', default='results/task6/PREREGISTRATION.md')
    ap.add_argument('--params-file', help='Task 8: Nav2 params file instead of the package one (exploratory configs)')
    ap.add_argument('--cm-speed', type=float, default=0.10, help='Task 8 --mode cm: injected forward speed (m/s)')
    ap.add_argument('--goal-timeout', type=float, help='Task 8.1 --mode scenario: harness goal limit in sim s '
                    '(default 90 = 2 x T7); the harness cancels the goal after it (a harness bound, not a robot one)')
    a = ap.parse_args(argv)
    if not 0.0 < a.cm_speed <= nc.V_MAX:
        ap.error('--cm-speed must be within (0, %.2f] m/s' % nc.V_MAX)
    if not 0 <= a.domain_id <= 232:
        ap.error('ROS domain ID must be within 0-232')
    if (a.mode == 'scenario') != (a.scenario is not None):
        ap.error('--scenario is required with, and only valid with, --mode scenario')
    if a.goal_timeout is not None and not 0.0 < a.goal_timeout <= 600.0:
        ap.error('--goal-timeout must be within (0, 600] s')
    path, res = run(a.mode, a.domain_id, a.out, a.run_id, a.prereg, a.scenario, a.params_file, a.cm_speed,
                    a.goal_timeout)
    print(summary(res))
    print('->', path)
    checks = [c for k in ('stationary_checks', 'watchdog_checks', 'goal_checks', 'scenario_checks', 'actuator_checks',
                          'cm_checks') for c in res.get(k) or []]
    ok = res['error'] is None and res['shutdown_ok'] and nc.gate_passes(checks)
    if a.mode in ('goal', 'scenario'):
        ok = ok and res['stage_reached'] == 'goal'
    if a.mode == 'cm':
        ok = ok and res['stage_reached'] == 'cm'
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
