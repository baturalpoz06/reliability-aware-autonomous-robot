"""Controlled scenarios against the headless simulation: A stationary, C translation, B rotation.

Records ROS sensor streams, the Gazebo-side IMU and Gazebo ground-truth poses (SceneBroadcaster), then
reduces them to metrics evaluated by criteria.evaluate. Scenario C runs before B so the robot drives
forward from its spawn heading (+x), away from the sandbox wall.

CLI (sourced ROS + built workspace):
  ros2 run rar_sim_bringup rar_imu_scenarios --variant fixed --out results/task3
  ros2 run rar_sim_bringup rar_imu_scenarios --variant original --out results/task3
"""

import argparse
import datetime
import json
import math
import os
import subprocess
import threading
import time

from rar_sim_bringup import criteria
from rar_sim_bringup.motion_stats import (expected_specific_force, is_strictly_increasing, mean_std,
                                          roll_pitch_from_quaternion, slope, unwrap, window,
                                          yaw_from_quaternion)

ORIGINAL_SDF = '/opt/ros/jazzy/share/nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro'
GT_TOPIC = '/world/default/dynamic_pose/info'
ROBOT = 'turtlebot3_waffle'


def _t(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _gz_t(stamp):
    return stamp.sec + stamp.nsec * 1e-9


class Recorder:
    """ROS node plus gz-transport subscriptions; all series are (sim_time, ...) tuples."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from gz.msgs10.imu_pb2 import IMU as GzImu
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, LaserScan
        from tf2_ros import Buffer, TransformListener

        self.rclpy = rclpy
        self.Twist = Twist
        self.node = Node('rar_scenario_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        q = QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE)
        self.lock = threading.Lock()
        self.clock = None
        self.scan = None
        self.clock_series = []   # (wall, sim)
        # Task 8.2: (DDS received_timestamp ns, sim) per /clock message. The clock value the probe last *processed*
        # can be stale after an executor stall (queued /clock handled after a later sensor message); the received
        # order is independent of the probe's scheduling (results/task8_2/timing).
        self.clock_rx = []
        self.scan_series = []    # (header_stamp, clock_at_rx, wall, received_ns)
        self.odom, self.imu, self.gz_imu, self.gt = [], [], [], []
        self.frames = {}
        n = self.node
        n.create_subscription(Clock, '/clock', self._on_clock, q)
        n.create_subscription(LaserScan, '/scan', self._on_scan, q)
        n.create_subscription(Odometry, '/odom', self._on_odom, q)
        n.create_subscription(Imu, '/imu', self._on_imu, q)
        self._cmd = None
        self.last = {}
        self.first = {}
        self.gt_first_entries = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, n)
        self.gz = GzNode()
        self.gz.subscribe(GzImu, '/imu', self._on_gz_imu)
        self.gz.subscribe(Pose_V, GT_TOPIC, self._on_gt)

    # --- callbacks -------------------------------------------------------------------------------
    # Two-argument callbacks receive rclpy's message info (DDS source/received timestamps).
    def _on_clock(self, m, info):
        self.clock = _t(m.clock)
        self.clock_series.append((time.monotonic(), self.clock))
        self.clock_rx.append((info['received_timestamp'], self.clock))

    def _on_scan(self, m, info):
        self.frames['scan'] = m.header.frame_id
        self.scan = m
        self.scan_series.append((_t(m.header.stamp), self.clock or 0.0, time.monotonic(), info['received_timestamp']))

    def _on_odom(self, m, info):
        self.last['odom'] = m
        self.first.setdefault('odom', m)
        self.frames['odom'] = m.header.frame_id
        self.frames['odom_child'] = m.child_frame_id
        p, o, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        self.odom.append((_t(m.header.stamp), p.x, p.y, yaw_from_quaternion(o.x, o.y, o.z, o.w),
                          tw.linear.x, tw.angular.z, self.clock or 0.0, time.monotonic(), info['received_timestamp']))

    def _on_imu(self, m, info):
        self.last['imu'] = m
        self.first.setdefault('imu', m)
        self.frames['imu'] = m.header.frame_id
        o, g, a = m.orientation, m.angular_velocity, m.linear_acceleration
        self.imu.append((_t(m.header.stamp), g.x, g.y, g.z, a.x, a.y, a.z,
                         yaw_from_quaternion(o.x, o.y, o.z, o.w), self.clock or 0.0, time.monotonic(),
                         info['received_timestamp']))

    def _on_gz_imu(self, m):
        with self.lock:
            self.gz_imu.append((_gz_t(m.header.stamp), m.angular_velocity.z))

    def _on_gt(self, m):
        if self.gt_first_entries is None:
            self.gt_first_entries = [(p.name, p.position.x, p.position.y, p.position.z,
                                      p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                                     for p in m.pose]
        model = link = None
        for p in m.pose:
            if p.name == ROBOT:
                model = p
            elif p.name == 'imu_link':
                link = p
        if model is None:
            return
        o = model.orientation
        roll, pitch = roll_pitch_from_quaternion(o.x, o.y, o.z, o.w)
        row = (_gz_t(m.header.stamp), model.position.x, model.position.y,
               yaw_from_quaternion(o.x, o.y, o.z, o.w),
               link.position.z if link is not None else None, roll, pitch)
        with self.lock:
            self.gt.append(row)

    # --- helpers ---------------------------------------------------------------------------------
    @property
    def cmd(self):
        """Lazily created /cmd_vel publisher; release_cmd() destroys it so no publisher endpoint remains."""
        if self._cmd is None:
            self._cmd = self.node.create_publisher(self.Twist, '/cmd_vel', 10)
        return self._cmd

    def release_cmd(self):
        if self._cmd is not None:
            self.node.destroy_publisher(self._cmd)
            self._cmd = None

    def other_cmd_publishers(self):
        return sorted({p.node_name for p in self.node.get_publishers_info_by_topic('/cmd_vel')
                       if p.node_name != self.node.get_name()})

    def drive_sim(self, vx, wz, sim_seconds, rate_hz=20.0):
        """Publish a constant command for `sim_seconds` of /clock time (wall guard 4x + 5 s)."""
        tw = self.Twist()
        tw.linear.x, tw.angular.z = vx, wz
        t0 = self.clock
        guard = time.monotonic() + 4.0 * sim_seconds + 5.0
        while self.clock < t0 + sim_seconds and time.monotonic() < guard:
            self.cmd.publish(tw)
            self.spin(1.0 / rate_hz)
        return t0, self.clock

    def send_zero_once(self):
        """A single zero Twist; DiffDrive holds the last command, so one message must be enough."""
        self.cmd.publish(self.Twist())
        return self.clock

    def spin_sim(self, sim_seconds):
        t0 = self.clock
        guard = time.monotonic() + 4.0 * sim_seconds + 5.0
        while self.clock < t0 + sim_seconds and time.monotonic() < guard:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)
        return t0, self.clock
    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def drive(self, vx, wz, seconds, rate_hz=20.0):
        """Publish a constant command for `seconds` of wall time; return (sim_start, sim_end)."""
        tw = self.Twist()
        tw.linear.x, tw.angular.z = vx, wz
        t0 = self.clock
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd.publish(tw)
            self.spin(1.0 / rate_hz)
        return t0, self.clock

    def stop_robot(self, settle_s):
        t0, t1 = self.drive(0.0, 0.0, settle_s)
        return t0, t1

    def gt_copy(self):
        with self.lock:
            return list(self.gt)

    def gz_imu_copy(self):
        with self.lock:
            return list(self.gz_imu)

    def destroy(self):
        self.node.destroy_node()


def _wait_ready(r, need_gt, timeout_s=60.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        r.spin(0.2)
        if r.clock is not None and r.scan is not None and r.odom and r.imu and (r.gt_copy() or not need_gt):
            return time.monotonic() - t0
    return None


def _static_checks(r):
    sc = r.scan
    scan = None
    if sc is not None:
        fin = [x for x in sc.ranges if math.isfinite(x)]
        scan = {'frame_id': sc.header.frame_id, 'n': len(sc.ranges), 'finite': len(fin),
                'finite_in_range': all(sc.range_min <= x <= sc.range_max for x in fin),
                'min': min(fin) if fin else None, 'max': max(fin) if fin else None,
                'range_min': sc.range_min, 'range_max': sc.range_max, 'angle_min': sc.angle_min,
                'angle_max': sc.angle_max, 'angle_increment': sc.angle_increment,
                'time_increment': sc.time_increment, 'scan_time': sc.scan_time,
                'stamp': _t(sc.header.stamp), 'stamp_le_clock': _t(sc.header.stamp) <= (r.clock or 0.0)}
    import rclpy.time
    tf = {}
    for parent, child in (('odom', 'base_footprint'), ('base_link', 'imu_link'), ('base_link', 'base_scan'),
                          ('odom', 'imu_link')):
        key = '%s->%s' % (parent, child)
        try:
            tr = r.tf_buffer.lookup_transform(parent, child, rclpy.time.Time()).transform.translation
            tf[key] = {'ok': True, 'xyz': [round(tr.x, 4), round(tr.y, 4), round(tr.z, 4)]}
        except Exception as e:  # noqa: BLE001 - record any lookup failure as evidence
            tf[key] = {'ok': False, 'error': str(e).splitlines()[0][:160]}
    subs = r.node.get_subscriptions_info_by_topic('/cmd_vel')
    pubs = [p for p in r.node.get_publishers_info_by_topic('/cmd_vel') if p.node_name != r.node.get_name()]
    return {'scan': scan, 'tf': tf, 'frames': dict(r.frames),
            'cmd_vel_sub_types': sorted({s.topic_type for s in subs}),
            'cmd_vel_sub_nodes': sorted({s.node_name for s in subs}),
            'cmd_vel_other_publishers': sorted({p.node_name for p in pubs})}


def run_scenarios(need_gt=True, stationary_s=4.0, trans_s=4.0, rot_s=6.0, settle_s=2.0):
    """Run A, C, B on an already running simulation. Returns (metrics, raw)."""
    import rclpy
    rclpy.init()
    r = Recorder()
    try:
        ready = _wait_ready(r, need_gt)
        if ready is None:
            raise RuntimeError('simulation streams not ready within timeout')
        r.spin(1.0)

        # A: stationary
        w0 = time.monotonic()
        a0, a1 = r.stop_robot(stationary_s)
        wall_a = time.monotonic() - w0
        # C: translation, then settle
        c0, c1 = r.drive(criteria.CMD_VX, 0.0, trans_s)
        _, c2 = r.stop_robot(settle_s)
        # B: rotation, then settle
        b0, b1 = r.drive(0.0, criteria.CMD_WZ, rot_s)
        _, b2 = r.stop_robot(settle_s)
        static = _static_checks(r)
    finally:
        r.cmd.publish(r.Twist())
        gt, gz_imu = r.gt_copy(), r.gz_imu_copy()
        imu, odom = list(r.imu), list(r.odom)
        r.destroy()
        rclpy.shutdown()

    m = {'ready_after_s': ready, 'phases': {'A': [a0, a1], 'C': [c0, c1, c2], 'B': [b0, b1, b2]},
         'static': static}

    # A ---------------------------------------------------------------------------------------
    ia = window(imu, a0 + 0.5, a1)
    m['stationary'] = {
        'n_imu': len(ia), 'sim_dt': a1 - a0, 'wall_dt': wall_a,
        'imu_stamps_increasing': is_strictly_increasing([s[0] for s in ia]),
        'imu_rate_sim': (len(ia) - 1) / (ia[-1][0] - ia[0][0]),
        'gyro_mean': [mean_std([s[k] for s in ia])[0] for k in (1, 2, 3)],
        'gyro_std': [mean_std([s[k] for s in ia])[1] for k in (1, 2, 3)],
        'acc_mean': [mean_std([s[k] for s in ia])[0] for k in (4, 5, 6)],
        'acc_std': [mean_std([s[k] for s in ia])[1] for k in (4, 5, 6)],
        'imu_yaw_first_last': [ia[0][7], ia[-1][7]],
    }
    m['stationary']['acc_norm'] = math.sqrt(sum(v * v for v in m['stationary']['acc_mean']))
    gall = window(gt, a0 + 0.5, a1)
    if gall:
        roll = mean_std([g[5] for g in gall])[0]
        pitch = mean_std([g[6] for g in gall])[0]
        m['stationary']['gt_roll_pitch'] = [roll, pitch]
        m['stationary']['acc_expected'] = list(expected_specific_force(roll, pitch, criteria.GRAVITY))
    ga = [g for g in gall if g[4] is not None]
    m['stationary']['gt_imu_link_z_drift'] = (max(g[4] for g in ga) - min(g[4] for g in ga)) if ga else None
    m['stationary']['gt_imu_link_z'] = [ga[0][4], ga[-1][4]] if ga else None

    # B: steady window starts 1.0 s after the command (0.25 s ramp at the 2 rad/s^2 plugin limit)
    s0, s1 = b0 + 1.0, b1
    ib = window(imu, s0, s1)
    ob = window(odom, s0, s1)
    gb = window(gt, s0, s1)
    zb = window(gz_imu, s0, s1)
    m['rotation'] = {
        'cmd_wz': criteria.CMD_WZ, 'window': [s0, s1], 'n_imu': len(ib), 'n_gt': len(gb),
        'imu_wz': mean_std([s[3] for s in ib])[0], 'imu_wz_std': mean_std([s[3] for s in ib])[1],
        'imu_wxy': [mean_std([s[1] for s in ib])[0], mean_std([s[2] for s in ib])[0]],
        'imu_yaw_rate': slope([s[0] for s in ib], unwrap([s[7] for s in ib])),
        'gz_imu_wz': mean_std([s[1] for s in zb])[0] if zb else float('nan'),
        'odom_wz': mean_std([s[5] for s in ob])[0],
        'odom_yaw_rate': slope([s[0] for s in ob], unwrap([s[3] for s in ob])),
        'gt_wz': slope([g[0] for g in gb], unwrap([g[3] for g in gb])) if len(gb) > 2 else None,
        'acc_mean': [mean_std([s[k] for s in ib])[0] for k in (4, 5, 6)],
    }

    # C: whole command + settle interval, displacement measured start -> end of settle
    def _at(series, t):
        return min(series, key=lambda s: abs(s[0] - t))
    ic = window(imu, c0, c2)
    oc0, oc1 = _at(odom, c0), _at(odom, c2)
    m['translation'] = {
        'cmd_vx': criteria.CMD_VX, 'interval': [c0, c2],
        'odom_disp': math.hypot(oc1[1] - oc0[1], oc1[2] - oc0[2]),
        'imu_wz_mean': mean_std([s[3] for s in ic])[0],
        'acc_x_absmax': max(abs(s[4]) for s in ic),
        'acc_z_mean': mean_std([s[6] for s in ic])[0],
        'odom_vx_max': max(s[4] for s in window(odom, c0, c2)),
    }
    if gt:
        g0, g1 = _at(gt, c0), _at(gt, c2)
        m['translation'].update({'gt_disp': math.hypot(g1[1] - g0[1], g1[2] - g0[2]),
                                 'gt_dyaw': math.atan2(math.sin(g1[3] - g0[3]), math.cos(g1[3] - g0[3])),
                                 'gt_start': [g0[1], g0[2]], 'gt_end': [g1[1], g1[2]]})
    raw = {'imu': imu, 'odom': odom, 'gt': gt, 'gz_imu': gz_imu}
    return m, raw


def _versions():
    pkgs = ['ros-jazzy-nav2-minimal-tb3-sim', 'ros-jazzy-ros-gz-bridge', 'ros-jazzy-gz-sim-vendor',
            'ros-jazzy-ros-gz-sim']
    out = subprocess.run(['dpkg-query', '-W', '-f', '${Package} ${Version}\n'] + pkgs,
                         capture_output=True, text=True)
    return out.stdout.strip().splitlines()


def sim_env(domain_id, partition):
    env = dict(os.environ)
    env.update({'ROS_DOMAIN_ID': str(domain_id), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                'GZ_PARTITION': partition})
    return env


def main():
    from rar_sim_bringup.sim_process import SimSession
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--variant', choices=['fixed', 'original'], required=True)
    ap.add_argument('--out', default='results/task3')
    ap.add_argument('--raw-out', default='results/raw/task3')
    ap.add_argument('--domain-id', type=int, default=61)
    args = ap.parse_args()

    stamp = datetime.datetime.now().strftime('%Y%m%dT%H%M%S')
    os.makedirs(args.out, exist_ok=True)
    os.makedirs(args.raw_out, exist_ok=True)
    env = sim_env(args.domain_id, 'rar_%s_%s' % (args.variant, stamp))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py', 'ground_truth:=true']
    if args.variant == 'original':
        cmd.append('robot_sdf:=' + ORIGINAL_SDF)
    log = os.path.join(args.raw_out, 'launch_%s_%s.log' % (args.variant, stamp))
    sim = SimSession(cmd, env, log)
    sim.start()
    metrics, raw, error = None, None, None
    try:
        time.sleep(5.0)
        metrics, raw = run_scenarios()
    except Exception as e:  # noqa: BLE001 - recorded in the summary
        error = repr(e)
    finally:
        stop_result = sim.stop()
    summary = {'variant': args.variant, 'run_id': '%s_%s' % (args.variant, stamp), 'launch_cmd': cmd,
               'ros_domain_id': args.domain_id, 'versions': _versions(), 'stop_result': stop_result,
               'error': error, 'metrics': metrics,
               'checks': criteria.evaluate(metrics) if metrics else None, 'tolerances': criteria.TOL,
               'launch_log': log}
    path = os.path.join(args.out, 'scenarios_%s.json' % args.variant)
    with open(path, 'w') as f:
        json.dump(summary, f, indent=2, default=str)
    if raw is not None:
        with open(os.path.join(args.raw_out, 'series_%s_%s.json' % (args.variant, stamp)), 'w') as f:
            json.dump(raw, f)
    checks = summary['checks'] or []
    for c in checks:
        print('%-34s %s  value=%s' % (c['name'], 'PASS' if c['pass'] else 'FAIL', c['value']
                                     if not isinstance(c['value'], dict) else '...'))
    print('stop: %s  error: %s  summary: %s' % (stop_result, error, path))
    return 0 if checks and all(c['pass'] for c in checks) and not error else 1


if __name__ == '__main__':
    raise SystemExit(main())
