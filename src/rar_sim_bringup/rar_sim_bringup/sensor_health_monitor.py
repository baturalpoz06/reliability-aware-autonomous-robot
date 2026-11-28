"""Task 10A: ROS 2 sensor reliability monitor (passive; thin layer over sensor_health.py).

Subscribes to LiDAR, IMU and wheel odometry (sensor-data QoS, best effort, compatible with the reliable bridge
publishers) and publishes standard diagnostic_msgs/DiagnosticArray on /diagnostics. It publishes nothing else:
no velocity command, no remapping of any topic used by Nav2, no interaction with the watchdog or collision monitor.

  ros2 run rar_sim_bringup rar_sensor_health --ros-args -p use_sim_time:=true
  (fault demo: -p lidar_topic:=/rar_fault/scan -p imu_topic:=/rar_fault/imu -p odom_topic:=/rar_fault/odom)

Diagnostic level mapping: HEALTHY -> OK, UNKNOWN -> WARN, INVALID -> ERROR, STALE -> STALE. Each status carries the
state, reason codes, arrival age, stamp age, latency, observed rate and counters as key/value pairs.

Task 10C: a `<prefix>: sim_clock` status reports clock liveness (RUNNING -> OK, STALLED -> ERROR, NO_CLOCK -> STALE),
judged on the steady clock that also drives the evaluation timer, so it keeps being published while the simulation
clock is frozen.
"""

import signal
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from nav_msgs.msg import Odometry

from rar_sim_bringup import sensor_consistency as sc
from rar_sim_bringup import sensor_health as sh

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu, LaserScan

LEVEL = {sh.HEALTHY: DiagnosticStatus.OK, sh.UNKNOWN: DiagnosticStatus.WARN, sh.INVALID: DiagnosticStatus.ERROR,
         sh.STALE: DiagnosticStatus.STALE}
SENSORS = (('lidar', LaserScan, 'scan'), ('imu', Imu, 'imu'), ('odom', Odometry, 'odom'))
CONSISTENCY_LEVEL = {sc.CONSISTENT: DiagnosticStatus.OK, sc.SUSPECT: DiagnosticStatus.WARN,
                     sc.UNAVAILABLE: DiagnosticStatus.STALE}
CLOCK_LEVEL = {sh.CLOCK_RUNNING: DiagnosticStatus.OK, sh.CLOCK_STALLED: DiagnosticStatus.ERROR,
               sh.CLOCK_NO_CLOCK: DiagnosticStatus.STALE}
CLOCK_REASON = {sh.CLOCK_RUNNING: sh.R_OK, sh.CLOCK_STALLED: sh.R_CLOCK_STALLED, sh.CLOCK_NO_CLOCK: sh.R_NO_CLOCK}


def _fmt(x):
    return '' if x is None else ('%.4f' % x if isinstance(x, float) else str(x))


def status_to_diagnostic(st: sh.Status, prefix: str, topic: str, cfg: sh.SensorConfig, clock_stalled: bool):
    d = DiagnosticStatus()
    d.level = LEVEL[st.state]
    d.name = '%s: %s' % (prefix, st.sensor)
    d.hardware_id = topic
    d.message = '%s (%s)' % (st.state, ', '.join(st.reasons))
    kv = [('state', st.state), ('reasons', ','.join(st.reasons)), ('topic', topic),
          ('age_s', _fmt(st.age_s)), ('stamp_age_s', _fmt(st.stamp_age_s)), ('latency_s', _fmt(st.last_latency_s)),
          ('rate_hz', _fmt(st.rate_hz)), ('received', st.received), ('valid', st.valid), ('invalid', st.invalid),
          ('consecutive_valid', st.consecutive_valid), ('last_problems', ','.join(st.last_problems)),
          ('notes', ','.join(st.notes)), ('state_since', _fmt(st.state_since)),
          ('stale_after_s', _fmt(cfg.stale_after_s)), ('min_consecutive_valid', cfg.min_consecutive_valid),
          ('clock_stalled', str(clock_stalled).lower()), ('ignored_after_stall', st.ignored_after_stall)]
    d.values = [KeyValue(key=k, value=str(v)) for k, v in kv]
    return d


def clock_to_diagnostic(ms: sh.MonitorSet, prefix: str, now: float, wall_now: float):
    """Task 10C: liveness of the simulation clock as seen by this monitor."""
    state = ms.clock_state
    d = DiagnosticStatus()
    d.level = CLOCK_LEVEL[state]
    d.name = '%s: sim_clock' % prefix
    d.hardware_id = '/clock'
    d.message = '%s (%s)' % (state, CLOCK_REASON[state])
    last = ms.clock_events[-1] if ms.clock_events else None
    kv = [('state', state), ('reasons', CLOCK_REASON[state]), ('clock_s', _fmt(now)),
          ('wall_since_progress_s', _fmt(ms.wall_since_progress(wall_now))),
          ('stall_bound_s', _fmt(ms.clock_stall_wall_s)), ('stall_min_evals', ms.clock_stall_min_evals),
          ('no_advance_evals', ms.no_advance_evals), ('stall_count', len(ms.stall_events)),
          ('clock_events', len(ms.clock_events)),
          ('last_clock_event', '' if last is None else '%s@%.3f' % (last[1], last[0]))]
    d.values = [KeyValue(key=k, value=str(v)) for k, v in kv]
    return d


def consistency_to_diagnostic(cs: sc.ConsistencyStatus, prefix: str, cfg: sc.ConsistencyConfig):
    """Task 10B: a separate status; the per-sensor Task 10A statuses are unchanged by it."""
    d = DiagnosticStatus()
    d.level = CONSISTENCY_LEVEL[cs.state]
    d.name = '%s: yaw_rate_consistency' % prefix
    d.hardware_id = 'imu+odom'
    d.message = '%s (%s)' % (cs.state, ', '.join(cs.reasons))
    kv = [('state', cs.state), ('reasons', ','.join(cs.reasons)), ('residual_rad_s', _fmt(cs.residual)),
          ('imu_mean_rad_s', _fmt(cs.imu_mean)), ('odom_rad_s', _fmt(cs.odom)), ('exceed_s', _fmt(cs.exceed_s)),
          ('clear_s', _fmt(cs.clear_s)), ('residuals_used', cs.residuals_used),
          ('residuals_rejected', cs.residuals_rejected), ('max_abs_residual_rad_s', _fmt(cs.max_abs_residual)),
          ('tolerance_rad_s', _fmt(cfg.tolerance_rad_s)), ('clear_tolerance_rad_s', _fmt(cfg.clear_tolerance_rad_s)),
          ('persist_on_s', _fmt(cfg.persist_on_s)), ('persist_off_s', _fmt(cfg.persist_off_s)),
          ('lag_s', _fmt(cfg.lag_s)), ('state_since', _fmt(cs.state_since))]
    d.values = [KeyValue(key=k, value=str(v)) for k, v in kv]
    return d


class SensorHealthNode(Node):
    def __init__(self, **kwargs):
        super().__init__('sensor_health_monitor', **kwargs)
        p = self.declare_parameter
        self.prefix = p('diagnostic_prefix', 'sensor_health').value
        period = p('publish_period_s', 0.05).value                     # wall-clock evaluation period
        grace = p('startup_grace_s', 10.0).value
        k = p('min_consecutive_valid', 2).value
        self.monitors = sh.MonitorSet(
            [sh.SensorConfig(name, p('%s_stale_after_s' % name, sh.DEFAULT_STALE_AFTER[name]).value,
                             startup_grace_s=grace, min_consecutive_valid=k)
             for name, _, _ in SENSORS],
            jump_forward_s=p('clock_jump_forward_s', 5.0).value,
            clock_stall_wall_s=p('clock_stall_wall_s', 0.5).value,          # Task 10C (Task 10A/10B: 2.0)
            clock_stall_min_evals=p('clock_stall_min_evals', 2).value)
        self.consistency = None
        if p('consistency_enabled', True).value:
            self.consistency = sc.YawRateConsistency(sc.ConsistencyConfig(
                tolerance_rad_s=p('consistency_tolerance_rad_s', 0.05).value,
                clear_tolerance_rad_s=p('consistency_clear_tolerance_rad_s', 0.03).value,
                persist_on_s=p('consistency_persist_on_s', 0.5).value,
                persist_off_s=p('consistency_persist_off_s', 0.5).value,
                lag_s=p('consistency_lag_s', 0.0).value,
                imu_frozen_count=p('consistency_imu_frozen_count', 40).value))
        self._clock_events_seen = 0
        self.topics = {}
        for name, mtype, default in SENSORS:
            topic = p('%s_topic' % name, default).value
            self.topics[name] = topic
            self.create_subscription(mtype, topic, self._make_cb(name), qos_profile_sensor_data)
        self.pub = self.create_publisher(DiagnosticArray, p('diagnostics_topic', '/diagnostics').value, 10)
        self._last_state = {}
        self.create_timer(period, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('monitoring %s (stale after %s s), publishing diagnostics every %.3f s (wall)' % (
            self.topics, {n: m.cfg.stale_after_s for n, m in self.monitors.monitors.items()}, period))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _make_cb(self, name):
        validate = sh.VALIDATORS[name]

        def cb(msg):
            arrival = self._now()
            problems, notes = validate(msg)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            used = self.monitors.observe(name, arrival, stamp, problems, notes)
            # only structurally valid samples are compared, and none that predate a clock stall (Task 10C)
            if self.consistency is not None and used and not problems:
                if name == 'imu':
                    self.consistency.add_imu(stamp, msg.angular_velocity.z)
                elif name == 'odom':
                    self.consistency.add_odom(stamp, msg.twist.twist.angular.z)
        return cb

    def _tick(self):
        now = self._now()
        wall = time.monotonic()
        statuses, stalled = self.monitors.evaluate(now, wall_now=wall)
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(clock_to_diagnostic(self.monitors, self.prefix, now, wall))
        if self._last_state.get('sim_clock') != self.monitors.clock_state:
            self.get_logger().info('sim_clock: %s -> %s at t=%.3f' % (
                self._last_state.get('sim_clock', '-'), self.monitors.clock_state, now))
            self._last_state['sim_clock'] = self.monitors.clock_state
        for st in statuses:
            cfg = self.monitors.monitors[st.sensor].cfg
            arr.status.append(status_to_diagnostic(st, self.prefix, self.topics[st.sensor], cfg, stalled))
            if self._last_state.get(st.sensor) != st.state:
                self.get_logger().info('%s: %s -> %s %s at t=%.3f' % (
                    st.sensor, self._last_state.get(st.sensor, '-'), st.state, st.reasons, now))
                self._last_state[st.sensor] = st.state
        if self.consistency is not None:
            if len(self.monitors.clock_events) > self._clock_events_seen:   # clock discontinuity: drop all evidence
                self._clock_events_seen = len(self.monitors.clock_events)
                self.consistency.reset(self.monitors.clock_events[-1][1])
            by = {st.sensor: st for st in statuses}
            ok = {n: by[n].state == sh.HEALTHY for n in ('imu', 'odom')}
            why = ['INPUT_%s_%s' % (n.upper(), by[n].state) for n in ('imu', 'odom') if not ok[n]]
            cs = self.consistency.evaluate(now, ok['imu'], ok['odom'], why, clock_stalled=stalled)
            arr.status.append(consistency_to_diagnostic(cs, self.prefix, self.consistency.cfg))
            if self._last_state.get('consistency') != cs.state:
                self.get_logger().info('yaw_rate_consistency: %s -> %s %s at t=%.3f' % (
                    self._last_state.get('consistency', '-'), cs.state, cs.reasons, now))
                self._last_state['consistency'] = cs.state
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SensorHealthNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second SIGINT (process-group signal plus the one ros2 launch forwards) must not interrupt cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
