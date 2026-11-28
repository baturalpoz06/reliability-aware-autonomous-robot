"""Task 11A: reliability-aware safety supervisor, ROS 2 adapter (SHADOW MODE ONLY; thin layer over the engine in
safety_supervisor.py).

Subscribes to one sensor-health monitor's DiagnosticArray (default /diagnostics, statuses `<expected_prefix>: ...`),
evaluates the decision engine on a steady (monotonic) timer, so it keeps deciding while simulation time is paused, and
publishes one status `rar_supervisor: decision` on its own topic (default /rar_supervisor/diagnostics). It publishes
nothing else: no velocity command, no topic of the command chain. `mode` must be `shadow`; anything else is refused.

  ros2 run rar_sim_bringup rar_safety_supervisor --ros-args -p expected_prefix:=sensor_health_live

Provenance: only statuses named `<expected_prefix>: <input>` are used, and a sensor status only if its `topic` key is
the configured live topic (a monitor watching /rar_fault/* topics is not mistaken for the live one). Freshness is the
monotonic receipt time; the arrays' header stamps (simulation time) are used only for ordering and progress.

Task 11B.2: the receipt time comes from the DDS reception stamp (CLOCK_REALTIME) via velocity_limiter.ReceptionClock,
the limiter's conversion across realtime clock steps (systemd-timesyncd steps this WSL2 host by ~+2.9 s every 32 s).
The previous conversion assumed a constant realtime-monotonic offset: a BACKWARD step while reports were queued
behind a supervisor stall made them look just received, refreshing the diagnostics watchdog and allowing a fresh NORMAL
decision on stale monitor evidence (the limiter checks decision freshness only). A report whose reception time is
inconsistent with the offset history is not accepted (counted as `reception_unknown`); it cannot refresh freshness.
"""

import math
import signal

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from rar_sim_bringup import safety_supervisor as ss
from rar_sim_bringup.velocity_limiter import ReceptionClock
from rar_sim_bringup.velocity_limiter_node import clock_pair

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

LEVEL = {ss.NORMAL: DiagnosticStatus.OK, ss.DEGRADED: DiagnosticStatus.WARN,
         ss.RECOVERY_PENDING: DiagnosticStatus.WARN, ss.STOP_REQUIRED: DiagnosticStatus.ERROR}
SENSOR_TOPICS = {'lidar': '/scan', 'imu': '/imu', 'odom': '/odom'}


def topic_name(t):
    """The monitor reports its topic parameter as given; a relative name ('scan') resolves to '/scan' because the
    monitors run in the root namespace (found when replaying the Task 10C session)."""
    return t if t.startswith('/') else '/' + t


def parse_array(arr, prefix, topics):
    """DiagnosticArray -> (Report or None, provenance rejects). None if no status of `prefix` is present."""
    statuses, rejects = {}, 0
    for s in arr.status:
        head, _, short = s.name.partition(': ')
        if head != prefix or short not in ss.INPUTS:
            continue
        kv = {x.key: x.value for x in s.values}
        if short in topics and topic_name(kv.get('topic', '')) != topic_name(topics[short]):
            rejects += 1                                   # e.g. a monitor of /rar_fault/* with the same prefix
            continue
        statuses[short] = kv
    if not statuses:
        return None, rejects
    return ss.Report(arr.header.stamp.sec + arr.header.stamp.nanosec * 1e-9, statuses), rejects


def reception_monotonic(received_ns, mono_now, real_now_ns):
    """(Superseded in the nodes by ReceptionClock, Task 11B.2; kept for reference and its tests.) The DDS reception stamp (system clock, ns) of a message as a time.monotonic() value: `mono_now` minus the
    time the message waited before its callback ran (never negative). A backlog delivered after a stall of this
    process therefore keeps its old reception times (review M1). Delays before DDS reception are not covered."""
    if not received_ns:
        return mono_now
    return mono_now - max(0.0, (real_now_ns - received_ns) * 1e-9)


def _fmt(x):
    return '' if x is None else ('%.4f' % x if isinstance(x, float) else str(x))


def decision_to_diagnostic(d: ss.Decision, sup: ss.SafetySupervisor, prefix: str):
    st = DiagnosticStatus()
    st.level = LEVEL[d.state]
    st.name = 'rar_supervisor: decision'
    st.hardware_id = 'shadow_mode'
    st.message = '%s (%s) [SHADOW: not enforced]' % (d.state, ', '.join(d.reasons))
    c = sup.counters
    kv = [('mode', 'SHADOW'), ('enforcement', 'disabled'), ('state', d.state), ('reasons', ','.join(d.reasons)),
          ('triggers', ','.join(d.triggers)), ('demand_level', d.demand), ('v_max_mps', _fmt(d.v_max)),
          ('w_max_radps', _fmt(d.w_max)), ('stop_required', str(d.stop_required).lower()),
          ('decision_wall_s', _fmt(d.wall)), ('diag_age_s', _fmt(d.diag_age_s)),
          ('monitor_stamp_s', _fmt(d.monitor_stamp)),
          ('state_since_wall_s', _fmt(d.state_since)), ('recovery_wall_s', _fmt(d.recovery_wall_s)),
          ('recovery_reports', d.recovery_reports), ('recovery_sim_s', _fmt(d.recovery_sim_s)),
          ('inputs', ','.join('%s=%s' % kv for kv in sorted(d.inputs.items()))), ('monitor_prefix', prefix),
          ('accepted', c.accepted), ('duplicates', c.duplicates), ('out_of_order', c.out_of_order),
          ('discontinuities', c.discontinuities), ('monitor_restarts', c.monitor_restarts),
          ('transitions', len(sup.transitions))]
    st.values = [KeyValue(key=k, value=str(v)) for k, v in kv]
    return st


class SafetySupervisorNode(Node):
    def __init__(self, **kwargs):
        super().__init__('rar_safety_supervisor', **kwargs)
        p = self.declare_parameter
        mode = p('mode', 'shadow').value
        if mode != 'shadow':
            raise RuntimeError('rar_safety_supervisor: only mode "shadow" exists in Task 11A (got %r)' % mode)
        self.prefix = p('expected_prefix', 'sensor_health').value
        self.topics = {k: p('%s_topic' % k, v).value for k, v in SENSOR_TOPICS.items()}
        d = ss.SupervisorConfig()
        self.sup = ss.SafetySupervisor(ss.SupervisorConfig(**{
            k: p(k, getattr(d, k)).value for k in ('diag_timeout_s', 'unknown_grace_s', 'consistency_grace_s',
                                                   'recovery_s', 'recovery_min_reports', 'recovery_sim_s',
                                                   'v_normal', 'w_normal', 'v_degraded', 'w_degraded',
                                                   'recovery_policy', 'recovery_min_s', 'recovery_alpha',
                                                   'recurrence_window_s')}))
        self.provenance_rejects = 0
        self.ignored_arrays = 0
        self.reception_unknown = 0                      # reports whose reception time fits no offset history
        self.rclock = ReceptionClock()                  # reception stamps across CLOCK_REALTIME steps (Task 11B.2)
        self.rclock.sample(*clock_pair())
        in_topic = p('input_topic', '/diagnostics').value
        out_topic = p('output_topic', '/rar_supervisor/diagnostics').value
        self.create_subscription(DiagnosticArray, in_topic, self._on_diag,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.pub = self.create_publisher(DiagnosticArray, out_topic, 10)
        self.create_timer(p('evaluate_period_s', 0.05).value, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._last = None
        self.get_logger().info('SHADOW MODE (no enforcement): %s [%s] -> %s' % (in_topic, self.prefix, out_topic))

    def _on_diag(self, arr, info):
        now, real = clock_pair()
        wall = self.rclock.reception(info.get('received_timestamp') if info else None, now, real)
        rep, rejects = parse_array(arr, self.prefix, self.topics)
        self.provenance_rejects += rejects
        if rep is None:
            self.ignored_arrays += 1
            return
        if wall == -math.inf:                           # reception time unknown: never fresh evidence
            self.reception_unknown += 1
            return
        self.sup.receive(rep, wall)

    def _tick(self):
        now, real = clock_pair()
        self.rclock.sample(now, real)                   # keeps the offset history fresh (20 Hz)
        d = self.sup.evaluate(now)
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        st = decision_to_diagnostic(d, self.sup, self.prefix)
        st.values += [KeyValue(key='provenance_rejects', value=str(self.provenance_rejects)),
                      KeyValue(key='ignored_arrays', value=str(self.ignored_arrays)),
                      KeyValue(key='reception_unknown', value=str(self.reception_unknown)),
                      KeyValue(key='realtime_steps', value=str(self.rclock.steps)),
                      KeyValue(key='last_realtime_step_s', value='%.4f' % (self.rclock.last_step_ns * 1e-9))]
        if self.sup.cfg.recovery_policy != 'fixed':     # Task 13: only the opt-in policy adds keys (V1 unchanged)
            st.values += [KeyValue(key='recovery_policy', value=self.sup.cfg.recovery_policy),
                          KeyValue(key='recovery_hold_s', value='%.4f' % d.recovery_hold_s),
                          KeyValue(key='recovery_basis', value=d.recovery_basis)]
        arr.status.append(st)
        self.pub.publish(arr)
        if d.state != self._last:
            self.get_logger().info('decision: %s -> %s %s (shadow)' % (self._last or '-', d.state, d.reasons))
            self._last = d.state


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
