"""Task 11B: reliability-aware velocity limiter, ROS 2 node (OPT-IN enforcement; thin layer over velocity_limiter.py).

One stage of the existing command chain, used only by launch/nav2_enforced.launch.py:

  velocity_smoother -> /cmd_vel_smoothed -> rar_velocity_limiter -> /cmd_vel_limited -> collision_monitor -> /cmd_vel
  -> ros_gz_bridge -> CmdVelWatchdog (gz) -> /cmd_vel_guarded -> DiffDrive

Event-driven: every input command (geometry_msgs/Twist, the type of this repository's chain) is forwarded once,
limited by the latest trusted supervisor decision (velocity_limiter.py), including the Task 11B.1 rate-bounded upward
release after a restriction. It never re-sends an old command. When a new decision (STOP, malformed, or with a
decision-topic publisher count other than one) makes the envelope zero while the last forwarded command was non-zero,
the decision callback sends ONE zero command at once. A steady (monotonic) timer publishes the status and is the
fallback for envelopes that fall to zero without a new decision (stale decision, publisher lost or added): it sends
the same single zero. If this node dies, nothing reaches the Collision Monitor, which only publishes on input (Jazzy
1.3.13), and the actuator watchdog zeroes the drive after 0.25 s of simulation time.

Task 11B.1 decision gate (fail closed, graph count only; nothing authenticates the publisher):
  * The decision topic is dedicated: an array without exactly one expected status, or whose status repeats a relevant
    key, is ambiguous. It revokes the active decision at once (one zero if moving); anti-replay/order history is kept.
  * The publisher count is read before a decision is processed. While it is not exactly one, the cached decision is
    revoked and a newly arrived decision is NOT accepted. The timer and the command callback revoke the cache as well
    when they observe a non-exclusive graph, so returning to one publisher never revives old trust: a fresh valid
    decision (newer than every one seen) is required.

Task 11B.1 command freshness: the command callback receives the DDS reception stamp (MessageInfo). A command that
waited longer than COMMAND_MAX_AGE_S (0.25 wall s) in this process's backlog is never fed to the rate logic: one zero
is emitted, the limiter output is re-anchored at zero (upward release is then rate bounded) and the command is counted.
Only the delay after DDS reception is known; delay before it is not covered, and nothing authenticates the sender.
The reception stamp is CLOCK_REALTIME; velocity_limiter.ReceptionClock converts it to monotonic time across realtime clock
steps (Task 11B.1 b05 false DECISION_MALFORMED stop); a stamp inconsistent with the offset history (or in the future)
counts as stale and revokes a decision (RECEPTION_TIME_UNKNOWN). A missing stamp (no MessageInfo) still counts as
received now, as before; rmw_fastrtps always fills it.

It publishes only its output topic and its status topic; it refuses to publish on any other stage of the chain.
"""

import math
import signal
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from geometry_msgs.msg import Twist

from rar_sim_bringup import velocity_limiter as vl

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

PROTECTED = {'cmd_vel', 'cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel_guarded'}   # outputs of other stages
DECISION_STATUS = 'rar_supervisor: decision'
DECISION_KEYS = ('state', 'v_max_mps', 'w_max_radps', 'stop_required', 'decision_wall_s')
CONFIG_KEYS = ('decision_timeout_s', 'v_normal', 'w_normal', 'v_degraded', 'w_degraded',
               'recovery_accel_v', 'recovery_accel_w', 'recovery_credit_s', 'recovery_gap_s')
COMMAND_MAX_AGE_S = 0.25                                # fixed: known backlog age beyond this is never forwarded
R_COMMAND_STALE = 'COMMAND_STALE'
CLOCK_PAIR_MAX_S = 2e-4                                 # monotonic gap around the realtime read; larger = preempted


def clock_pair():
    """(time.monotonic(), time.time_ns()) read together. A preemption between the two reads would look like a realtime
    step to ReceptionClock (spurious runs, inflated realtime_steps), so a pair whose surrounding monotonic reads differ
    by more than CLOCK_PAIR_MAX_S is read again (at most three attempts; the last pair is used either way)."""
    for _ in range(3):
        m0 = time.monotonic()
        real = time.time_ns()
        if time.monotonic() - m0 <= CLOCK_PAIR_MAX_S:
            break
    return m0, real


def _bare(topic):
    return topic.lstrip('/')


def select_decision(statuses, name):
    """Statuses of one array -> (key/value dict, 'OK') or (None, problem). Exactly one expected status, and no
    repeated relevant key (which value would count?)."""
    found = [s for s in statuses if s.name == name]
    if not found:
        return None, 'MISSING_STATUS'
    if len(found) != 1:
        return None, 'DUPLICATE_STATUS'
    keys = [x.key for x in found[0].values]
    if any(keys.count(k) > 1 for k in DECISION_KEYS):
        return None, 'DUPLICATE_KEY'
    return {x.key: x.value for x in found[0].values}, vl.R_OK


class VelocityLimiterNode(Node):
    def __init__(self, **kwargs):
        super().__init__('rar_velocity_limiter', **kwargs)
        p = self.declare_parameter
        in_topic = p('input_topic', 'cmd_vel_smoothed').value
        out_topic = p('output_topic', 'cmd_vel_limited').value
        if _bare(out_topic) in PROTECTED or _bare(out_topic) == _bare(in_topic):
            raise RuntimeError('rar_velocity_limiter: refusing to publish on %r (another stage of the chain)'
                               % out_topic)
        d = vl.LimiterConfig()
        self.lim = vl.VelocityLimiter(vl.LimiterConfig(**{k: p(k, getattr(d, k)).value for k in CONFIG_KEYS}))
        self.status_name = p('decision_status_name', DECISION_STATUS).value
        self.pub = self.create_publisher(Twist, out_topic, 10)
        if _bare(self.pub.topic_name) in PROTECTED:     # the resolved name, so a remap cannot bypass the check
            raise RuntimeError('rar_velocity_limiter: output resolves to protected topic %r' % self.pub.topic_name)
        self.decision_topic = p('decision_topic', '/rar_supervisor/diagnostics').value
        self.status_pub = self.create_publisher(DiagnosticArray, p('status_topic', '/rar_limiter/diagnostics').value,
                                                10)
        self.create_subscription(Twist, in_topic, self._on_cmd, 10)     # 2-argument callback: (msg, MessageInfo)
        self.dec_sub = self.create_subscription(DiagnosticArray, self.decision_topic, self._on_decision,
                                                QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(p('status_period_s', 0.05).value, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.last = {'in': None, 'out': None, 'factor': None, 'reason': vl.R_NO_DECISION}
        self.zero_on_transition = 0                     # zeros sent by the timer (fallback)
        self.zero_on_decision = 0                       # zeros sent by the decision callback
        self.ignored_arrays = 0
        self.stale_commands = 0                         # commands older than COMMAND_MAX_AGE_S on arrival
        self.rclock = vl.ReceptionClock()               # reception stamps across CLOCK_REALTIME steps
        self.rclock.sample(*clock_pair())
        self._prev_reason = None
        self.get_logger().info('ENFORCING (opt-in): %s -> %s, decisions from %s' % (
            in_topic, out_topic, self.get_parameter('decision_topic').value))

    def _revoke(self, problem, now):
        """Drop the active decision (order history stays in the limiter) and record the zero cap."""
        self.lim.receive(None, now, problem, now=now)

    def _update_publishers(self, now=None):
        """Read the graph count; a non-exclusive graph revokes the cached decision. Returns the count."""
        now = time.monotonic() if now is None else now
        n = self.count_publishers(self.dec_sub.topic_name)
        self.lim.set_publisher_count(n)
        if n != 1 and self.lim.decision is not None:
            self._revoke('PUBLISHERS_NOT_ONE', now)
        return n

    def _send_zero(self, now):
        self.pub.publish(Twist())
        self.lim.note_zero(now)

    def _zero_if_needed(self, now):
        if self.lim.must_stop(now):                     # new STOP / malformed / publisher fault: one zero now
            self._send_zero(now)
            self.zero_on_decision += 1

    def _on_decision(self, arr, info):
        now, real = clock_pair()
        wall = self.rclock.reception(info.get('received_timestamp') if info else None, now, real)
        n = self._update_publishers(now)                # graph state first, then the ordered decision
        if n != 1:                                      # not exclusive: the new message is not accepted
            self.ignored_arrays += 1
            self._zero_if_needed(now)
            return
        kv, problem = select_decision(arr.status, self.status_name)
        if kv is None:                                  # missing / duplicate status / ambiguous key: fail closed
            self.ignored_arrays += 1
            self._revoke(problem, now)
            self._zero_if_needed(now)
            return
        if wall == -math.inf:                           # reception time unknown (clock steps): not trusted
            self._revoke('RECEPTION_TIME_UNKNOWN', now)
            self._zero_if_needed(now)
            return
        d, problem = vl.parse_decision(kv)
        self.lim.receive(d, wall, problem, now=now)
        self._zero_if_needed(now)

    def _on_cmd(self, msg, info=None):
        self._update_publishers()
        now, real = clock_pair()
        rx = self.rclock.reception(info.get('received_timestamp') if info else None, now, real)
        if now - rx > COMMAND_MAX_AGE_S:                # known backlog: never feed the old values to the rate logic
            self.stale_commands += 1
            self._send_zero(now)                        # zero emission re-anchors the limiter output at zero
            self.lim.recovering = True                  # the next fresh command ramps up from zero
            self.last.update({'in': (msg.linear.x, msg.angular.z), 'out': (0.0, 0.0), 'factor': 0.0,
                              'reason': R_COMMAND_STALE})
            return
        lin, ang, f, reason = self.lim.limit((msg.linear.x, msg.linear.y, msg.linear.z),
                                             (msg.angular.x, msg.angular.y, msg.angular.z), now)
        out = Twist()
        out.linear.x, out.linear.y, out.linear.z = lin
        out.angular.x, out.angular.y, out.angular.z = ang
        self.pub.publish(out)
        self.last.update({'in': (msg.linear.x, msg.angular.z), 'out': (lin[0], ang[2]), 'factor': f, 'reason': reason})

    def _tick(self):
        now, real = clock_pair()
        self.rclock.sample(now, real)                   # keeps the offset history fresh (20 Hz)
        self._update_publishers(now)
        if self.lim.must_stop(now):                     # fallback: stale decision or publisher change
            self._send_zero(now)
            self.zero_on_transition += 1
        v_max, w_max, reason = self.lim.envelope(now)
        if reason != self._prev_reason:
            self.get_logger().info('envelope: %s (v<=%.3f, w<=%.3f)' % (reason, v_max, w_max))
            self._prev_reason = reason
        d = self.lim.decision
        st = DiagnosticStatus(name='rar_limiter: status', hardware_id='opt_in_enforcement')
        st.level = DiagnosticStatus.OK if reason == vl.R_OK else (
            DiagnosticStatus.WARN if reason in (vl.DEGRADED, vl.RECOVERY_PENDING) else DiagnosticStatus.ERROR)
        st.message = '%s v<=%.3f w<=%.3f' % (reason, v_max, w_max)
        kv = [('enforcement', 'active'), ('envelope_reason', reason), ('v_max_mps', '%.4f' % v_max),
              ('w_max_radps', '%.4f' % w_max), ('decision_state', d.state if d else ''),
              ('decision_age_s', '' if d is None else '%.4f' % (now - self.lim.rx_wall)),
              ('decision_wall_s', '' if d is None else '%.4f' % d.decision_wall), ('wall_s', '%.4f' % now),
              ('last_in', str(self.last['in'])), ('last_out', str(self.last['out'])),
              ('last_factor', str(self.last['factor'])), ('last_reason', self.last['reason']),
              ('recovering', str(self.lim.recovering).lower()),
              ('zero_on_transition', self.zero_on_transition), ('zero_on_decision', self.zero_on_decision),
              ('ignored_arrays', self.ignored_arrays), ('stale_commands', self.stale_commands),
              ('decision_publishers', self.lim.publishers), ('revoke_problem', self.lim.malformed or ''),
              ('realtime_steps', self.rclock.steps),
              ('last_realtime_step_s', '%.4f' % (self.rclock.last_step_ns * 1e-9))]
        kv += sorted(self.lim.counts.items())
        st.values = [KeyValue(key=k, value=str(v)) for k, v in kv]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(st)
        self.status_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = VelocityLimiterNode()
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
