"""Task 13 (V2): ROS 2 adapter for the fault-aware mission manager (opt-in; not started by any V1 launch).

  ros2 run rar_sim_bringup rar_mission_manager --ros-args -p use_sim_time:=true -p policy:=fault_aware

Inputs
  /rar_mission/goal    geometry_msgs/PoseStamped   start a mission (accepted only while IDLE)
  /rar_mission/cancel  std_msgs/Empty              operator cancel
  /rar_mission/estop   std_msgs/Bool (data=true)   emergency stop (overrides cancel; never resubmits)
  /rar_supervisor/diagnostics, /rar_limiter/diagnostics (decision / status, monotonic stamps)
  TF map->base_footprint and map->odom; /clock (use_sim_time); navigate_to_pose/_action/status
Outputs
  navigate_to_pose goals (send and cancel only) and /rar_mission/status (DiagnosticArray, 10 Hz + transitions).
Task 14: clock_mode 'sampled' (default) takes simulation time from the supervisor decisions' monitor_stamp_s (20 Hz, only
from decisions accepted as fresh) instead of processing every /clock message in Python; run it with use_sim_time:=false.
'subscription' is the Task 13 behaviour (use_sim_time:=true, node clock). Nav2 result error codes feed the causal abort
attribution (mission_manager.py) and are published per attempt.
It publishes NO velocity command and does not subscribe to the command chain (invariant I1). All decisions are in
mission_manager.py; this node only converts observations and executes the returned actions.
"""

import json
import os
import signal
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Empty
from tf2_ros import Buffer, TransformListener

from rar_sim_bringup import mission_manager as mm

ACTIVE_STATUSES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
RESULT_EVENT = {GoalStatus.STATUS_SUCCEEDED: mm.EV_SUCCEEDED, GoalStatus.STATUS_ABORTED: mm.EV_ABORTED,
                GoalStatus.STATUS_CANCELED: mm.EV_CANCELED}
CONFIG_KEYS = ('max_attempts', 'min_resubmit_interval_s', 'deadline_sim_s', 'deadline_wall_s', 'accept_timeout_s',
               'cancel_timeout_s', 'max_decision_age_s', 'max_limiter_age_s', 'ready_settle_s',
               'attribution_window_s', 'max_interruption_s', 'tf_max_age_s', 'clock_jump_s', 'attribution',
               'progress_allowance_s', 'recovery_allowance_s')
CLOCK_MODES = ('sampled', 'subscription')


def status_values(arr, name):
    """key/values of the first status named `name` in a DiagnosticArray, or None."""
    for st in arr.status:
        if st.name == name:
            return {kv.key: kv.value for kv in st.values}
    return None


def to_float(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if v == v and abs(v) != float('inf') else None


def stamp_s(t):
    return t.sec + t.nanosec * 1e-9


class MissionManagerNode(Node):
    def __init__(self, **kwargs):
        super().__init__('rar_mission_manager', **kwargs)
        p = self.declare_parameter
        d = mm.MissionConfig()
        cfg = {k: p(k, getattr(d, k)).value for k in CONFIG_KEYS}
        self.mgr = mm.MissionManager(mm.MissionConfig(policy=p('policy', 'fault_aware').value, **cfg))
        self.clock_mode = p('clock_mode', 'sampled').value
        if self.clock_mode not in CLOCK_MODES:
            raise RuntimeError('clock_mode must be one of %s' % (CLOCK_MODES,))
        if self.clock_mode == 'sampled' and self.get_parameter('use_sim_time').value:
            self.get_logger().warning('clock_mode sampled ignores the node clock; use_sim_time:=false avoids the '
                                      'per-message /clock cost')
        self.global_frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.event_log = p('event_log_path', '').value
        self.target = None
        self.handles = {}                  # attempt id -> ClientGoalHandle
        self.goal_ids = {}                 # goal uuid bytes -> attempt id (Task 14: status-topic fallback)
        self.status_terminal = {}          # attempt id -> (first wall seen terminal on the status topic, status)
        self.result_seen = set()
        self.result_grace_s = p('result_grace_s', 2.0).value
        self.cancel_on_accept = set()
        self.status_names = (p('decision_status_name', 'rar_supervisor: decision').value,
                             p('limiter_status_name', 'rar_limiter: status').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, p('action_name', 'navigate_to_pose').value)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.active_goals = None
        self.create_subscription(GoalStatusArray, '%s/_action/status' % self.client._action_name, self._on_status,
                                 status_qos)
        self.create_subscription(DiagnosticArray, p('decision_topic', '/rar_supervisor/diagnostics').value,
                                 self._on_decision, 10)
        self.create_subscription(DiagnosticArray, p('limiter_topic', '/rar_limiter/diagnostics').value,
                                 self._on_limiter, 10)
        self.create_subscription(PoseStamped, '/rar_mission/goal', self._on_goal, 10)
        self.create_subscription(Empty, '/rar_mission/cancel', lambda _m: self._operator('cancel'), 10)
        self.create_subscription(Bool, '/rar_mission/estop', lambda m: m.data and self._operator('estop'), 10)
        self.pub = self.create_publisher(DiagnosticArray, '/rar_mission/status', 10)
        self.n_trans = 0
        self.create_timer(p('step_period_s', 0.1).value, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('mission manager ready (policy %s, attribution %s, clock %s; sends goals only, no '
                               'velocity commands)' % (self.mgr.cfg.policy, self.mgr.cfg.attribution, self.clock_mode))

    # ---- observations ----------------------------------------------------------------------------------------------
    def _on_decision(self, arr):
        kv = status_values(arr, self.status_names[0])
        if kv is None:
            self.mgr.counters['malformed'] += 1
            return
        rx = time.monotonic()
        ok = self.mgr.on_decision(kv.get('state'), to_float(kv.get('decision_wall_s')), rx)
        if ok and self.clock_mode == 'sampled':
            ms = to_float(kv.get('monitor_stamp_s'))
            if ms is not None:
                self.mgr.on_clock(ms, rx)            # sim-time sample; jump detection as before (I7)
                self._execute(self.mgr.take_pending_cancels())

    def _on_limiter(self, arr):
        kv = status_values(arr, self.status_names[1])
        if kv is None:
            self.mgr.counters['malformed'] += 1
            return
        self.mgr.on_limiter(kv.get('envelope_reason'), to_float(kv.get('wall_s')))

    def _on_status(self, msg):
        self.active_goals = sum(1 for s in msg.status_list if s.status in ACTIVE_STATUSES)
        now = time.monotonic()
        for st in msg.status_list:                   # Task 14: remember when our own goals became terminal
            aid = self.goal_ids.get(bytes(st.goal_info.goal_id.uuid))
            if aid is not None and st.status in RESULT_EVENT and aid not in self.status_terminal:
                self.status_terminal[aid] = (now, st.status)

    def _status_fallback(self, wall):
        """A lost result reply must not leave the mission ACTIVE: if the status topic shows our goal terminal and no
        result arrived within result_grace_s, report the terminal status with an unknown error code."""
        for aid, (t0, status) in list(self.status_terminal.items()):
            if aid in self.result_seen:
                continue
            if wall - t0 >= self.result_grace_s:
                self.result_seen.add(aid)
                self.mgr.counters['result_fallbacks'] = self.mgr.counters.get('result_fallbacks', 0) + 1
                self.get_logger().warning('goal %d: no result within %.1f s of terminal status %d; using the status'
                                          % (aid, self.result_grace_s, status))
                self.mgr.on_goal_event(aid, RESULT_EVENT[status], wall, None, 'result reply not received')

    def _lookup(self, target, source):
        try:
            tr = self.tf_buffer.lookup_transform(target, source, Time())
            return stamp_s(tr.header.stamp)
        except Exception:  # noqa: BLE001 - any lookup failure means "no fresh transform"
            return None

    def _observe(self, wall):
        if self.clock_mode == 'subscription':
            now = self.get_clock().now()
            if now.nanoseconds > 0:
                self.mgr.on_clock(now.nanoseconds * 1e-9, wall)
        base = self._lookup(self.global_frame, self.base_frame)
        self.mgr.on_tf(base is not None, base, self._lookup(self.global_frame, self.odom_frame))
        self.mgr.on_server(self.client.server_is_ready(), self.active_goals)

    # ---- operator input --------------------------------------------------------------------------------------------
    def _on_goal(self, msg):
        if self.mgr.state != mm.IDLE:
            self.get_logger().warning('mission request ignored: state %s' % self.mgr.state)
            return
        self.target = msg
        self.mgr.start(time.monotonic())

    def _operator(self, kind):
        wall = time.monotonic()
        (self.mgr.estop if kind == 'estop' else self.mgr.cancel)(wall)
        self._execute(self.mgr.take_pending_cancels())

    # ---- actions ---------------------------------------------------------------------------------------------------
    def _execute(self, actions):
        for kind, aid in actions:
            if kind == 'send':
                self._send(aid)
            elif kind == 'cancel':
                h = self.handles.get(aid)
                if h is not None:
                    h.cancel_goal_async()
                else:
                    self.cancel_on_accept.add(aid)

    def _send(self, aid):
        goal = NavigateToPose.Goal()
        goal.pose = self.target
        goal.pose.header.stamp = Time().to_msg()      # latest available transform, as the CLI tools do
        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(lambda f, aid=aid: self._on_response(aid, f))

    def _on_response(self, aid, fut):
        wall = time.monotonic()
        try:
            h = fut.result()
        except Exception:  # noqa: BLE001
            h = None
        if h is None or not h.accepted:
            self.mgr.on_goal_event(aid, mm.EV_REJECTED, wall)
            return
        self.handles[aid] = h
        self.goal_ids[bytes(h.goal_id.uuid)] = aid
        att = self.mgr.attempts[aid - 1]
        if aid in self.cancel_on_accept or att.status not in ('pending',):
            h.cancel_goal_async()                      # late acceptance of a timed-out or cancelled attempt
        self.mgr.on_goal_event(aid, mm.EV_ACCEPTED, wall)
        h.get_result_async().add_done_callback(lambda f, aid=aid: self._on_result(aid, f))

    def _on_result(self, aid, fut):
        if aid in self.result_seen:
            return                                     # already reported through the status fallback
        self.result_seen.add(aid)
        code, msg = None, None
        try:
            res = fut.result()
            status = res.status
            code = int(getattr(res.result, 'error_code', 0))
            msg = str(getattr(res.result, 'error_msg', ''))[:200]
        except Exception:  # noqa: BLE001
            status = GoalStatus.STATUS_ABORTED
        self.mgr.on_goal_event(aid, RESULT_EVENT.get(status, mm.EV_ABORTED), time.monotonic(), code, msg)

    # ---- loop ------------------------------------------------------------------------------------------------------
    def _tick(self):
        wall = time.monotonic()
        self._observe(wall)
        self._status_fallback(wall)
        self._execute(self.mgr.take_pending_cancels())
        self._execute(self.mgr.step(wall))
        self._publish(wall)

    def _publish(self, wall):
        m = self.mgr
        new = m.transitions[self.n_trans:]
        self.n_trans = len(m.transitions)
        if new and self.event_log:
            try:
                with open(self.event_log, 'a') as f:
                    for t in new:
                        last = m.attempts[-1] if m.attempts else None
                        f.write(json.dumps({'wall': t.wall, 'sim': t.sim, 'old': t.old, 'new': t.new,
                                            'reason': t.reason, 'attempts': len(m.attempts),
                                            'last_attempt': None if last is None else {
                                                'id': last.id, 'status': last.status, 'class': last.abort_class,
                                                'attribution': last.abort_reason, 'error_code': last.error_code,
                                                'error_msg': last.error_msg,
                                                'safety_interruptions': last.safety_interruptions}}) + '\n')
                    f.flush()
                    os.fsync(f.fileno())
            except OSError as e:
                self.get_logger().error('event log write failed: %s' % e)
        for t in new:
            self.get_logger().info('mission: %s -> %s (%s)' % (t.old, t.new, t.reason))
        o, s = m.obs, m.summary()
        st = DiagnosticStatus()
        st.name = 'rar_mission: status'
        st.level = {mm.FAILED: DiagnosticStatus.ERROR, mm.ESTOPPED: DiagnosticStatus.ERROR,
                    mm.WAITING: DiagnosticStatus.WARN}.get(m.state, DiagnosticStatus.OK)
        st.message = '%s %s' % (m.state, m.reason)
        cur = m.attempts[-1] if m.attempts else None
        kv = [('state', m.state), ('reason', m.reason), ('policy', s['policy']), ('attempts', s['attempts']),
              ('resubmissions', s['resubmissions']), ('wait_reasons', ','.join(s['wait_reasons'])),
              ('current_attempt', cur.id if cur else ''), ('current_status', cur.status if cur else ''),
              ('decision_state', o.decision_state or ''), ('active_goals', '' if o.active_goals is None else
                                                           o.active_goals),
              ('tf_ok', str(o.tf_ok).lower()), ('wall_s', '%.4f' % wall), ('transitions', len(m.transitions)),
              ('last_transition', '' if not m.transitions else '%s->%s %s' % (
                  m.transitions[-1].old, m.transitions[-1].new, m.transitions[-1].reason)),
              ('attempt_log', json.dumps([[a.id, a.status, a.abort_class, round(a.sent_wall, 4),
                                           None if a.end_wall is None else round(a.end_wall, 4), a.abort_reason,
                                           a.error_code, a.error_msg, a.safety_interruptions]
                                          for a in m.attempts])),
              ('attribution', m.cfg.attribution), ('clock_mode', self.clock_mode),
              ('sim_s', '' if o.sim is None else '%.3f' % o.sim)]
        kv += [('counter_%s' % k, v) for k, v in s['counters'].items()]
        st.values = [KeyValue(key=k, value=str(v)) for k, v in kv]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(st)
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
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
