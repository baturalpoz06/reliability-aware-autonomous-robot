"""Task 11B: ROS wiring of the opt-in velocity limiter (rclpy only, no Gazebo), with a fake supervisor and smoother."""

import os
import pathlib
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from geometry_msgs.msg import Twist

import pytest

from rar_sim_bringup.velocity_limiter_node import select_decision, VelocityLimiterNode

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

DOMAIN = 227
PKG = pathlib.Path(__file__).resolve().parents[1] / 'rar_sim_bringup'
ENV = {'NORMAL': ('0.1500', '0.5000', 'false'), 'DEGRADED': ('0.0750', '0.2500', 'false'),
       'STOP_REQUIRED': ('0.0000', '0.0000', 'true')}
# Task 11B.1: after a restriction the output returns at <= 1.0 rad/s^2 (0.05 rad/s per 20 Hz command), so reaching
# w = 0.5 from zero takes >= 10 commands (0.5 s); 1.2 s leaves margin for executor jitter.
RECOVER_S = 1.2
QUIET_S = 0.5          # measured quiescence: no output observed for this long
QUIET_BOUND_S = 4.0    # upper bound on waiting for quiescence


@pytest.fixture
def ros():
    old = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(domain_id=DOMAIN)
    yield
    rclpy.try_shutdown()
    if old is None:
        os.environ.pop('ROS_AUTOMATIC_DISCOVERY_RANGE', None)
    else:
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = old


def _decision(state):
    v, w, stop = ENV.get(state, ('0.1500', '0.5000', 'false'))
    st = DiagnosticStatus(name='rar_supervisor: decision')
    st.values = [KeyValue(key=k, value=x) for k, x in (('state', state), ('v_max_mps', v), ('w_max_radps', w),
                                                       ('stop_required', stop),
                                                       ('decision_wall_s', '%.4f' % time.monotonic()))]
    arr = DiagnosticArray()
    arr.status.append(st)
    return arr


def test_limiter_node_enforces_decisions_and_fails_closed(ros):
    lim = VelocityLimiterNode(parameter_overrides=[
        Parameter('input_topic', value='/t11b/in'), Parameter('output_topic', value='/t11b/out'),
        Parameter('decision_topic', value='/t11b/decisions'), Parameter('status_topic', value='/t11b/status')])
    src = rclpy.create_node('t11b_fakes')
    cmd_pub = src.create_publisher(Twist, '/t11b/in', 10)
    dec_pub = src.create_publisher(DiagnosticArray, '/t11b/decisions', 10)
    out, status = [], []
    src.create_subscription(Twist, '/t11b/out', lambda m: out.append((time.monotonic(), m.linear.x, m.angular.z)), 50)
    src.create_subscription(DiagnosticArray, '/t11b/status', lambda a: status.append(
        {x.key: x.value for x in a.status[0].values}), 50)
    mode = {'state': 'NORMAL', 'decisions': True, 'cmds': True}

    def tick():
        if mode['decisions']:
            dec_pub.publish(_decision(mode['state']))
        if mode['cmds']:
            c = Twist()
            c.linear.x, c.angular.z = 0.1, 0.5
            cmd_pub.publish(c)
    src.create_timer(0.05, tick)
    ex = SingleThreadedExecutor()
    ex.add_node(lim)
    ex.add_node(src)

    def spin(s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.01)

    def last_out():
        return out[-1][1:] if out else None
    try:
        spin(1.5)
        assert last_out() == pytest.approx((0.1, 0.5))
        mode['state'] = 'DEGRADED'
        spin(0.6)
        assert last_out() == pytest.approx((0.05, 0.25))
        mode['state'] = 'STOP_REQUIRED'
        spin(0.6)
        assert last_out() == (0.0, 0.0) and int(status[-1]['zero_on_decision']) >= 1
        mode['state'] = 'NORMAL'
        spin(RECOVER_S)
        assert last_out() == pytest.approx((0.1, 0.5))
        mode['state'] = 'FAST'                                 # malformed state
        spin(0.6)
        assert last_out() == (0.0, 0.0) and status[-1]['envelope_reason'] == 'DECISION_MALFORMED'
        mode['state'] = 'NORMAL'
        spin(RECOVER_S)
        assert last_out() == pytest.approx((0.1, 0.5))
        mode['decisions'] = False                              # supervisor disappears, commands continue
        w0 = time.monotonic()
        while time.monotonic() - w0 < 2.0 and last_out() != (0.0, 0.0):
            ex.spin_once(timeout_sec=0.01)
        assert last_out() == (0.0, 0.0) and 0.2 <= time.monotonic() - w0 <= 0.8
        spin(0.2)                                              # the status is published on the next timer tick
        assert status[-1]['envelope_reason'] == 'DECISION_STALE' and last_out() == (0.0, 0.0)
        mode['decisions'] = True
        spin(RECOVER_S)
        assert last_out() == pytest.approx((0.1, 0.5))
        # Stop only the commands; decisions stay alive. Drain already in-flight samples and establish quiescence.
        mode['cmds'] = False
        q0 = time.monotonic()
        while time.monotonic() - q0 < QUIET_BOUND_S:
            ex.spin_once(timeout_sec=0.01)
            if time.monotonic() - (out[-1][0] if out else q0) >= QUIET_S and time.monotonic() - q0 >= QUIET_S:
                break
        assert time.monotonic() - (out[-1][0] if out else q0) >= QUIET_S, 'output did not quiesce'
        n0, z0 = len(out), int(status[-1]['zero_on_transition'])
        # Now only the decisions stop: exactly one timer zero and nothing nonzero afterwards.
        mode['decisions'] = False
        spin(1.5)
        new = out[n0:]
        assert [o[1:] for o in new] == [(0.0, 0.0)] and int(status[-1]['zero_on_transition']) == z0 + 1
    finally:
        ex.shutdown()
        lim.destroy_node()
        src.destroy_node()


@pytest.mark.parametrize('topic', ['cmd_vel', '/cmd_vel', '/cmd_vel_guarded', 'cmd_vel_nav', 'cmd_vel_smoothed'])
def test_limiter_refuses_protected_outputs(ros, topic):
    with pytest.raises(RuntimeError):
        VelocityLimiterNode(parameter_overrides=[Parameter('output_topic', value=topic)])


def test_limiter_refuses_a_remap_onto_a_protected_topic(ros):
    with pytest.raises(RuntimeError):
        VelocityLimiterNode(cli_args=['--ros-args', '-r', 'cmd_vel_limited:=cmd_vel'])


def test_limiter_publishes_only_its_output_and_status(ros):
    lim = VelocityLimiterNode()
    try:
        pubs = {n for n, _ in lim.get_publisher_names_and_types_by_node(lim.get_name(), lim.get_namespace())}
        assert pubs == {'/cmd_vel_limited', '/rar_limiter/diagnostics', '/rosout', '/parameter_events'}, pubs
        subs = {n for n, _ in lim.get_subscriber_names_and_types_by_node(lim.get_name(), lim.get_namespace())}
        assert {'/cmd_vel_smoothed', '/rar_supervisor/diagnostics'} <= subs
    finally:
        lim.destroy_node()


def test_enforced_launch_only_remaps_the_collision_monitor_input():
    text = (PKG.parent / 'launch' / 'nav2_enforced.launch.py').read_text()
    assert "SetRemap(src='collision_monitor:cmd_vel_smoothed', dst='cmd_vel_limited')" in text
    assert text.count('SetRemap(') == 1 and 'params_file' not in text


# ---- Task 11B.1 decision gate: deterministic, the graph count and the publisher are replaced by fakes ----------------

NAME = 'rar_supervisor: decision'


def _status(name=NAME, extra=(), state='NORMAL', wall=None):
    v, w, stop = ENV[state]
    st = DiagnosticStatus(name=name)
    kv = [('state', state), ('v_max_mps', v), ('w_max_radps', w), ('stop_required', stop),
          ('decision_wall_s', '%.6f' % (time.monotonic() if wall is None else wall))] + list(extra)
    st.values = [KeyValue(key=k, value=x) for k, x in kv]
    return st


def _arr(*statuses):
    arr = DiagnosticArray()
    arr.status = list(statuses)
    return arr


class _Pub:
    topic_name = '/fake'

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append((msg.linear.x, msg.angular.z))


@pytest.fixture
def gate(ros):
    node = VelocityLimiterNode(parameter_overrides=[
        Parameter('input_topic', value='/t11b1/in'), Parameter('output_topic', value='/t11b1/out'),
        Parameter('decision_topic', value='/t11b1/decisions'), Parameter('status_topic', value='/t11b1/status')])
    node.fake_count = {'n': 1}
    node.count_publishers = lambda topic: node.fake_count['n']
    node.pub = _Pub()
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.1, 0.5
    node.cmd = cmd
    yield node
    node.destroy_node()


def _moving(node):
    """Accept a valid decision and forward a moving command."""
    node._on_decision(_arr(_status()), None)
    assert node.lim.decision is not None
    node._on_cmd(node.cmd)
    assert node.lim.moving and node.pub.sent[-1] != (0.0, 0.0)
    node.pub.sent.clear()


def test_select_decision_helper():
    kv, problem = select_decision([_status()], NAME)
    assert problem == 'OK' and kv['state'] == 'NORMAL'
    assert select_decision([], NAME) == (None, 'MISSING_STATUS')
    assert select_decision([_status(name='other')], NAME) == (None, 'MISSING_STATUS')
    assert select_decision([_status(), _status()], NAME) == (None, 'DUPLICATE_STATUS')
    assert select_decision([_status(extra=[('state', 'STOP_REQUIRED')])], NAME) == (None, 'DUPLICATE_KEY')
    assert select_decision([_status(extra=[('v_max_mps', '9')])], NAME) == (None, 'DUPLICATE_KEY')
    kv, problem = select_decision([_status(extra=[('note', 'a'), ('note', 'b')])], NAME)   # irrelevant key: fine
    assert problem == 'OK'


@pytest.mark.parametrize('bad', ['missing', 'other_name', 'duplicate_status', 'duplicate_key', 'empty'])
def test_ambiguous_decision_array_revokes_and_zeroes_once(gate, bad):
    _moving(gate)
    arrays = {'missing': _arr(), 'other_name': _arr(_status(name='something else')),
              'duplicate_status': _arr(_status(), _status()),
              'duplicate_key': _arr(_status(extra=[('state', 'STOP_REQUIRED')])), 'empty': _arr(_status(), _status(
                  name='x'), _status())}
    gate._on_decision(arrays[bad], None)
    assert gate.lim.decision is None
    assert gate.pub.sent == [(0.0, 0.0)] and gate.zero_on_decision == 1
    assert gate.lim.envelope(time.monotonic())[:2] == (0.0, 0.0)
    gate._on_decision(arrays[bad], None)                       # already stopped: no second zero
    assert gate.pub.sent == [(0.0, 0.0)]
    gate._on_cmd(gate.cmd)                                     # the next command is zero too
    assert gate.pub.sent[-1] == (0.0, 0.0)


def test_ambiguity_keeps_anti_replay_history(gate):
    _moving(gate)
    newest = gate.lim.newest_wall
    gate._on_decision(_arr(), None)
    assert gate.lim.newest_wall == newest
    gate._on_decision(_arr(_status(wall=newest - 0.001)), None)        # an older decision is still out of order
    assert gate.lim.decision is None and gate.lim.counts['out_of_order'] == 1


def test_decision_not_accepted_unless_exactly_one_publisher(gate):
    _moving(gate)
    for n in (0, 2):
        gate.fake_count['n'] = n
        gate._on_decision(_arr(_status()), None)               # a valid, fresh message, but the graph is not exclusive
        assert gate.lim.decision is None and gate.lim.publishers == n
        assert gate.lim.envelope(time.monotonic())[2] == 'DECISION_PUBLISHERS_NOT_ONE'
        assert gate.pub.sent.count((0.0, 0.0)) <= 1
    assert gate.pub.sent == [(0.0, 0.0)] and gate.zero_on_decision == 1


def test_no_old_trust_after_exclusivity_returns(gate):
    _moving(gate)
    gate.fake_count['n'] = 2
    gate._on_decision(_arr(_status()), None)                   # observed by the decision callback
    gate.fake_count['n'] = 1
    assert gate.lim.envelope(time.monotonic())[:2] == (0.0, 0.0)       # old decision not revived
    gate._on_cmd(gate.cmd)
    assert gate.pub.sent[-1] == (0.0, 0.0)
    gate._on_decision(_arr(_status()), None)                   # a fresh valid decision restores trust (ramped)
    assert gate.lim.decision is not None and gate.lim.envelope(time.monotonic())[2] == 'OK'


@pytest.mark.parametrize('observer', ['timer', 'command'])
def test_timer_or_command_observing_loss_revokes_cache(gate, observer):
    _moving(gate)
    old = gate.lim.decision
    gate.fake_count['n'] = 2
    (gate._tick if observer == 'timer' else (lambda: gate._on_cmd(gate.cmd)))()
    assert gate.lim.decision is None
    assert gate.pub.sent[-1] == (0.0, 0.0)
    gate.fake_count['n'] = 1                                   # exclusivity returns without a new decision
    gate._tick()
    assert gate.lim.decision is None and gate.lim.envelope(time.monotonic())[2] in ('NO_DECISION',
                                                                                     'DECISION_MALFORMED')
    gate._on_cmd(gate.cmd)
    assert gate.pub.sent[-1] == (0.0, 0.0)
    gate._on_decision(_arr(_status(state='NORMAL', wall=old.decision_wall)), None)    # replay of the old one: ignored
    assert gate.lim.decision is None
    gate._on_decision(_arr(_status()), None)                   # fresh: accepted
    assert gate.lim.decision is not None


def test_aged_command_backlog_is_zeroed_and_reanchors_recovery(gate):
    gate._on_decision(_arr(_status()), None)
    fresh = {'received_timestamp': time.time_ns() - 100_000_000}      # 0.1 s old: still fresh, forwarded unchanged
    gate._on_cmd(gate.cmd, fresh)
    assert gate.pub.sent[-1] == pytest.approx((0.1, 0.5)) and gate.stale_commands == 0
    gate.pub.sent.clear()
    aged = {'received_timestamp': time.time_ns() - 400_000_000}       # known backlog beyond 0.25 s
    gate._on_cmd(gate.cmd, aged)
    assert gate.pub.sent == [(0.0, 0.0)] and gate.stale_commands == 1 and not gate.lim.moving
    assert gate.last['reason'] == 'COMMAND_STALE'
    gate._on_cmd(gate.cmd, {'received_timestamp': time.time_ns()})     # fresh command resumes from zero, rate bound
    assert 0.0 <= gate.pub.sent[-1][0] < 0.1 and gate.stale_commands == 1


# ---- b05 false stop: CLOCK_REALTIME steps (systemd-timesyncd on this WSL2 host: about +2.9 s every 32 s) -----------

class _SteppedClock:
    """time.monotonic() / time.time_ns() of one host; `step` moves CLOCK_REALTIME only (as clock_settime does)."""

    def __init__(self, t0=5000.0):
        self.t, self.off = t0, 1_795_592_177_382_600_000

    def monotonic(self):
        return self.t

    def time_ns(self):
        return round(self.t * 1e9) + self.off

    def step(self, s):
        self.off += round(s * 1e9)


@pytest.fixture
def stepped(ros, monkeypatch):
    import rar_sim_bringup.velocity_limiter_node as vln
    clk = _SteppedClock()
    monkeypatch.setattr(vln, 'time', clk)            # before construction: the node only ever sees this clock
    node = VelocityLimiterNode(parameter_overrides=[
        Parameter('input_topic', value='/t11b1s/in'), Parameter('output_topic', value='/t11b1s/out'),
        Parameter('decision_topic', value='/t11b1s/decisions'), Parameter('status_topic', value='/t11b1s/status')])
    node.count_publishers = lambda topic: 1
    node.pub = _Pub()
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.0, 0.5
    node.cmd = cmd
    yield node, clk
    node.destroy_node()


def _drive(node, clk, n=4):
    """n supervisor/command/timer periods of clean driving (20 Hz, 1 ms DDS-reception-to-callback delay)."""
    for _ in range(n):
        clk.t += 0.0124
        node._on_decision(_arr(_status(wall=clk.t - 0.0024)), {'received_timestamp': clk.time_ns() - 1_000_000})
        clk.t += 0.0212
        node._on_cmd(node.cmd, {'received_timestamp': clk.time_ns() - 1_000_000})
        clk.t += 0.0164
        node._tick()
    assert node.pub.sent and node.pub.sent[-1] == pytest.approx((0.0, 0.5))
    node.pub.sent.clear()


def test_b05_realtime_step_while_a_decision_is_in_flight_is_not_a_false_stop(stepped):
    node, clk = stepped
    _drive(node, clk)
    clk.t += 0.0124
    rx = clk.time_ns() - 1_000_000                  # DDS reception stamp taken before the step ...
    clk.step(3.0102)                                # ... realtime steps (b05: +3.0102 s) before the callback
    node._on_decision(_arr(_status(wall=clk.t - 0.0024)), {'received_timestamp': rx})
    assert node.lim.malformed is None and node.lim.decision is not None
    assert node.pub.sent == [] and node.zero_on_decision == 0        # b05: one zero here (DECISION_TIME_IN_FUTURE)
    clk.t += 0.0212
    node._on_cmd(node.cmd, {'received_timestamp': clk.time_ns() - 1_000_000})
    assert node.pub.sent == [pytest.approx((0.0, 0.5))]               # b05: zero, then RECOVERY_RAMP 0.05, 0.10 ...
    _drive(node, clk, 2)


def test_realtime_step_while_a_command_is_in_flight_is_not_stale(stepped):
    node, clk = stepped
    _drive(node, clk)
    clk.t += 0.0336
    rx = clk.time_ns() - 1_000_000
    clk.step(2.93)
    node._on_cmd(node.cmd, {'received_timestamp': rx})
    assert node.stale_commands == 0 and node.pub.sent == [pytest.approx((0.0, 0.5))]


@pytest.mark.parametrize('step_s', [2.93, -2.93])
def test_known_backlog_across_a_realtime_step_still_fails_closed(stepped, step_s):
    """A process stall of 0.4 s (no callback, no timer) with a realtime step inside it: the command received at the
    start of the stall is still a known 0.4 s backlog and is zeroed. (Before the fix a backward step hid it: the
    negative age was clamped to zero and the old command was forwarded as fresh.)"""
    node, clk = stepped
    _drive(node, clk)
    clk.t += 0.01
    rx = clk.time_ns()                               # received just after the last sample, then the process stalls
    clk.step(step_s)
    clk.t += 0.40
    node._on_decision(_arr(_status(wall=clk.t - 0.0024)), {'received_timestamp': clk.time_ns() - 1_000_000})
    node._on_cmd(node.cmd, {'received_timestamp': rx})
    assert node.stale_commands == 1 and node.pub.sent[-1] == (0.0, 0.0) and node.last['reason'] == 'COMMAND_STALE'


def test_future_dated_and_aged_decisions_still_fail_closed_across_a_step(stepped):
    node, clk = stepped
    _drive(node, clk)
    clk.t += 0.0124
    rx = clk.time_ns() - 1_000_000
    clk.step(3.0102)
    node._on_decision(_arr(_status(wall=clk.t + 1.0)), {'received_timestamp': rx})      # genuinely future-dated
    assert node.lim.decision is None and node.lim.malformed == 'DECISION_TIME_IN_FUTURE'
    assert node.pub.sent == [(0.0, 0.0)]
    _drive(node, clk, 12)                                            # fresh valid decisions restore (ramped)
    clk.t += 0.01
    rx = clk.time_ns()
    clk.step(3.0102)
    clk.t += 0.30                                                    # 0.3 s stall: the decision is a known backlog
    node._on_decision(_arr(_status(wall=clk.t - 0.3005)), {'received_timestamp': rx})
    assert node.lim.envelope(clk.t)[:2] == (0.0, 0.0)            # stale (fixed) / malformed (current): zero
    node._on_cmd(node.cmd, {'received_timestamp': clk.time_ns() - 1_000_000})
    assert node.pub.sent[-1] == (0.0, 0.0)


def test_status_names_the_revocation_problem(stepped):
    node, clk = stepped
    _drive(node, clk)
    sent = []
    node.status_pub = type('P', (), {'publish': lambda self, a: sent.append(
        {x.key: x.value for x in a.status[0].values})})()
    node._on_decision(_arr(_status(wall=clk.t + 1.0)), {'received_timestamp': clk.time_ns()})
    node._tick()
    assert sent[-1]['envelope_reason'] == 'DECISION_MALFORMED'
    assert sent[-1]['revoke_problem'] == 'DECISION_TIME_IN_FUTURE'


def test_inconsistent_reception_stamps_revoke_and_zero_then_release_is_ramped(stepped):
    """Review m2: a stamp that fits no recorded realtime-monotonic offset (here 10 s in the future) has an unknown
    reception time: a decision is revoked (RECEPTION_TIME_UNKNOWN, one zero), a command counts as stale (one zero)."""
    node, clk = stepped
    _drive(node, clk)
    clk.t += 0.0124
    node._on_decision(_arr(_status(wall=clk.t - 0.0024)), {'received_timestamp': clk.time_ns() + 10_000_000_000})
    assert node.lim.decision is None and node.lim.malformed == 'RECEPTION_TIME_UNKNOWN'
    assert node.pub.sent == [(0.0, 0.0)] and node.zero_on_decision == 1
    node.pub.sent.clear()
    clk.t += 0.0212
    node._on_cmd(node.cmd, {'received_timestamp': clk.time_ns() + 10_000_000_000})
    assert node.pub.sent == [(0.0, 0.0)] and node.stale_commands == 1 and node.last['reason'] == 'COMMAND_STALE'
    node.pub.sent.clear()
    for _ in range(3):                                               # valid decisions and commands again: ramped
        clk.t += 0.0124
        node._on_decision(_arr(_status(wall=clk.t - 0.0024)), {'received_timestamp': clk.time_ns() - 1_000_000})
        clk.t += 0.0376
        node._on_cmd(node.cmd, {'received_timestamp': clk.time_ns() - 1_000_000})
    ws = [w for _, w in node.pub.sent]
    assert len(ws) == 3 and 0.0 < ws[0] < ws[1] < ws[2] < 0.5
    assert all(b - a <= 0.05 + 1e-9 for a, b in zip([0.0] + ws, ws))   # <= 1.0 rad/s^2 x 0.05 s per command
