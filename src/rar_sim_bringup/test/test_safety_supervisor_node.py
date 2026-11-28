"""Task 11A: ROS wiring of the shadow-mode safety supervisor (rclpy only, no Gazebo).

A fake monitor publishes DiagnosticArrays with the Task 10C schema on a test topic; the supervisor runs in-process with
use_sim_time and no /clock at all, so its decisions can only come from the steady timer.
"""

import os
import pathlib
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

import pytest

from rar_sim_bringup.safety_supervisor_node import SafetySupervisorNode

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

DOMAIN = 228
PKG = pathlib.Path(__file__).resolve().parents[1] / 'rar_sim_bringup'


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


def _array(stamp, lidar_topic='/scan', lidar='HEALTHY', prefix='t11a'):
    arr = DiagnosticArray()
    arr.header.stamp.sec, arr.header.stamp.nanosec = int(stamp), int(round((stamp % 1) * 1e9)) % 1_000_000_000
    for short, kv in (('sim_clock', {'state': 'RUNNING', 'clock_events': '0', 'stall_count': '0'}),
                      ('lidar', {'state': lidar, 'topic': lidar_topic}), ('imu', {'state': 'HEALTHY', 'topic': '/imu'}),
                      ('odom', {'state': 'HEALTHY', 'topic': '/odom'}),
                      ('yaw_rate_consistency', {'state': 'CONSISTENT'})):
        s = DiagnosticStatus(name='%s: %s' % (prefix, short))
        s.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        arr.status.append(s)
    return arr


def test_shadow_supervisor_decides_on_the_steady_timer(ros):
    sup = SafetySupervisorNode(parameter_overrides=[
        Parameter('use_sim_time', value=True), Parameter('input_topic', value='/t11a/diagnostics'),
        Parameter('output_topic', value='/t11a/supervisor'), Parameter('expected_prefix', value='t11a')])
    src = rclpy.create_node('t11a_fake_monitor')
    pub = src.create_publisher(DiagnosticArray, '/t11a/diagnostics', 10)
    out = []
    src.create_subscription(DiagnosticArray, '/t11a/supervisor', lambda a: out.append(
        (time.monotonic(), {x.key: x.value for x in a.status[0].values}, a.status[0].level)), 10)
    mode = {'publish': True, 'lidar_topic': '/scan', 't': 100.0}

    def tick():
        if mode['publish']:
            mode['t'] += 0.05
            pub.publish(_array(mode['t'], lidar_topic=mode['lidar_topic']))
    src.create_timer(0.05, tick)
    ex = SingleThreadedExecutor()
    ex.add_node(sup)
    ex.add_node(src)

    def spin_until(cond, limit):
        end = time.monotonic() + limit
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.01)
            if out and cond(out[-1][1]):
                return time.monotonic()
        return None
    try:
        t0 = time.monotonic()
        assert spin_until(lambda d: d['state'] == 'NORMAL', 6.0) is not None
        assert time.monotonic() - t0 >= 2.0                     # recovery interval from the initial STOP_REQUIRED
        d = out[-1][1]
        assert d['mode'] == 'SHADOW' and d['enforcement'] == 'disabled' and out[-1][2] == DiagnosticStatus.OK
        assert d['v_max_mps'] == '0.1500' and d['stop_required'] == 'false'
        states = [o[1]['state'] for o in out]
        assert states[0] == 'STOP_REQUIRED' and 'RECOVERY_PENDING' in states
        mode['publish'] = False                                 # the monitor disappears
        w_stop = time.monotonic()
        w = spin_until(lambda d: d['state'] == 'STOP_REQUIRED', 3.0)
        assert w is not None and 0.45 <= w - w_stop <= 1.2, w and w - w_stop
        assert out[-1][1]['reasons'] == 'DIAGNOSTICS_STALE' and out[-1][2] == DiagnosticStatus.ERROR
        n = len(out)
        spin_until(lambda d: False, 1.0)                        # still publishing decisions without any input or /clock
        assert len(out) - n >= 10
        mode['publish'], mode['lidar_topic'] = True, '/rar_fault/scan'   # wrong provenance for the LiDAR status
        spin_until(lambda d: False, 1.5)
        d = out[-1][1]
        assert d['state'] == 'STOP_REQUIRED' and 'LIDAR_STATUS_MISSING' in d['reasons']
        assert int(d['provenance_rejects']) > 0
    finally:
        ex.shutdown()
        sup.destroy_node()
        src.destroy_node()


def test_relative_monitor_topic_names_pass_provenance():
    """The live monitor reports `topic` as its parameter value, e.g. 'scan' (Task 10C session t10c_p01)."""
    from rar_sim_bringup.safety_supervisor_node import parse_array, SENSOR_TOPICS
    rep, rejects = parse_array(_array(5.0, lidar_topic='scan'), 't11a', SENSOR_TOPICS)
    assert rejects == 0 and rep.statuses['lidar']['state'] == 'HEALTHY'
    rep, rejects = parse_array(_array(5.0, lidar_topic='/rar_fault/scan'), 't11a', SENSOR_TOPICS)
    assert rejects == 1 and 'lidar' not in rep.statuses
    rep, _ = parse_array(_array(5.0, prefix='other'), 't11a', SENSOR_TOPICS)
    assert rep is None


def test_reception_time_conversion():
    from rar_sim_bringup.safety_supervisor_node import reception_monotonic
    assert reception_monotonic(None, 100.0, 5_000_000_000) == 100.0
    assert reception_monotonic(4_200_000_000, 100.0, 5_000_000_000) == pytest.approx(99.2)   # waited 0.8 s
    assert reception_monotonic(5_100_000_000, 100.0, 5_000_000_000) == 100.0                # clock skew: not later


def test_only_shadow_mode_is_accepted(ros):
    with pytest.raises(RuntimeError):
        SafetySupervisorNode(parameter_overrides=[Parameter('mode', value='enforce')])


def test_supervisor_publishes_only_its_diagnostics(ros):
    sup = SafetySupervisorNode()
    try:
        pubs = {n for n, _ in sup.get_publisher_names_and_types_by_node(sup.get_name(), sup.get_namespace())}
        assert pubs <= {'/rar_supervisor/diagnostics', '/rosout', '/parameter_events'}, pubs
    finally:
        sup.destroy_node()


def test_supervisor_sources_do_not_touch_velocity_routing():
    for f in ('safety_supervisor.py', 'safety_supervisor_node.py'):
        text = (PKG / f).read_text()
        assert 'cmd_vel' not in text and 'Twist' not in text and 'geometry_msgs' not in text, f


# ---- Task 11B.2: CLOCK_REALTIME steps (systemd-timesyncd on this WSL2 host: about +2.9 s every 32 s) ---------------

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


class _Out:
    def __init__(self):
        self.d = []

    def publish(self, arr):
        self.d.append({x.key: x.value for x in arr.status[0].values})


@pytest.fixture
def stepped(ros, monkeypatch):
    import rar_sim_bringup.safety_supervisor_node as ssn
    import rar_sim_bringup.velocity_limiter_node as vln
    clk = _SteppedClock()
    monkeypatch.setattr(vln, 'time', clk)               # clock_pair() reads this module's time
    monkeypatch.setattr(ssn, 'time', clk, raising=False)
    node = SafetySupervisorNode(parameter_overrides=[
        Parameter('input_topic', value='/t11b2/diagnostics'), Parameter('output_topic', value='/t11b2/supervisor'),
        Parameter('expected_prefix', value='t11a')])
    node.pub = _Out()
    node.sim = 100.0
    yield node, clk
    node.destroy_node()


def _period(node, clk, publish=True, lidar='HEALTHY', delay_ns=1_000_000):
    """One 20 Hz period: the monitor publishes (received 1 ms before the callback), then the steady timer evaluates."""
    clk.t += 0.05
    if publish:
        node.sim += 0.05
        node._on_diag(_array(node.sim, lidar=lidar), {'received_timestamp': clk.time_ns() - delay_ns})
    node._tick()
    return node.pub.d[-1]


def _to_normal(node, clk):
    for _ in range(100):
        if _period(node, clk)['state'] == 'NORMAL':
            return
    raise AssertionError('never NORMAL')


def _stall_with_queued_reports(node, clk, step_s, monitor_dies=True):
    """The supervisor process stalls 1.5 s (no callback, no timer). The monitor publishes 6 reports in the first 0.3 s
    (DDS reception stamps taken then), then dies if `monitor_dies`; CLOCK_REALTIME steps by `step_s` during the stall.
    On resume the queued reports are delivered in order, then the timer runs once."""
    queued = []
    for _ in range(6):
        clk.t += 0.05
        node.sim += 0.05
        queued.append((_array(node.sim), clk.time_ns()))
    clk.t += 0.1
    clk.step(step_s)
    clk.t += 1.1
    for arr, rx in queued:
        node._on_diag(arr, {'received_timestamp': rx})
    node._tick()
    return node.pub.d[-1]


def test_backward_step_during_stall_cannot_make_queued_reports_fresh(stepped):
    """The Task 11B.2 defect: with the old conversion the queued reports (newest 1.2 s old) were dated 'now' after a
    -2.93 s step, so a fresh NORMAL decision was published on stale evidence with the monitor already dead."""
    node, clk = stepped
    _to_normal(node, clk)
    d = _stall_with_queued_reports(node, clk, -2.93)
    assert d['state'] == 'STOP_REQUIRED' and d['reasons'] == 'DIAGNOSTICS_STALE'
    assert float(d['diag_age_s']) > 1.1
    assert d['realtime_steps'] == '1' and float(d['last_realtime_step_s']) == pytest.approx(-2.93, abs=1e-3)


def test_forward_step_during_stall_keeps_true_ages(stepped):
    node, clk = stepped
    _to_normal(node, clk)
    d = _stall_with_queued_reports(node, clk, 2.93)
    assert d['state'] == 'STOP_REQUIRED' and d['reasons'] == 'DIAGNOSTICS_STALE'
    assert float(d['diag_age_s']) == pytest.approx(1.2, abs=0.01)     # not over-aged by the step either


def test_realtime_steps_in_flight_during_clean_reporting_cause_no_false_stop(stepped):
    node, clk = stepped
    _to_normal(node, clk)
    for step in (2.93, -2.93):
        clk.t += 0.05
        node.sim += 0.05
        rx = clk.time_ns() - 1_000_000
        clk.step(step)                                   # step between DDS reception and the callback
        node._on_diag(_array(node.sim), {'received_timestamp': rx})
        node._tick()
        assert node.pub.d[-1]['state'] == 'NORMAL' and float(node.pub.d[-1]['diag_age_s']) < 0.01
        for _ in range(5):
            assert _period(node, clk)['state'] == 'NORMAL'
    assert node.reception_unknown == 0


def test_monitor_loss_stops_within_the_unchanged_timeout(stepped):
    node, clk = stepped
    _to_normal(node, clk)
    states = [_period(node, clk, publish=False)['state'] for _ in range(14)]
    first_stop = states.index('STOP_REQUIRED')
    assert 0.5 <= (first_stop + 1) * 0.05 <= 0.55 + 1e-9                 # diag_timeout_s 0.5, 20 Hz evaluation
    assert node.pub.d[-1]['reasons'] == 'DIAGNOSTICS_STALE'


def test_unhealthy_report_stops_immediately_and_recovery_gates_hold_after_a_stall(stepped):
    node, clk = stepped
    _to_normal(node, clk)
    assert _period(node, clk, lidar='STALE')['state'] == 'STOP_REQUIRED'    # immediate, next evaluation
    _to_normal(node, clk)
    d = _stall_with_queued_reports(node, clk, -2.93)
    assert d['state'] == 'STOP_REQUIRED'
    t_back = clk.t
    states = []
    while not states or states[-1] != 'NORMAL':                            # the monitor is back: fresh reports
        states.append(_period(node, clk)['state'])
        assert len(states) < 200
    assert 'RECOVERY_PENDING' in states and clk.t - t_back >= 2.0          # recovery_s 2.0 wall s unchanged


def test_inconsistent_reception_stamp_is_never_fresh_evidence(stepped):
    node, clk = stepped
    _to_normal(node, clk)
    for _ in range(12):                                                    # stamps 10 s in the future only
        clk.t += 0.05
        node.sim += 0.05
        node._on_diag(_array(node.sim), {'received_timestamp': clk.time_ns() + 10_000_000_000})
        node._tick()
    assert node.reception_unknown == 12 and node.pub.d[-1]['state'] == 'STOP_REQUIRED'
    assert node.pub.d[-1]['reception_unknown'] == '12'
