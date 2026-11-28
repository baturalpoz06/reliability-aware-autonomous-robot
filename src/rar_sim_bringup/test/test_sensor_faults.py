"""Task 10A: deterministic fault schedules and offline replay through the health monitor (no Gazebo, no node).

Latency bounds use the stream period P, the freshness threshold S, the evaluation period E and k = 2 consecutive
valid messages for recovery:
  dropout  -> STALE    within (S, S + E] of the last delivered message
  corrupt  -> INVALID  within P + E of the window start (first corrupted message, next evaluation)
  recovery -> HEALTHY  within k*P + E of the window end
"""

import math

from nav_msgs.msg import Odometry

import pytest

from rar_sim_bringup import sensor_faults as sf
from rar_sim_bringup import sensor_health as sh

from sensor_msgs.msg import Imu, LaserScan

E = 0.01
RATES = {'lidar': 5.0, 'imu': 200.0, 'odom': 27.78}


def stamp(m, t):
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 1_000_000_000
    return m


def make_scan(t):
    m = LaserScan()
    m.header.frame_id = 'base_scan'
    m.angle_min, m.angle_increment = 0.0, 2 * math.pi / 360
    m.angle_max, m.range_min, m.range_max, m.scan_time = m.angle_increment * 359, 0.12, 3.5, 0.2
    m.ranges = [1.0] * 340 + [float('inf')] * 20
    return stamp(m, t)


def make_imu(t):
    m = Imu()
    m.header.frame_id, m.orientation.w, m.linear_acceleration.z = 'imu_link', 1.0, 9.81
    return stamp(m, t)


def make_odom(t):
    m = Odometry()
    m.header.frame_id, m.child_frame_id, m.pose.pose.orientation.w = 'odom', 'base_footprint', 1.0
    return stamp(m, t)


MAKE = {'lidar': make_scan, 'imu': make_imu, 'odom': make_odom}


def cfg(sensor):
    return sh.SensorConfig(sensor, sh.DEFAULT_STALE_AFTER[sensor], min_consecutive_valid=2)


def run(sensor, windows, duration=8.0, seed=0, latency=0.0):
    return sf.replay(sensor, MAKE[sensor], RATES[sensor], duration, sf.FaultSchedule(windows, seed), cfg(sensor),
                     eval_period_s=E, t0=1.0, latency_s=latency)


def assert_sequence(states, fault_state, period):
    """HEALTHY -> fault -> [UNKNOWN] -> HEALTHY. The intermediate UNKNOWN (one fresh valid message seen, k = 2 needed)
    must appear when the period exceeds the evaluation period E (the two recovery messages cannot share one tick).
    For P <= E (IMU, 5 ms vs 10 ms) both may arrive within one tick, so it is optional there."""
    assert states[:2] == [sh.HEALTHY, fault_state] and states[-1] == sh.HEALTHY, states
    middle = states[2:-1]
    assert middle == [sh.UNKNOWN] if period > E else middle in ([], [sh.UNKNOWN]), states


def last_delivered_before(events, t):
    return max(tm for tm, a in events if a != 'drop' and tm < t)


# ---- schedule ------------------------------------------------------------------------------------------------------

def test_schedule_parsing_and_validation():
    s = sf.FaultSchedule.from_json('[{"kind": "drop", "start_s": 20, "end_s": 23}]', seed=3)
    assert s.decide(19.999)[0] == 'pass' and s.decide(20.0)[0] == 'drop' and s.decide(23.0)[0] == 'pass'
    assert sf.FaultSchedule.from_json('').windows == []
    with pytest.raises(ValueError):
        sf.FaultWindow('explode', 1, 2)
    with pytest.raises(ValueError):
        sf.FaultWindow('drop', 2, 1)
    with pytest.raises(ValueError):
        sf.FaultWindow('drop_random', 1, 2, probability=1.5)


def test_fault_topic_isolation_is_enforced():
    assert sf.check_fault_topic('/rar_fault/scan') == '/rar_fault/scan'
    for bad in ('/scan', '/imu', '/odom', '/cmd_vel', 'rar_fault/scan', '/rar_fault/', '/rar_faultscan'):
        with pytest.raises(ValueError):
            sf.check_fault_topic(bad)


def test_random_dropout_is_reproducible_with_a_seed():
    w = [sf.FaultWindow('drop_random', 2.0, 6.0, probability=0.3)]
    _, ev1 = run('imu', w, seed=7)
    _, ev2 = run('imu', w, seed=7)
    _, ev3 = run('imu', w, seed=8)
    assert ev1 == ev2 and ev1 != ev3
    dropped = sum(1 for _, a in ev1 if a == 'drop')
    assert 0.2 * 800 < dropped < 0.4 * 800                      # 4 s at 200 Hz, p = 0.3


def test_corrupt_and_shift_do_not_modify_the_original():
    m = make_imu(5.0)
    c = sf.corrupt(m, 'imu')
    assert math.isnan(c.linear_acceleration.x) and m.linear_acceleration.x == 0.0
    s = sf.shift_stamp(m, -1.5)
    assert sf.stamp_seconds(s.header.stamp) == pytest.approx(3.5) and sf.stamp_seconds(m.header.stamp) == 5.0
    assert sf.stamp_seconds(sf.shift_stamp(m, -10).header.stamp) == 0.0


# ---- replay: detection and recovery per sensor -----------------------------------------------------------------

@pytest.mark.parametrize('sensor', ['lidar', 'imu', 'odom'])
def test_dropout_detected_and_recovered(sensor):
    """Includes the fix found by this test: after a gap longer than the threshold, recovery needs k fresh messages."""
    S, P = sh.DEFAULT_STALE_AFTER[sensor], 1.0 / RATES[sensor]
    start, end = 3.03, 5.03
    m, ev = run(sensor, [sf.FaultWindow('drop', start, end)])
    t_last = last_delivered_before(ev, start)
    stale = sf.first_transition(m, sh.STALE, start)
    assert stale is not None and stale.reasons == [sh.R_TIMEOUT]
    assert S < stale.t - t_last <= S + E + 1e-9
    healthy = sf.first_transition(m, sh.HEALTHY, end)
    assert healthy is not None and 0 < healthy.t - end <= 2 * P + E + 1e-9
    assert_sequence([tr.new for tr in m.transitions], sh.STALE, P)
    assert m.state == sh.HEALTHY and m.invalid == 0


@pytest.mark.parametrize('sensor,problem', [('lidar', 'SCAN_TOO_MANY_NAN'), ('imu', 'IMU_ACCEL_NONFINITE'),
                                            ('odom', 'ODOM_POSITION_NONFINITE')])
def test_corruption_detected_and_recovered(sensor, problem):
    P = 1.0 / RATES[sensor]
    start, end = 3.03, 4.03
    m, ev = run(sensor, [sf.FaultWindow('corrupt', start, end)])
    inv = sf.first_transition(m, sh.INVALID, start)
    assert inv is not None and problem in inv.reasons
    assert 0 <= inv.t - start <= P + E + 1e-9
    healthy = sf.first_transition(m, sh.HEALTHY, end)
    assert healthy is not None and 0 < healthy.t - end <= 2 * P + E + 1e-9
    assert_sequence([tr.new for tr in m.transitions], sh.INVALID, P)
    assert m.invalid == sum(1 for _, a in ev if a == 'corrupt')


def test_stamp_faults_old_and_future_stamps():
    m, _ = run('odom', [sf.FaultWindow('stamp_offset', 3.0, 3.5, offset_s=-1.0)])
    assert sh.P_STAMP_LAG in sf.first_transition(m, sh.INVALID, 3.0).reasons
    m, _ = run('odom', [sf.FaultWindow('stamp_offset', 3.0, 3.5, offset_s=+1.0)])
    assert sh.P_STAMP_FUTURE in sf.first_transition(m, sh.INVALID, 3.0).reasons
    assert m.state == sh.HEALTHY                               # recovered after the window


def test_short_gaps_below_threshold_never_raise_stale():
    """Intermittent single-message loss at 200 Hz (p = 0.3) keeps gaps far below 50 ms: no false STALE."""
    m, ev = run('imu', [sf.FaultWindow('drop_random', 2.0, 6.0, probability=0.3)], seed=7)
    kept = [t for t, a in ev if a != 'drop']
    max_gap = max(b - a for a, b in zip(kept, kept[1:]))
    assert max_gap < sh.DEFAULT_STALE_AFTER['imu']
    assert all(tr.new != sh.STALE for tr in m.transitions)


def test_transport_latency_shifts_ages_but_not_state():
    m, _ = run('lidar', [], latency=0.03)
    assert m.state == sh.HEALTHY and m.last_latency == pytest.approx(0.03)


# ---- Task 10B semantic fault kinds ---------------------------------------------------------------------------------

def test_bias_fault_shifts_only_the_yaw_rate():
    ap = sf.FaultApplier('imu')
    w = sf.FaultWindow('bias', 1.0, 2.0, value=0.1)
    out = ap.apply('bias', w, make_imu(1.5))
    assert out.angular_velocity.z == pytest.approx(0.1) and out.linear_acceleration.z == 9.81
    assert sh.validate_imu(out) == ([], [])                    # a bias is structurally valid: Task 10A stays HEALTHY
    o = sf.FaultApplier('odom').apply('bias', w, make_odom(1.5))
    assert o.twist.twist.angular.z == pytest.approx(0.1)
    with pytest.raises(ValueError):
        sf.FaultApplier('lidar').apply('bias', w, make_scan(1.5))


def test_stuck_fault_freezes_data_but_keeps_fresh_stamps():
    ap = sf.FaultApplier('imu')
    w = sf.FaultWindow('stuck', 1.0, 2.0)
    first = make_imu(1.0)
    first.angular_velocity.z = 0.123
    a = ap.apply('stuck', w, first)
    later = make_imu(1.5)
    later.angular_velocity.z = 0.9
    b = ap.apply('stuck', w, later)
    assert b.angular_velocity.z == 0.123 and sf.stamp_seconds(b.header.stamp) == pytest.approx(1.5)
    assert sf.stamp_seconds(a.header.stamp) == pytest.approx(1.0)
    s = sf.FaultSchedule.from_json('[{"kind": "bias", "start_s": 1, "end_s": 2, "value": 0.2}, '
                                   '{"kind": "stuck", "start_s": 3, "end_s": 4}]')
    assert s.decide(1.5)[0] == 'bias' and s.decide(3.5)[0] == 'stuck' and s.decide(2.5)[0] == 'pass'
