"""Task 10A: sensor-health core (state machine, timestamps, clock discontinuities) and validators.

No Gazebo, no node."""

import math

from nav_msgs.msg import Odometry

import pytest

from rar_sim_bringup import sensor_health as sh

from sensor_msgs.msg import Imu, LaserScan

NAN, INF = float('nan'), float('inf')


def mon(stale=0.5, k=2, grace=10.0, t0=1.0):
    m = sh.SensorMonitor(sh.SensorConfig('lidar', stale, startup_grace_s=grace, min_consecutive_valid=k))
    m.rebaseline(t0)
    return m


# ---- state machine ---------------------------------------------------------------------------------------------------

def test_no_clock_and_initial_unknown():
    ms = sh.MonitorSet(sh.default_configs())
    sts, _ = ms.evaluate(0.0)                       # use_sim_time before the first /clock message
    assert {s.state for s in sts} == {sh.UNKNOWN} and all(s.reasons == [sh.R_NO_CLOCK] for s in sts)
    sts, _ = ms.evaluate(2.0)
    assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_AWAITING_FIRST] for s in sts)
    assert all(s.age_s is None for s in sts)


def test_startup_grace_then_stale_without_data():
    m = mon(grace=10.0, t0=1.0)
    assert m.evaluate(11.0).state == sh.UNKNOWN              # exactly at the end of the grace: still UNKNOWN
    st = m.evaluate(11.0 + 1e-6)
    assert st.state == sh.STALE and st.reasons == [sh.R_NO_DATA]


def test_healthy_needs_consecutive_valid_messages():
    m = mon(k=2)
    m.observe(2.0, 2.0)
    assert m.evaluate(2.0).state == sh.UNKNOWN and m.evaluate(2.0).reasons == [sh.R_INSUFFICIENT_VALID]
    m.observe(2.2, 2.2)
    st = m.evaluate(2.2)
    assert st.state == sh.HEALTHY and st.reasons == [sh.R_OK] and st.consecutive_valid == 2


def test_exact_freshness_boundary():
    m = mon(stale=0.5)
    m.observe(1.5, 1.5)
    m.observe(2.0, 2.0)
    st = m.evaluate(2.5)                                       # age exactly 0.5 s: not yet stale
    assert st.state == sh.HEALTHY and st.age_s == pytest.approx(0.5, abs=0)
    st = m.evaluate(2.5 + 1e-9)
    assert st.state == sh.STALE and st.reasons == [sh.R_TIMEOUT]
    assert st.age_s == pytest.approx(0.5, abs=1e-8)


def test_dropout_detection_latency_and_age_reporting():
    """5 Hz stream, last message at t=3.0, evaluation every 10 ms: STALE at the first tick with age > 0.5 s."""
    m = mon(stale=0.5)
    for k in range(11):
        m.observe(1.0 + 0.2 * k, 1.0 + 0.2 * k)
    last = 1.0 + 0.2 * 10
    t_stale = None
    for i in range(1, 200):
        t = 3.0 + 0.01 * i
        st = m.evaluate(t)
        if st.state == sh.STALE:
            t_stale, age = t, st.age_s
            break
    assert t_stale is not None
    assert 0.5 < t_stale - last <= 0.5 + 0.01 + 1e-9          # detection latency bounded by threshold + one tick
    assert age == pytest.approx(t_stale - last)


def test_invalid_then_recovery_requires_k_valid():
    m = mon(k=2)
    m.observe(2.0, 2.0)
    m.observe(2.1, 2.1)
    assert m.evaluate(2.1).state == sh.HEALTHY
    m.observe(2.2, 2.2, ['IMU_ACCEL_NONFINITE'])
    st = m.evaluate(2.2)
    assert st.state == sh.INVALID and st.reasons == ['IMU_ACCEL_NONFINITE'] and st.invalid == 1
    m.observe(2.3, 2.3)
    assert m.evaluate(2.3).state == sh.UNKNOWN                 # one valid message is not enough to recover
    m.observe(2.4, 2.4)
    assert m.evaluate(2.4).state == sh.HEALTHY
    assert [(tr.old, tr.new) for tr in m.transitions] == [
        (sh.UNKNOWN, sh.HEALTHY), (sh.HEALTHY, sh.INVALID), (sh.INVALID, sh.UNKNOWN), (sh.UNKNOWN, sh.HEALTHY)]


def test_recovery_after_gap_needs_fresh_consecutive_messages():
    m = mon(stale=0.5, k=2)
    for t in (2.0, 2.2, 2.4):
        m.observe(t, t)
    assert m.evaluate(2.4).state == sh.HEALTHY
    assert m.evaluate(3.0).state == sh.STALE
    m.observe(3.1, 3.1)                                        # first message after a 0.7 s gap
    st = m.evaluate(3.1)
    assert st.state == sh.UNKNOWN and st.consecutive_valid == 1
    m.observe(3.3, 3.3)
    assert m.evaluate(3.3).state == sh.HEALTHY


def test_stale_has_priority_over_invalid_and_recovers():
    m = mon(stale=0.5)
    m.observe(2.0, 2.0, ['SCAN_EMPTY'])
    assert m.evaluate(2.4).state == sh.INVALID
    assert m.evaluate(2.6).state == sh.STALE                   # an old invalid message becomes a timeout
    m.observe(3.0, 3.0)
    m.observe(3.2, 3.2)
    assert m.evaluate(3.2).state == sh.HEALTHY


def test_out_of_order_stamp_is_invalid_then_recovers():
    m = mon(k=2)
    for t in (2.0, 2.2):
        m.observe(t, t)
    m.observe(2.4, 2.1)                                        # older stamp than an accepted message
    st = m.evaluate(2.4)
    assert st.state == sh.INVALID and sh.P_STAMP_BACKWARD in st.reasons
    m.observe(2.6, 2.6)
    m.observe(2.8, 2.8)
    assert m.evaluate(2.8).state == sh.HEALTHY


def test_abnormal_stamps_future_zero_and_lag():
    m = mon(stale=0.5)
    m.observe(2.0, 2.0 + 0.1 + 1e-6)                           # leads arrival by more than the 0.1 s tolerance
    assert sh.P_STAMP_FUTURE in m.evaluate(2.0).reasons
    m.observe(2.1, 0.0)                                        # zero stamp long after start
    assert sh.P_STAMP_ZERO in m.evaluate(2.1).reasons
    m.observe(2.2, 2.2 - 0.5 - 1e-6)                           # lag beyond max_stamp_lag (= stale_after)
    assert sh.P_STAMP_LAG in m.evaluate(2.2).reasons
    m2 = mon(stale=0.5, t0=0.003)
    m2.observe(0.003, 0.0)                                     # zero stamp right at simulation start is accepted
    assert m2.last_problems == []


def test_clock_jump_backward_resets_all_sensors():
    ms = sh.MonitorSet(sh.default_configs())
    for t in (100.0, 100.01, 100.02):
        for s in ('lidar', 'imu', 'odom'):
            ms.observe(s, t, t)
    sts, _ = ms.evaluate(100.02)
    assert all(s.state == sh.HEALTHY for s in sts)
    sts, _ = ms.evaluate(5.0)                                  # world reset: simulation time went back
    assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_CLOCK_BACK] and s.received == 0 for s in sts)
    t = 5.0
    while t < 15.0:                                            # evaluated every 0.5 s (a 10 s step would itself be a
        t = round(t + 0.5, 6)                                  # forward clock jump by design)
        sts, _ = ms.evaluate(t)
        assert all(s.state == sh.UNKNOWN for s in sts)
    sts, _ = ms.evaluate(15.0 + 1e-6)                          # grace (10 s) over without data
    assert all(s.state == sh.STALE and s.reasons == [sh.R_NO_DATA] for s in sts)
    assert ms.clock_events == [(5.0, sh.R_CLOCK_BACK)]


def test_clock_jump_forward_requires_fresh_evidence():
    ms = sh.MonitorSet(sh.default_configs(), jump_forward_s=5.0)
    for t in (10.0, 10.01):
        for s in ('lidar', 'imu', 'odom'):
            ms.observe(s, t, t)
    assert all(s.state == sh.HEALTHY for s in ms.evaluate(10.01)[0])
    sts, _ = ms.evaluate(20.0)                                 # 10 s jump in one step
    assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_CLOCK_FWD] for s in sts)
    ms.observe('imu', 20.01, 20.01)
    assert ms.evaluate(20.01)[0][1].state == sh.UNKNOWN        # one new message: not yet recovered
    ms.observe('imu', 20.02, 20.02)
    sts, _ = ms.evaluate(20.02)
    assert sts[1].state == sh.HEALTHY and sts[0].state == sh.UNKNOWN and sts[2].state == sh.UNKNOWN


def test_paused_clock_freezes_ages_and_reports_stall():
    ms = sh.MonitorSet(sh.default_configs(), clock_stall_wall_s=2.0)
    for t in (10.0, 10.005):
        for s in ('lidar', 'imu', 'odom'):
            ms.observe(s, t, t)
    for wall in (0.0, 1.0, 1.9):                               # simulation paused at t=10.005, wall time running
        sts, stalled = ms.evaluate(10.005, wall_now=wall)
        assert all(s.state == sh.HEALTHY for s in sts) and not stalled
    sts, stalled = ms.evaluate(10.005, wall_now=2.5)
    assert stalled                                             # paused data is not called STALE, and not HEALTHY either
    assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_CLOCK_STALLED] and s.age_s == 0.0 for s in sts)
    sts, stalled = ms.evaluate(10.006, wall_now=2.6)
    # Task 10C: the clock runs again, but HEALTHY needs messages newer than the stall (Task 10A reported HEALTHY here
    # on the frozen pre-stall samples)
    assert not stalled and all(s.state == sh.UNKNOWN and s.reasons == [sh.R_AWAITING_FRESH] for s in sts)
    for t in (10.007, 10.008):
        for s in ('lidar', 'imu', 'odom'):
            ms.observe(s, t, t)
    assert all(s.state == sh.HEALTHY for s in ms.evaluate(10.008, wall_now=2.7)[0])


def test_arrivals_at_the_current_clock_value_do_not_look_like_a_stall():
    """Regression: messages stamped and arriving at exactly the clock value seen by the next evaluation, while
    the clock keeps advancing by one step between evaluations, must never be reported as a clock stall."""
    ms = sh.MonitorSet(sh.default_configs(), clock_stall_wall_s=0.5)
    t, wall = 100.0, 0.0
    for _ in range(100):                                       # 3 s of wall time, clock +0.03 s per 0.03 s
        t, wall = round(t + 0.03, 6), round(wall + 0.03, 6)
        for s in ('lidar', 'imu', 'odom'):
            ms.observe(s, t, t)
        sts, stalled = ms.evaluate(t, wall_now=wall)
        assert not stalled
    assert all(s.state == sh.HEALTHY for s in sts)


def test_clock_stall_keeps_worse_states():
    ms = sh.MonitorSet(sh.default_configs(), clock_stall_wall_s=2.0)
    for t in (10.0, 10.005):
        ms.observe('imu', t, t)
        ms.observe('odom', t, t)
    ms.observe('lidar', 10.005, 10.005, ['SCAN_EMPTY'])
    ms.evaluate(10.005, wall_now=0.0)
    ms.evaluate(10.005, wall_now=2.9)          # Task 10C: a stall needs two consecutive non-advancing evaluations
    sts, stalled = ms.evaluate(10.005, wall_now=3.0)
    st = {s.sensor: s for s in sts}
    assert stalled and st['lidar'].state == sh.INVALID and st['imu'].reasons == [sh.R_CLOCK_STALLED]


def test_sensors_are_independent():
    ms = sh.MonitorSet(sh.default_configs())
    t = 1.0
    while t < 3.0:                                             # lidar stops at t = 2.0, others continue
        for s in ('imu', 'odom') + (('lidar',) if t < 2.0 else ()):
            ms.observe(s, t, t)
        t = round(t + 0.005, 6)
    sts = {s.sensor: s for s in ms.evaluate(3.0)[0]}
    assert sts['lidar'].state == sh.STALE and sts['imu'].state == sh.HEALTHY and sts['odom'].state == sh.HEALTHY


def test_config_validation():
    with pytest.raises(ValueError):
        sh.SensorConfig('x', 0.0)
    with pytest.raises(ValueError):
        sh.SensorConfig('x', float('inf'))
    with pytest.raises(ValueError):
        sh.SensorConfig('x', 0.1, min_consecutive_valid=0)
    assert sh.SensorConfig('x', 0.2).max_stamp_lag_s == 0.2


def test_default_thresholds_cover_measured_rates():
    """Thresholds are several nominal periods (docs/SIMULATION_BASELINE.md rates) and above the observed max gaps."""
    for name, rate in sh.NOMINAL_RATE_HZ.items():
        assert sh.DEFAULT_STALE_AFTER[name] >= 2.5 / rate - 1e-9
    assert sh.DEFAULT_STALE_AFTER['lidar'] > 2 * 0.201 and sh.DEFAULT_STALE_AFTER['imu'] > 2 * 0.006


# ---- validators -------------------------------------------------------------------------------------------------

def scan(n=360, value=1.0):
    m = LaserScan()
    m.header.frame_id = 'base_scan'
    m.angle_min, m.angle_increment = 0.0, 2 * math.pi / n
    m.angle_max = m.angle_increment * (n - 1)
    m.range_min, m.range_max, m.scan_time = 0.12, 3.5, 0.2
    m.ranges = [value] * n
    return m


def test_scan_valid_including_infinity_conventions():
    m = scan()
    m.ranges = [1.0] * 300 + [INF] * 50 + [-INF] * 10           # REP 117: +inf no return, -inf too close
    p, notes = sh.validate_scan(m)
    assert p == [] and 'SCAN_INF=60' in notes
    assert sh.validate_scan(scan(value=INF))[0] == []           # open space: every beam +inf is valid


def test_scan_nan_policy():
    m = scan()
    m.ranges = [NAN] * 144 + [1.0] * 216                         # 40 % NaN: below the 50 % limit
    assert sh.validate_scan(m)[0] == []
    m.ranges = [NAN] * 360
    assert set(sh.validate_scan(m)[0]) == {'SCAN_TOO_MANY_NAN', 'SCAN_NO_USABLE_RANGES'}
    m.ranges = [9.0] * 360                                       # all finite but beyond range_max
    assert sh.validate_scan(m)[0] == ['SCAN_NO_USABLE_RANGES']


def test_scan_structure_checks():
    m = scan()
    m.ranges = m.ranges[:300]
    assert 'SCAN_COUNT_MISMATCH' in sh.validate_scan(m)[0]
    m = scan()
    m.angle_increment = -m.angle_increment
    assert 'SCAN_ANGLES_INCONSISTENT' in sh.validate_scan(m)[0]
    m = scan()
    m.range_max = 0.1
    assert 'SCAN_RANGE_LIMITS' in sh.validate_scan(m)[0]
    m = scan()
    m.ranges = []
    assert 'SCAN_EMPTY' in sh.validate_scan(m)[0]
    m = scan()
    m.scan_time = NAN
    assert sh.validate_scan(m)[0] == ['SCAN_META_NONFINITE']
    m = scan()
    m.header.frame_id = ''
    assert 'FRAME_ID_EMPTY' in sh.validate_scan(m)[0]
    m = scan()
    m.intensities = [1.0] * 10
    assert 'SCAN_INTENSITY_COUNT' in sh.validate_scan(m)[0]


def imu():
    m = Imu()
    m.header.frame_id = 'imu_link'
    m.orientation.w = 1.0
    m.linear_acceleration.z = 9.81
    return m


def test_imu_checks():
    assert sh.validate_imu(imu()) == ([], [])
    m = imu()
    m.linear_acceleration.x = NAN
    assert sh.validate_imu(m)[0] == ['IMU_ACCEL_NONFINITE']
    m = imu()
    m.angular_velocity.z = 40.0
    assert sh.validate_imu(m)[0] == ['IMU_GYRO_OUT_OF_RANGE']
    m = imu()
    m.orientation.w = 0.5
    assert sh.validate_imu(m)[0] == ['IMU_ORIENTATION_NOT_UNIT']
    m = imu()
    m.orientation.w = 0.0                                       # REP 145: orientation not provided
    m.orientation_covariance[0] = -1.0
    p, notes = sh.validate_imu(m)
    assert p == [] and 'IMU_ORIENTATION_NOT_PROVIDED' in notes
    m = imu()
    m.angular_velocity_covariance[4] = INF
    assert sh.validate_imu(m)[0] == ['IMU_COVARIANCE_NONFINITE']


def odom():
    m = Odometry()
    m.header.frame_id, m.child_frame_id = 'odom', 'base_footprint'
    m.pose.pose.orientation.w = 1.0
    return m


def test_odom_checks():
    p, notes = sh.validate_odom(odom())
    assert p == [] and notes == ['ODOM_COVARIANCE_ALL_ZERO']    # known DiffDrive property: a note, not a fault
    m = odom()
    m.pose.pose.position.x = NAN
    assert sh.validate_odom(m)[0] == ['ODOM_POSITION_NONFINITE']
    m = odom()
    m.twist.twist.angular.z = INF
    assert sh.validate_odom(m)[0] == ['ODOM_TWIST_NONFINITE']
    m = odom()
    m.twist.twist.linear.x = 6.0
    assert sh.validate_odom(m)[0] == ['ODOM_TWIST_OUT_OF_RANGE']
    m = odom()
    m.child_frame_id = ''
    assert sh.validate_odom(m)[0] == ['ODOM_CHILD_FRAME_EMPTY']
    m = odom()
    m.pose.pose.orientation.w = 2.0
    assert sh.validate_odom(m)[0] == ['ODOM_ORIENTATION_NOT_UNIT']
