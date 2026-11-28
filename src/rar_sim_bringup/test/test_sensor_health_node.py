"""Task 10A: ROS wiring of the sensor-health monitor and the fault injector (rclpy only, no Gazebo).

Runs both nodes in-process on an isolated domain with test topics (wall clock, relaxed thresholds: the exact latency
bounds are tested on the pure core in test_sensor_faults.py). Also checks that neither node publishes anything except
its declared outputs: no velocity command, no live sensor topic.
"""

import math
import os
import pathlib
import random
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

from nav_msgs.msg import Odometry

import pytest

from rar_sim_bringup.sensor_fault_injector import SensorFaultInjector
from rar_sim_bringup.sensor_health_monitor import SensorHealthNode

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from sensor_msgs.msg import Imu, LaserScan

DOMAIN = 229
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


def _scan(node):
    m = LaserScan()
    m.header.stamp, m.header.frame_id = node.get_clock().now().to_msg(), 'base_scan'
    m.angle_min, m.angle_increment = 0.0, 2 * math.pi / 360
    m.angle_max, m.range_min, m.range_max, m.scan_time = m.angle_increment * 359, 0.12, 3.5, 0.2
    m.ranges = [1.0] * 360
    return m


_NOISE = random.Random(3)


def _imu(node, nan=False):
    m = Imu()
    m.header.stamp, m.header.frame_id = node.get_clock().now().to_msg(), 'imu_link'
    m.orientation.w, m.linear_acceleration.z = 1.0, 9.81
    m.angular_velocity.z = _NOISE.gauss(0.0, 2e-4)        # like the Gazebo gyro (sigma 2e-4); constant = FROZEN
    if nan:
        m.linear_acceleration.x = float('nan')
    return m


def _odom(node):
    m = Odometry()
    m.header.stamp, m.header.frame_id, m.child_frame_id = node.get_clock().now().to_msg(), 'odom', 'base_footprint'
    m.pose.pose.orientation.w = 1.0
    return m


def test_monitor_reports_independent_states_and_recovers(ros):
    mon = SensorHealthNode(parameter_overrides=[
        Parameter('lidar_topic', value='/t10/scan'), Parameter('imu_topic', value='/t10/imu'),
        Parameter('odom_topic', value='/t10/odom'), Parameter('diagnostics_topic', value='/t10/diagnostics'),
        Parameter('publish_period_s', value=0.02), Parameter('lidar_stale_after_s', value=0.3),
        Parameter('imu_stale_after_s', value=0.3), Parameter('odom_stale_after_s', value=0.3)])
    src = rclpy.create_node('t10_source')
    pubs = {'lidar': src.create_publisher(LaserScan, '/t10/scan', 10), 'imu': src.create_publisher(Imu, '/t10/imu', 10),
            'odom': src.create_publisher(Odometry, '/t10/odom', 10)}
    seen = {}
    src.create_subscription(DiagnosticArray, '/t10/diagnostics',
                            lambda a: seen.update({s.name.split(': ')[1]: s for s in a.status}), 10)
    mode = {'lidar': True, 'imu_nan': False}

    def publish():
        if mode['lidar']:
            pubs['lidar'].publish(_scan(src))
        pubs['odom'].publish(_odom(src))

    def publish_imu():   # faster than odometry, as on the robot (200 Hz there): the consistency check needs >= 2
        pubs['imu'].publish(_imu(src, nan=mode['imu_nan']))     # IMU samples per odometry interval
    src.create_timer(0.03, publish)
    src.create_timer(0.01, publish_imu)
    ex = SingleThreadedExecutor()
    ex.add_node(mon)
    ex.add_node(src)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.01)

    def states():   # the three Task 10A sensor statuses (the Task 10B consistency status is checked separately)
        return {k: (v.level, {kv.key: kv.value for kv in v.values}['state']) for k, v in seen.items()
                if k in ('lidar', 'imu', 'odom')}

    def consistency():
        return {kv.key: kv.value for kv in seen['yaw_rate_consistency'].values}
    try:
        spin(1.5)
        assert states() == {'lidar': (DiagnosticStatus.OK, 'HEALTHY'), 'imu': (DiagnosticStatus.OK, 'HEALTHY'),
                            'odom': (DiagnosticStatus.OK, 'HEALTHY')}, states()
        assert consistency()['state'] == 'CONSISTENT', consistency()          # both report 0 rad/s
        assert seen['yaw_rate_consistency'].level == DiagnosticStatus.OK
        mode.update(lidar=False, imu_nan=True)                  # lidar dropout + invalid IMU, odometry untouched
        spin(1.0)
        assert states() == {'lidar': (DiagnosticStatus.STALE, 'STALE'), 'imu': (DiagnosticStatus.ERROR, 'INVALID'),
                            'odom': (DiagnosticStatus.OK, 'HEALTHY')}, states()
        reasons = {kv.key: kv.value for kv in seen['imu'].values}['reasons']
        assert 'IMU_ACCEL_NONFINITE' in reasons
        c = consistency()                                       # an INVALID input makes the comparison unavailable
        assert c['state'] == 'UNAVAILABLE' and 'INPUT_IMU_INVALID' in c['reasons'], c
        mode.update(lidar=True, imu_nan=False)
        spin(1.0)
        assert all(v[1] == 'HEALTHY' for v in states().values()), states()
        lidar = {kv.key: kv.value for kv in seen['lidar'].values}
        assert float(lidar['age_s']) < 0.3 and 20 < float(lidar['rate_hz']) < 50
    finally:
        ex.shutdown()
        mon.destroy_node()
        src.destroy_node()


def _published_topics(node, name):
    return {t for t, _ in node.get_publisher_names_and_types_by_node(name, '/')}


def test_nodes_publish_only_their_declared_outputs(ros):
    mon = SensorHealthNode(parameter_overrides=[Parameter('diagnostics_topic', value='/t10/diag2')])
    inj = SensorFaultInjector(parameter_overrides=[Parameter('sensor', value='imu'),
                                                   Parameter('input_topic', value='/t10/imu_in'),
                                                   Parameter('output_topic', value='/rar_fault/t10_imu')])
    probe = rclpy.create_node('t10_probe')
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            mt = _published_topics(probe, 'sensor_health_monitor')
            it = _published_topics(probe, 'sensor_fault_injector')
            if '/t10/diag2' in mt and '/rar_fault/t10_imu' in it:
                break
            time.sleep(0.1)
        allowed = {'/rosout', '/parameter_events'}
        assert mt - allowed == {'/t10/diag2'}, mt
        assert it - allowed == {'/rar_fault/t10_imu'}, it
        all_types = {ty for n in ('sensor_health_monitor', 'sensor_fault_injector')
                     for _, tys in probe.get_publisher_names_and_types_by_node(n, '/') for ty in tys}
        assert not any('Twist' in ty for ty in all_types), all_types
    finally:
        for n in (mon, inj, probe):
            n.destroy_node()


def test_injector_refuses_live_topics(ros):
    for bad in ('/scan', '/imu', '/odom', '/cmd_vel'):
        with pytest.raises(ValueError):
            SensorFaultInjector(parameter_overrides=[Parameter('output_topic', value=bad)])


def test_injector_refuses_remapping_onto_live_topics(ros):
    with pytest.raises(ValueError):
        SensorFaultInjector(parameter_overrides=[Parameter('output_topic', value='/rar_fault/t10_scan')],
                            cli_args=['--ros-args', '-r', '/rar_fault/t10_scan:=/scan'])


def test_monitor_reports_clock_stall_on_simulation_time(ros):
    """use_sim_time with a test-driven /clock: while the clock advances the sensors are HEALTHY; when it freezes
    (pause, lost /clock) they become UNKNOWN (CLOCK_STALLED) with level WARN, never HEALTHY on frozen ages.
    Task 10C: the sim_clock status turns STALLED (level ERROR) within the bound, diagnostics keep being published on
    the steady timer while ROS time is frozen, consistency is UNAVAILABLE (CLOCK_STALLED), the old messages re-sent
    during the freeze are ignored, and recovery happens on the new messages after the resume."""
    from rosgraph_msgs.msg import Clock
    mon = SensorHealthNode(parameter_overrides=[
        Parameter('use_sim_time', value=True), Parameter('lidar_topic', value='/t10c/scan'),
        Parameter('imu_topic', value='/t10c/imu'), Parameter('odom_topic', value='/t10c/odom'),
        Parameter('diagnostics_topic', value='/t10c/diagnostics'), Parameter('publish_period_s', value=0.02),
        Parameter('clock_stall_wall_s', value=0.5), Parameter('lidar_stale_after_s', value=0.3),
        Parameter('imu_stale_after_s', value=0.3), Parameter('odom_stale_after_s', value=0.3)])
    src = rclpy.create_node('t10c_source')
    clock_pub = src.create_publisher(Clock, '/clock', 10)
    pubs = {'lidar': src.create_publisher(LaserScan, '/t10c/scan', 10),
            'imu': src.create_publisher(Imu, '/t10c/imu', 10),
            'odom': src.create_publisher(Odometry, '/t10c/odom', 10)}
    seen, arrays = {}, []

    def on_diag(a):
        seen.update({s.name.split(': ')[1]: s for s in a.status})
        arrays.append((time.monotonic(), a.header.stamp.sec + a.header.stamp.nanosec * 1e-9))
    src.create_subscription(DiagnosticArray, '/t10c/diagnostics', on_diag, 10)
    sim = {'t': 100.0, 'run': True}

    def tick():
        if sim['run']:
            sim['t'] += 0.03
        c = Clock()
        c.clock.sec, c.clock.nanosec = int(sim['t']), int(round((sim['t'] % 1) * 1e9)) % 1_000_000_000
        clock_pub.publish(c)
        for name, make in (('lidar', _scan), ('imu', _imu), ('odom', _odom)):
            m = make(src)
            m.header.stamp = c.clock
            pubs[name].publish(m)
    src.create_timer(0.03, tick)
    ex = SingleThreadedExecutor()
    ex.add_node(mon)
    ex.add_node(src)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.01)

    def kv(name):
        return {x.key: x.value for x in seen[name].values}
    try:
        spin(2.0)
        assert all(kv(n)['state'] == 'HEALTHY' and kv(n)['clock_stalled'] == 'false' for n in ('lidar', 'imu', 'odom'))
        assert set(seen) == {'sim_clock', 'lidar', 'imu', 'odom', 'yaw_rate_consistency'}
        assert kv('sim_clock')['state'] == 'RUNNING' and seen['sim_clock'].level == DiagnosticStatus.OK
        sim['run'] = False                                     # clock frozen, the old messages are still re-sent
        w_freeze, n_arrays = time.monotonic(), len(arrays)
        w_detect = None
        while time.monotonic() - w_freeze < 1.5:
            ex.spin_once(timeout_sec=0.005)
            if w_detect is None and 'sim_clock' in seen and kv('sim_clock')['state'] == 'STALLED':
                w_detect = time.monotonic()
        # bound 0.5 s (clock_stall_wall_s) plus at most one 0.02 s period and one 0.03 s clock step; generous upper
        # margin for the test executor
        assert w_detect is not None and 0.45 <= w_detect - w_freeze <= 1.0, w_detect and w_detect - w_freeze
        assert seen['sim_clock'].level == DiagnosticStatus.ERROR and kv('sim_clock')['reasons'] == 'CLOCK_STALLED'
        frozen = [a for a in arrays[n_arrays:] if a[0] - w_freeze > 0.2]
        assert len(frozen) >= 20 and len({a[1] for a in frozen}) == 1   # published on, with a frozen header stamp
        for n in ('lidar', 'imu', 'odom'):
            d = kv(n)
            assert d['state'] == 'UNKNOWN' and d['reasons'] == 'CLOCK_STALLED' and d['clock_stalled'] == 'true', d
            assert seen[n].level == DiagnosticStatus.WARN and int(d['ignored_after_stall']) > 0
        c = kv('yaw_rate_consistency')                             # time basis not trustworthy while stalled
        assert c['state'] == 'UNAVAILABLE' and c['reasons'].startswith('CLOCK_STALLED'), c
        sim['run'] = True
        spin(1.0)
        assert all(kv(n)['state'] == 'HEALTHY' for n in ('lidar', 'imu', 'odom'))
        assert kv('sim_clock')['state'] == 'RUNNING' and kv('sim_clock')['stall_count'] == '1'
    finally:
        ex.shutdown()
        mon.destroy_node()
        src.destroy_node()


def test_sources_do_not_touch_velocity_routing():
    """Static guard: the Task 10A modules never reference a velocity topic or message."""
    for f in ('sensor_health.py', 'sensor_health_monitor.py', 'sensor_faults.py', 'sensor_fault_injector.py',
              'sensor_consistency.py'):
        text = (PKG / f).read_text()
        assert 'cmd_vel' not in text and 'Twist' not in text and 'geometry_msgs' not in text, f
