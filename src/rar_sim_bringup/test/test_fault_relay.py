"""Task 11B.1 Session A relay (fault_relay.py): QoS derivation and the real relay processes (rclpy only, no Gazebo).

Regression for a04: both relays copied the discovered source QoS (Jazzy reports history UNKNOWN, depth 0) and
create_publisher raised "Unknown QoS history policy"; /rar_fault/* never carried data.
"""

import json
import os
import signal
import subprocess
import sys
import time

from nav_msgs.msg import Odometry

import pytest

from rar_sim_bringup import fault_relay as fr

import rclpy
from rclpy.duration import Duration, Infinite
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, LivelinessPolicy, qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy)

from sensor_msgs.msg import Imu

DOMAIN = 230
# Publisher QoS of the source topics: ros_gz_bridge Jazzy defaults (KEEP_LAST 10, RELIABLE, VOLATILE).
BRIDGE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def _discovered(**kw):
    """A profile as Jazzy discovery reports it for the bridge (history UNKNOWN, depth 0, durations Infinite)."""
    q = dict(history=HistoryPolicy.UNKNOWN, depth=0, reliability=ReliabilityPolicy.RELIABLE,
             durability=DurabilityPolicy.VOLATILE, liveliness=LivelinessPolicy.AUTOMATIC, deadline=Infinite,
             lifespan=Infinite, liveliness_lease_duration=Infinite)
    q.update(kw)
    return QoSProfile(**q)


def test_relay_qos_replaces_undiscoverable_history_and_keeps_semantics():
    qos, rec = fr.relay_qos([_discovered()])
    assert (qos.history, qos.depth) == (HistoryPolicy.KEEP_LAST, fr.RELAY_DEPTH) == (HistoryPolicy.KEEP_LAST, 10)
    assert (qos.reliability, qos.durability) == (ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE)
    assert rec['discovered'][0]['history'] == 'UNKNOWN' and rec['used']['depth'] == 10
    qos, _ = fr.relay_qos([_discovered(reliability=ReliabilityPolicy.BEST_EFFORT,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL)] * 2)
    assert (qos.reliability, qos.durability) == (ReliabilityPolicy.BEST_EFFORT, DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.parametrize('profiles', [
    [],
    [_discovered(reliability=ReliabilityPolicy.UNKNOWN)],
    [_discovered(reliability=ReliabilityPolicy.SYSTEM_DEFAULT)],
    [_discovered(reliability=ReliabilityPolicy.BEST_AVAILABLE)],
    [_discovered(durability=DurabilityPolicy.UNKNOWN)],
    [_discovered(durability=DurabilityPolicy.BEST_AVAILABLE)],
    [_discovered(), _discovered(reliability=ReliabilityPolicy.BEST_EFFORT)],
    [_discovered(), _discovered(durability=DurabilityPolicy.TRANSIENT_LOCAL)],
    [_discovered(history=HistoryPolicy.KEEP_ALL)],
    [_discovered(history=HistoryPolicy.SYSTEM_DEFAULT)],
    [_discovered(deadline=Duration(seconds=0.1))],
    [_discovered(lifespan=Duration(seconds=1.0))],
    [_discovered(liveliness=LivelinessPolicy.MANUAL_BY_TOPIC)],
], ids=['none', 'rel_unknown', 'rel_default', 'rel_best_available', 'dur_unknown', 'dur_best_available',
        'mixed_rel', 'mixed_dur', 'keep_all', 'hist_default', 'deadline', 'lifespan', 'liveliness'])
def test_relay_qos_refuses_unsupported_or_inconsistent_sources(profiles):
    with pytest.raises(fr.RelayQosError):
        fr.relay_qos(profiles)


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


def _spin(nodes, seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for n in nodes:
            rclpy.spin_once(n, timeout_sec=0.005)
        if until is not None and until():
            return True
    return until() if until is not None else True


def test_discovered_profile_is_rejected_by_rcl_but_relay_profile_is_accepted(ros):
    """The original failure mode, live: the discovered profile itself cannot create endpoints in Jazzy."""
    src, obs = rclpy.create_node('t11b1_relay_src0'), rclpy.create_node('t11b1_relay_obs0')
    try:
        src.create_publisher(Imu, '/t11b1/qos_probe', BRIDGE_QOS)
        assert _spin([src, obs], 10.0, lambda: bool(obs.get_publishers_info_by_topic('/t11b1/qos_probe')))
        found = obs.get_publishers_info_by_topic('/t11b1/qos_probe')[0].qos_profile
        assert found.history == HistoryPolicy.UNKNOWN          # what a04's relays copied
        with pytest.raises(Exception):
            obs.create_publisher(Imu, '/rar_fault/t11b1_probe', found)
        qos, _ = fr.relay_qos([found])
        obs.create_publisher(Imu, '/rar_fault/t11b1_probe', qos)
        obs.create_subscription(Imu, '/t11b1/qos_probe', lambda m: None, qos)
    finally:
        src.destroy_node()
        obs.destroy_node()


def _start_relay(tmp_path, which):
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               PYTHONDONTWRITEBYTECODE='1')
    log = open(tmp_path / ('relay_%s.log' % which), 'w')
    p = subprocess.Popen([sys.executable, '-m', 'rar_sim_bringup.fault_relay', '--relay', which,
                          '--gate-file', str(tmp_path / ('gate_' + which)),
                          '--count-file', str(tmp_path / ('counts_%s.json' % which)), '--wait-s', '20'],
                         env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    return p, log


def _stop(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait(5)


def test_relays_start_and_forward_imu_and_odometry_with_fault_gates(ros, tmp_path):
    src, sink = rclpy.create_node('t11b1_fake_bridge'), rclpy.create_node('t11b1_fake_monitor')
    imu_pub = src.create_publisher(Imu, '/imu', BRIDGE_QOS)
    odom_pub = src.create_publisher(Odometry, '/odom', BRIDGE_QOS)
    got = {'imu': [], 'odom': [], 'imu_rel': []}
    # the monitor's subscription QoS (sensor data, best effort) and a reliable one: both must be compatible
    sink.create_subscription(Imu, '/rar_fault/imu', lambda m: got['imu'].append(m), qos_profile_sensor_data)
    sink.create_subscription(Imu, '/rar_fault/imu', lambda m: got['imu_rel'].append(m), BRIDGE_QOS)
    sink.create_subscription(Odometry, '/rar_fault/odom', lambda m: got['odom'].append(m), qos_profile_sensor_data)
    procs = {}
    try:
        for k in ('imu', 'odom'):
            procs[k] = _start_relay(tmp_path, k)
        nodes = [src, sink]
        assert _spin(nodes, 30.0, lambda: all(sink.count_publishers('/rar_fault/' + k) == 1 for k in procs) and
                     sink.count_subscribers('/imu') == 1 and sink.count_subscribers('/odom') == 1), \
            [(tmp_path / ('relay_%s.log' % k)).read_text() for k in procs]
        for k in procs:
            assert procs[k][0].poll() is None, (tmp_path / ('relay_%s.log' % k)).read_text()
            info = sink.get_publishers_info_by_topic('/rar_fault/' + k)
            assert [i.node_name for i in info] == ['rar_fault_relay_' + k]
            assert info[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE
            assert info[0].qos_profile.durability == DurabilityPolicy.VOLATILE
            assert [i.node_name for i in sink.get_publishers_info_by_topic('/' + k)] == ['t11b1_fake_bridge']

        # endpoint matching can lag graph discovery: probe until one message passes each relay (review m6)
        probes = {'imu': 0, 'odom': 0}

        def probed():
            for k, pub, mt in (('imu', imu_pub, Imu), ('odom', odom_pub, Odometry)):
                if not got[k] or (k == 'imu' and not got['imu_rel']):
                    m = mt()
                    m.header.frame_id = 'probe'
                    if k == 'imu':
                        m.angular_velocity.z = 0.3
                    pub.publish(m)
                    probes[k] += 1
            _spin(nodes, 0.05)
            return all(got[k] for k in ('imu', 'odom')) and bool(got['imu_rel'])
        assert _spin(nodes, 15.0, probed)
        _spin(nodes, 0.5)                                              # late probe copies drain before the bursts
        for k in got:
            got[k] = [m for m in got[k] if m.header.frame_id != 'probe']

        def burst(tag, n=20, wz=0.3):
            for i in range(n):
                m = Imu()
                m.header.frame_id = '%s%d' % (tag, i)
                m.angular_velocity.z = wz
                imu_pub.publish(m)
                o = Odometry()
                o.header.frame_id = '%s%d' % (tag, i)
                odom_pub.publish(o)
                _spin(nodes, 0.01)

        # forward: every message, unchanged, in order (both downstream QoS)
        burst('a')
        assert _spin(nodes, 10.0, lambda: len(got['imu']) >= 20 and len(got['odom']) >= 20 and
                     len(got['imu_rel']) >= 20)
        assert [m.header.frame_id for m in got['imu']] == ['a%d' % i for i in range(20)]
        assert [m.header.frame_id for m in got['odom']] == ['a%d' % i for i in range(20)]
        assert all(m.angular_velocity.z == pytest.approx(0.3) for m in got['imu'])
        # drop gate (both relays): nothing reaches /rar_fault/*
        for k in procs:
            (tmp_path / ('gate_' + k)).write_text('drop')
        n_imu, n_odom = len(got['imu']), len(got['odom'])
        burst('d')
        _spin(nodes, 1.0)
        assert (len(got['imu']), len(got['odom'])) == (n_imu, n_odom)
        # IMU bias gate: forwarded with angular_velocity.z + bias; odometry still dropped
        (tmp_path / 'gate_imu').write_text('bias=0.1')
        burst('b')
        assert _spin(nodes, 10.0, lambda: len(got['imu']) >= n_imu + 20)
        assert [m.header.frame_id for m in got['imu'][n_imu:]] == ['b%d' % i for i in range(20)]
        assert all(m.angular_velocity.z == pytest.approx(0.4) for m in got['imu'][n_imu:])
        assert len(got['odom']) == n_odom
        # gate removed: forwarding resumes
        for k in procs:
            os.remove(tmp_path / ('gate_' + k))
        burst('c')
        assert _spin(nodes, 10.0, lambda: len(got['odom']) >= n_odom + 20)
    finally:
        for p, log in procs.values():
            _stop(p)
            log.close()
        src.destroy_node()
        sink.destroy_node()
    for k, (p, _) in procs.items():
        assert p.returncode == 0, (tmp_path / ('relay_%s.log' % k)).read_text()
        c = json.loads((tmp_path / ('counts_%s.json' % k)).read_text())
        assert c['source_publishers'] == 1 and c['qos']['used'] == {
            'history': 'KEEP_LAST', 'depth': 10, 'reliability': 'RELIABLE', 'durability': 'VOLATILE'}
        assert c['qos']['discovered'][0]['history'] == 'UNKNOWN'
    ci, co = (json.loads((tmp_path / ('counts_%s.json' % k)).read_text()) for k in ('imu', 'odom'))
    assert (ci['passed'], ci['dropped'], ci['biased']) == (40 + probes['imu'], 20, 20)
    assert (co['passed'], co['dropped'], co['biased']) == (40 + probes['odom'], 40, 0)


def test_relay_refuses_a_source_of_the_wrong_type(ros, tmp_path):
    src = rclpy.create_node('t11b1_wrong_type')
    src.create_publisher(Odometry, '/imu', BRIDGE_QOS)
    p, log = _start_relay(tmp_path, 'imu')
    try:
        p.wait(30)
    finally:
        _stop(p)
        log.close()
        src.destroy_node()
    assert p.returncode == 2
    c = json.loads((tmp_path / 'counts_imu.json').read_text())
    assert 'expected sensor_msgs/msg/Imu' in c['error'] and c['passed'] == 0
