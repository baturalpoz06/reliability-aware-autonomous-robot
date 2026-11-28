"""Task 11B.1 Session A sensor relay (test infrastructure): /imu -> /rar_fault/imu, /odom -> /rar_fault/odom.

Started by the Task 11B.1 evidence harness (one process per relay, own log) so the reliability monitor and supervisor can
see an isolated copy of a live sensor while Nav2 and the Collision Monitor keep the live topic. A gate file switches the
fault: absent = forward every message unchanged; present = drop (any content but `bias=<rad/s>`), or, IMU only,
`bias=<x>` adds x to angular_velocity.z. Counts are written (atomically) to a JSON file every second and at exit.
It only ever publishes below /rar_fault/.

  python3 -m rar_sim_bringup.fault_relay --relay imu --gate-file <path> --count-file <path> [--wait-s 150]

QoS (the a04 failure): `get_publishers_info_by_topic()` reports the discovered endpoint QoS, but DDS discovery does not
carry the history policy or depth; Jazzy reports history UNKNOWN and depth 0, and rcl refuses to create a publisher or a
subscription with that profile ("Unknown QoS history policy"). `relay_qos()` therefore copies only what discovery
reports reliably and validates it:
  * reliability and durability: copied from the source publisher(s); they must be RELIABLE/BEST_EFFORT and
    VOLATILE/TRANSIENT_LOCAL and identical across all source publishers, otherwise the relay refuses to start;
  * liveliness, deadline, lifespan: the relay offers the defaults (AUTOMATIC, none), so a source that offers anything
    else is refused rather than silently changed;
  * history/depth: never taken from discovery. KEEP_LAST RELAY_DEPTH, the queue of the source publishers
    (ros_gz_bridge Jazzy kDefaultPublisherQueue = 10; the nav2_minimal_tb3_sim bridge config sets no QoS override).
    A discovered KEEP_ALL or SYSTEM_DEFAULT history is refused (not representable by this rule).
The same profile is used for the relay's subscription to the source and its publisher on the target, so a reliable,
volatile source keeps a reliable, volatile copy (compatible with the monitor's best-effort sensor-data subscription).
"""

import argparse
import json
import os
import signal
import sys
import time

RELAYS = {'imu': ('/imu', '/rar_fault/imu'), 'odom': ('/odom', '/rar_fault/odom')}
TYPES = {'imu': 'sensor_msgs/msg/Imu', 'odom': 'nav_msgs/msg/Odometry'}
RELAY_DEPTH = 10            # = ros_gz_bridge kDefaultPublisherQueue (bridge_config.hpp, Jazzy) of the source topics


class RelayQosError(ValueError):
    """The discovered source QoS cannot be reproduced without changing its semantics."""


def _no_duration(d):
    from rclpy.duration import Infinite
    return d.nanoseconds in (0, Infinite.nanoseconds)     # 0 = RMW default (none); discovery reports Infinite


def relay_qos(profiles):
    """Discovered source QoS profiles -> (QoSProfile for the relay's subscription and publisher, record dict).

    Raises RelayQosError for an empty list or any unsupported or inconsistent discovered value."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy
    profiles = list(profiles)
    if not profiles:
        raise RelayQosError('no source publisher')
    rel = {q.reliability for q in profiles}
    dur = {q.durability for q in profiles}
    seen = [{'history': q.history.name, 'depth': q.depth, 'reliability': q.reliability.name,
             'durability': q.durability.name, 'liveliness': q.liveliness.name,
             'deadline_ns': q.deadline.nanoseconds, 'lifespan_ns': q.lifespan.nanoseconds,
             'liveliness_lease_ns': q.liveliness_lease_duration.nanoseconds} for q in profiles]
    if len(rel) != 1 or len(dur) != 1:
        raise RelayQosError('source publishers disagree on reliability/durability: %s' % seen)
    rel, dur = rel.pop(), dur.pop()
    if rel not in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
        raise RelayQosError('unsupported source reliability %s' % rel.name)
    if dur not in (DurabilityPolicy.VOLATILE, DurabilityPolicy.TRANSIENT_LOCAL):
        raise RelayQosError('unsupported source durability %s' % dur.name)
    for q in profiles:
        if q.history not in (HistoryPolicy.UNKNOWN, HistoryPolicy.KEEP_LAST):
            raise RelayQosError('unsupported source history %s' % q.history.name)
        if q.liveliness != LivelinessPolicy.AUTOMATIC or not all(
                _no_duration(d) for d in (q.deadline, q.lifespan, q.liveliness_lease_duration)):
            raise RelayQosError('source offers a non-default liveliness/deadline/lifespan: %s' % seen)
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=RELAY_DEPTH, reliability=rel, durability=dur)
    return qos, {'discovered': seen, 'used': {'history': 'KEEP_LAST', 'depth': RELAY_DEPTH,
                                              'reliability': rel.name, 'durability': dur.name}}


def run(relay, gate_file, count_file, wait_s=150.0):
    """Relay process body. Returns the exit code (2: no usable source publisher)."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    src, dst = RELAYS[relay]
    if not dst.startswith('/rar_fault/') or src == dst or not gate_file or not count_file:
        sys.exit('relay output must be below /rar_fault/ and gate/count files are required')
    mtype = Imu if relay == 'imu' else Odometry
    rclpy.init()
    node = Node('rar_fault_relay_' + relay)
    st = {'relay': relay, 'source': src, 'target': dst, 'passed': 0, 'dropped': 0, 'biased': 0,
          'first_fault_mono': None, 'last_fault_mono': None, 'qos': None, 'source_publishers': 0}

    def write():
        tmp = count_file + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(st, f)
        os.replace(tmp, count_file)

    infos, end = [], time.monotonic() + wait_s
    while not infos and time.monotonic() < end:
        infos = node.get_publishers_info_by_topic(src)
        if not infos:
            time.sleep(0.2)
    try:
        if not infos:
            raise RelayQosError('no publisher on %s within %.0f s' % (src, wait_s))
        types = sorted({i.topic_type for i in infos})
        if types != [TYPES[relay]]:
            raise RelayQosError('source %s has type(s) %s, expected %s' % (src, types, TYPES[relay]))
        qos, st['qos'] = relay_qos(i.qos_profile for i in infos)
        st['source_publishers'] = len(infos)
    except RelayQosError as e:
        st['error'] = str(e)
        print('relay %s: refusing to start: %s' % (relay, e), flush=True)
        write()
        node.destroy_node()
        rclpy.try_shutdown()
        return 2
    pub = node.create_publisher(mtype, dst, qos)
    if pub.topic_name != dst:
        sys.exit('relay publisher resolved to %s' % pub.topic_name)

    def gate():
        if not os.path.exists(gate_file):
            return None
        try:
            return open(gate_file).read().strip() or 'drop'
        except OSError:
            return 'drop'

    def cb(m):
        mode = gate()
        if mode is None:
            st['passed'] += 1
            pub.publish(m)
            return
        now = time.monotonic()
        st['first_fault_mono'] = st['first_fault_mono'] or now
        st['last_fault_mono'] = now
        if relay == 'imu' and mode.startswith('bias='):
            m.angular_velocity.z += float(mode[5:])
            st['biased'] += 1
            pub.publish(m)
        else:
            st['dropped'] += 1

    node.create_subscription(mtype, src, cb, qos)
    node.create_timer(1.0, write)
    print('relay %s: %s -> %s qos=%s' % (relay, src, dst, json.dumps(st['qos'])), flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        write()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 allow_abbrev=False)
    ap.add_argument('--relay', choices=sorted(RELAYS), required=True)
    ap.add_argument('--gate-file', required=True)
    ap.add_argument('--count-file', required=True)
    ap.add_argument('--wait-s', type=float, default=150.0)
    a = ap.parse_args(argv)
    return run(a.relay, a.gate_file, a.count_file, a.wait_s)


if __name__ == '__main__':
    raise SystemExit(main())
