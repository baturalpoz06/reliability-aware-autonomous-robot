"""Task 12B benchmark-only relay of the REAL sensor streams: /rar_raw/{scan,odom,tf} -> /scan, /odom, /tf.

Started only by launch/nav2_benchmark.launch.py (never by the shipped launches). One process, one node
('rar_stream_relay'), so in both benchmark arms every consumer gets the identical relayed stream. Fault decisions:
stream_faults.py. Gate files <gate_dir>/gate_lidar and <gate_dir>/gate_odom; counts (atomic JSON, every second and at
exit) <gate_dir>/stream_relay_counts.json.

QoS: per stream the validated reliability/durability of the bridge publisher (fault_relay.relay_qos), KEEP_LAST 10.
Masking guard: the relay refuses to start if /scan or /odom already has another publisher, and it counts foreign
publishers on /scan and /odom every second (`foreign_publishers`) so a healthy duplicate is visible in the evidence.
/tf legitimately has other publishers (robot_state_publisher, AMCL); masking of odom -> base_footprint is checked by
the harness from the recorded /tf content during odom faults.

  python3 -m rar_sim_bringup.stream_relay --gate-dir <dir> [--wait-s 150]
"""

import argparse
import copy
import json
import os
import signal
import sys
import time

from rar_sim_bringup import fault_relay as fr
from rar_sim_bringup import stream_faults as sf

NODE_NAME = 'rar_stream_relay'


def _types():
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    return {'scan': LaserScan, 'odom': Odometry, 'tf': TFMessage}


def run(gate_dir, wait_s=150.0):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    gates = {g: os.path.join(gate_dir, 'gate_%s' % g) for g in sf.GROUPS}
    count_file = os.path.join(gate_dir, 'stream_relay_counts.json')
    rclpy.init()
    node = Node(NODE_NAME)
    st = {'node': NODE_NAME, 'streams': {}, 'edges': [], 'gate_invalid': 0, 'foreign_publishers': {}, 'error': None,
          'tf_child_frames': []}

    def write():
        tmp = count_file + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(st, f)
        os.replace(tmp, count_file)

    def fail(msg):
        st['error'] = msg
        print('stream relay: refusing to start: %s' % msg, flush=True)
        write()
        node.destroy_node()
        rclpy.try_shutdown()
        return 2

    qos = {}
    end = time.monotonic() + wait_s
    for s, (src, dst, typ) in sf.STREAMS.items():
        infos = []
        while not infos and time.monotonic() < end:
            infos = node.get_publishers_info_by_topic(src)
            if not infos:
                time.sleep(0.2)
        if not infos:
            return fail('no publisher on %s within %.0f s' % (src, wait_s))
        if sorted({i.topic_type for i in infos}) != [typ]:
            return fail('source %s has the wrong type' % src)
        if s != 'tf' and node.get_publishers_info_by_topic(dst):
            return fail('%s already has a publisher (would mask injected faults)' % dst)
        try:
            qos[s], rec = fr.relay_qos(i.qos_profile for i in infos)
        except fr.RelayQosError as e:
            return fail('%s: %s' % (src, e))
        st['streams'][s] = {'source': src, 'target': dst, 'qos': rec, 'source_publishers': len(infos),
                            'passed': 0, 'dropped': 0, 'frozen': 0, 'biased': 0}
    types = _types()
    mode = {g: (sf.PASS, None) for g in sf.GROUPS}
    raw = {g: None for g in sf.GROUPS}
    frozen = {'scan': None}
    last_scan = [None]

    def gate(g):
        try:
            text = open(gates[g]).read() if os.path.exists(gates[g]) else None
        except OSError:
            text = ''
        if text != raw[g]:
            kind, value, ok = sf.parse_mode(g, text)
            st['gate_invalid'] += 0 if ok else 1
            raw[g], mode[g] = text, (kind, value)
            st['edges'].append({'mono': round(time.monotonic(), 5), 'group': g, 'mode': kind, 'value': value,
                                'valid': ok})
            if kind != sf.FREEZE:
                frozen['scan'] = None
        return mode[g]

    pubs = {}

    def make_cb(s):
        c = st['streams'][s]
        g = sf.GROUP_OF[s]

        def cb(m):
            kind, value = gate(g)
            act, x = sf.action(s, kind, value)
            if s == 'tf' and act == sf.PASS:
                for t in m.transforms:
                    pair = '%s>%s' % (t.header.frame_id, t.child_frame_id)
                    if pair not in st['tf_child_frames']:
                        st['tf_child_frames'].append(pair)
            if act == sf.DROP:
                c['dropped'] += 1
                return
            if act == sf.FREEZE:
                if frozen['scan'] is None:
                    frozen['scan'] = last_scan[0] if last_scan[0] is not None else m
                out = copy.deepcopy(frozen['scan'])
                out.header = m.header
                c['frozen'] += 1
                pubs[s].publish(out)
                return
            if act == sf.BIAS:
                m.twist.twist.angular.z += x
                c['biased'] += 1
            else:
                c['passed'] += 1
                if s == 'scan':
                    last_scan[0] = m
            pubs[s].publish(m)
        return cb

    for s, (src, dst, _) in sf.STREAMS.items():
        pubs[s] = node.create_publisher(types[s], dst, qos[s])
        if pubs[s].topic_name != dst:
            return fail('publisher resolved to %s' % pubs[s].topic_name)
        node.create_subscription(types[s], src, make_cb(s), qos[s])

    def tick():
        for s in ('scan', 'odom'):
            dst = sf.STREAMS[s][1]
            others = sorted({i.node_name for i in node.get_publishers_info_by_topic(dst)} - {NODE_NAME})
            if others:
                st['foreign_publishers'][s] = others
        write()

    node.create_timer(1.0, tick)
    print('stream relay: %s' % json.dumps({s: st['streams'][s]['qos']['used'] for s in st['streams']}), flush=True)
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
    ap.add_argument('--gate-dir', required=True)
    ap.add_argument('--wait-s', type=float, default=150.0)
    a, _ = ap.parse_known_args(argv)        # launch_ros appends --ros-args ...
    if not os.path.isdir(a.gate_dir):
        sys.exit('gate dir %s does not exist' % a.gate_dir)
    return run(a.gate_dir, a.wait_s)


if __name__ == '__main__':
    raise SystemExit(main())
