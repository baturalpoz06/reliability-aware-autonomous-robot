#!/usr/bin/env python3
"""Task 14: live ROS 2 -> dashboard bridge (Server-Sent Events). Read-only observer: it publishes nothing to ROS.

  source install/setup.bash
  python3 results/task14/demo/live_bridge.py [--port 8765] [--use-sim-time]
  # open http://127.0.0.1:8765/index.html?live=/stream

Serves the dashboard directory and streams, at 10 Hz, the latest: robot pose (TF map->base_footprint, else /odom),
speed (/odom twist), requested / limited / final velocity (/cmd_vel_smoothed, /cmd_vel_limited, /cmd_vel), supervisor
decision, mission-manager state and goal, and monitor sensor states (/diagnostics). The dashboard badges this mode as
LIVE and never mixes it with recorded runs.
"""
import argparse
import json
import math
import os
import queue
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

DASH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dashboard')
SENSORS = ('lidar', 'odom', 'imu', 'yaw_rate_consistency')


class Bridge(Node):
    def __init__(self):
        super().__init__('rar_dashboard_live_bridge')
        self.state = {}
        self.t0 = time.monotonic()
        self.sse_clients = []
        self.lock = threading.Lock()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        for key, topic in (('smoothed', '/cmd_vel_smoothed'), ('limited', '/cmd_vel_limited'), ('cmd_vel', '/cmd_vel')):
            self.create_subscription(Twist, topic, lambda m, k=key: self._set(k, round(m.linear.x, 4)), 10)
        self.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, '/rar_supervisor/diagnostics', self._diag('decision', 'state'), 10)
        self.create_subscription(DiagnosticArray, '/rar_mission/status', self._diag('mission', 'state'), 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._monitor, 50)
        self.create_subscription(PoseStamped, '/rar_mission/goal', lambda m: self._set(
            'goal', [m.pose.position.x, m.pose.position.y, 0.0]), 10)
        self.create_timer(0.1, self._emit)

    def _set(self, k, v):
        with self.lock:
            self.state[k] = v

    def _odom(self, m):
        self._set('speed', round(math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), 4))
        q = m.pose.pose.orientation
        self._set('odom_pose', [m.pose.pose.position.x, m.pose.pose.position.y,
                                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))])

    def _diag(self, key, field):
        def cb(arr):
            for st in arr.status:
                kv = {x.key: x.value for x in st.values}
                if field in kv:
                    self._set(key, kv[field])
        return cb

    def _monitor(self, arr):
        for st in arr.status:
            for s in SENSORS:
                if st.name.endswith(': ' + s):
                    kv = {x.key: x.value for x in st.values}
                    if 'state' in kv:
                        self._set(s, kv['state'])

    def _emit(self):
        msg = {'t': round(time.monotonic() - self.t0, 2)}
        try:
            tr = self.tf.lookup_transform('map', 'base_footprint', Time())
            q = tr.transform.rotation
            msg['pose'] = [tr.transform.translation.x, tr.transform.translation.y,
                           math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))]
        except Exception:  # noqa: BLE001 - no map frame: fall back to the odometry pose
            pass
        with self.lock:
            msg.update({k: v for k, v in self.state.items() if k != 'odom_pose'})
            if 'pose' not in msg and 'odom_pose' in self.state:
                msg['pose'] = self.state['odom_pose']
        data = 'data: %s\n\n' % json.dumps(msg)
        for q_ in list(self.sse_clients):
            try:
                q_.put_nowait(data)
            except queue.Full:
                pass


def serve(bridge, port):
    class H(SimpleHTTPRequestHandler):
        def __init__(self, *a, **k):
            super().__init__(*a, directory=DASH, **k)

        def log_message(self, *a):
            pass

        def do_GET(self):
            if not self.path.startswith('/stream'):
                return super().do_GET()
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            q_ = queue.Queue(maxsize=100)
            bridge.sse_clients.append(q_)
            try:
                while True:
                    self.wfile.write(q_.get().encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                bridge.sse_clients.remove(q_)
    srv = ThreadingHTTPServer(('127.0.0.1', port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--use-sim-time', action='store_true')
    a = ap.parse_args()
    rclpy.init()
    b = Bridge()
    if a.use_sim_time:
        b.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    srv = serve(b, a.port)
    print('dashboard: http://127.0.0.1:%d/index.html?live=/stream' % a.port, flush=True)
    try:
        rclpy.spin(b)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        b.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
