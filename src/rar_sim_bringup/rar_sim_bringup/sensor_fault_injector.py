"""Task 10A: deterministic sensor fault injector node (test infrastructure; passive with respect to the robot).

Subscribes to one live sensor topic and republishes it, with scheduled faults applied, onto an ISOLATED output topic
below /rar_fault/ (enforced). The live topic itself and everything Nav2 consumes are left untouched. Fault windows are
in simulation seconds (use_sim_time:=true) on the injector's clock; see sensor_faults.py for the fault kinds.

  ros2 run rar_sim_bringup rar_sensor_fault_injector --ros-args -p use_sim_time:=true -p sensor:=lidar \
      -p input_topic:=/scan -p output_topic:=/rar_fault/scan -p seed:=7 \
      -p schedule:='[{"kind": "drop", "start_s": 20, "end_s": 23}]'
"""

import signal

from nav_msgs.msg import Odometry

from rar_sim_bringup import sensor_faults as sf

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu, LaserScan

TYPES = {'lidar': LaserScan, 'imu': Imu, 'odom': Odometry}


class SensorFaultInjector(Node):
    def __init__(self, **kwargs):
        super().__init__('sensor_fault_injector', **kwargs)
        p = self.declare_parameter
        self.sensor = p('sensor', 'lidar').value
        if self.sensor not in TYPES:
            raise ValueError('sensor must be one of %s' % sorted(TYPES))
        inp = p('input_topic', '/scan').value
        out = sf.check_fault_topic(p('output_topic', '/rar_fault/scan').value)
        self.schedule = sf.FaultSchedule.from_json(p('schedule', '[]').value, seed=p('seed', 0).value)
        self.counts = {'pass': 0, 'drop': 0, 'corrupt': 0, 'stamp': 0, 'bias': 0, 'stuck': 0}
        self.applier = sf.FaultApplier(self.sensor)
        self.pub = self.create_publisher(TYPES[self.sensor], out, 10)
        # The parameter check above does not see --ros-args remapping; check the topic the publisher really uses.
        sf.check_fault_topic(self.pub.topic_name)
        self.create_subscription(TYPES[self.sensor], inp, self._cb, qos_profile_sensor_data)
        self.get_logger().info('%s: %s -> %s, %d fault window(s), seed %d' % (
            self.sensor, inp, out, len(self.schedule.windows), self.schedule.seed))

    def _cb(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        action, w = self.schedule.decide(t)
        self.counts[action] += 1
        out = self.applier.apply(action, w, msg)
        if out is not None:
            self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SensorFaultInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second SIGINT (process-group signal plus the one ros2 launch forwards) must not interrupt cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.get_logger().info('counts %s' % node.counts)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
