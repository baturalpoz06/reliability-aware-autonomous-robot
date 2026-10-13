"""Bounded manual motion for the simulated robot: one command, limited duration, zero velocity on exit.

Simulation convenience only. This is NOT a real-world safety mechanism: it does not detect obstacles,
and the Gazebo DiffDrive plugin keeps executing the last command until another one arrives. If this process is
SIGKILLed (or the machine dies) no zero command is sent and the robot keeps moving: there is no watchdog.

  ros2 run rar_sim_bringup rar_move --linear 0.1 --duration 3     # forward
  ros2 run rar_sim_bringup rar_move --angular 0.5 --duration 3    # rotate left in place
  ros2 run rar_sim_bringup rar_move --stop                        # explicit zero command
"""

import argparse
import signal
import sys
import time

MAX_LINEAR = 0.2      # m/s   (plugin limit is 0.46)
MAX_ANGULAR = 1.0     # rad/s (plugin limit is 1.9)
MAX_DURATION = 10.0   # s
MIN_DURATION = 0.1
RATE_HZ = 20.0
ZERO_REPEATS = 5


def validate(linear, angular, duration):
    """Return (linear, angular, duration) or raise ValueError. Out-of-range values are rejected, not clamped."""
    for name, value in (('linear', linear), ('angular', angular), ('duration', duration)):
        if value != value or value in (float('inf'), float('-inf')):
            raise ValueError('%s must be finite' % name)
    if abs(linear) > MAX_LINEAR:
        raise ValueError('|linear| %.3f exceeds %.2f m/s' % (abs(linear), MAX_LINEAR))
    if abs(angular) > MAX_ANGULAR:
        raise ValueError('|angular| %.3f exceeds %.2f rad/s' % (abs(angular), MAX_ANGULAR))
    if not MIN_DURATION <= duration <= MAX_DURATION:
        raise ValueError('duration %.2f outside [%.1f, %.1f] s' % (duration, MIN_DURATION, MAX_DURATION))
    return linear, angular, duration


_stop = {'signal': None}


def _request_stop(signum, frame):
    """Only record the request: raising here could surface inside an rclpy/pybind callback (observed once)."""
    if _stop['signal'] is None:
        _stop['signal'] = signal.Signals(signum).name


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--linear', type=float, default=0.0, help='m/s, |v| <= %.2f' % MAX_LINEAR)
    ap.add_argument('--angular', type=float, default=0.0, help='rad/s, |w| <= %.1f' % MAX_ANGULAR)
    ap.add_argument('--duration', type=float, default=2.0, help='seconds of /clock time, %.1f-%.0f' % (
        MIN_DURATION, MAX_DURATION))
    ap.add_argument('--stop', action='store_true', help='only send a zero-velocity command')
    ap.add_argument('--allow-other-publishers', action='store_true',
                    help='do not refuse when another node already publishes /cmd_vel')
    args = ap.parse_args(argv)
    try:
        linear, angular, duration = validate(0.0 if args.stop else args.linear,
                                             0.0 if args.stop else args.angular,
                                             MIN_DURATION if args.stop else args.duration)
    except ValueError as e:
        print('rar_move: rejected: %s' % e, file=sys.stderr)
        return 2

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # we own SIGINT/SIGTERM handling
    node = rclpy.create_node('rar_move', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    clock = {'t': None}
    node.create_subscription(Clock, '/clock', lambda m: clock.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _request_stop)

    def spin_once(timeout=0.02):
        ex.spin_once(timeout_sec=timeout)

    status = 0
    publish_zero = args.stop  # only a run that may have commanded motion (or an explicit --stop) sends zeros
    try:
        wait_end = time.monotonic() + 10.0
        while clock['t'] is None and time.monotonic() < wait_end and _stop['signal'] is None:
            spin_once(0.1)
        if _stop['signal'] is not None:
            print('rar_move: interrupted (%s) before any command was sent' % _stop['signal'], file=sys.stderr)
            return 130
        if clock['t'] is None:
            print('rar_move: no /clock within 10 s; is the simulation running (same ROS_DOMAIN_ID)?',
                  file=sys.stderr)
            return 3
        others = sorted({p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')
                         if p.node_name != node.get_name()})
        if others and not args.allow_other_publishers and not args.stop:
            print('rar_move: refusing: /cmd_vel already has publisher(s) %s (single command owner)' % others,
                  file=sys.stderr)
            return 4
        tw = Twist()
        tw.linear.x, tw.angular.z = linear, angular
        t_start = clock['t']
        guard = time.monotonic() + 4.0 * duration + 5.0
        period = 1.0 / RATE_HZ
        next_pub = time.monotonic()
        publish_zero = True  # from here a zero command is always sent on exit
        while clock['t'] < t_start + duration and time.monotonic() < guard and _stop['signal'] is None:
            if time.monotonic() >= next_pub:
                pub.publish(tw)
                next_pub += period
            spin_once()
        if _stop['signal'] is not None:
            print('rar_move: interrupted (%s); stopping robot' % _stop['signal'], file=sys.stderr)
            status = 130
        elif clock['t'] < t_start + duration:
            print('rar_move: wall-clock guard expired before %.1f s of simulation time elapsed' % duration,
                  file=sys.stderr)
            status = 5
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)  # a second signal must not cut the zeroing short
        try:
            if publish_zero:
                for _ in range(ZERO_REPEATS):
                    pub.publish(Twist())
                    time.sleep(0.05)
                print('rar_move: sent zero velocity')
        finally:
            ex.shutdown()
            node.destroy_node()
            rclpy.shutdown()
    return status


if __name__ == '__main__':
    raise SystemExit(main())
