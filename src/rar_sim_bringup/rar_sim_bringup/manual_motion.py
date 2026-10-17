"""Bounded manual motion for the simulated robot: one command, limited duration, zero velocity on exit.

Simulation convenience only. This is NOT a real-world safety mechanism: it does not detect obstacles.
If this process is SIGKILLed (or the machine dies) it sends no zero command; with the default robot model the
actuator-side watchdog (rar_gz_watchdog, 0.25 s of simulation time) then zeroes the drive. With a model without the
watchdog, DiffDrive keeps executing the last command until another one arrives.

--stop succeeds (exit 0) only if every matched /cmd_vel subscriber acknowledged the zeros AND wheel odometry
(/odom twist, computed by DiffDrive from wheel joint motion) then shows the robot stationary for 0.5 s of simulation
time within 3 s. Exit 7: delivery not confirmed; exit 8: delivered but the robot was not confirmed stationary
(e.g. another publisher overrides the zero, or no odometry). Another /cmd_vel publisher is reported, not refused.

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
MATCH_TIMEOUT = 2.0  # s (wall) to wait until the /cmd_vel publisher has matched a subscriber
ACK_TIMEOUT = 2.0    # s (wall) to wait until every RELIABLE subscriber acknowledged the zeros
STOP_CONFIRM_TIMEOUT = 3.0  # s (sim) after the zeros to see the robot stationary in wheel odometry
STOP_STILL_SPAN = 0.5       # s (sim) of consecutive stationary /odom messages required
STOP_STILL_V = 0.005        # m/s
STOP_STILL_W = 0.01         # rad/s


def stationary_since(odom, t_from, span=STOP_STILL_SPAN, v_tol=STOP_STILL_V, w_tol=STOP_STILL_W):
    """True if the /odom samples (stamp, v, w) stamped at or after t_from end in a run of stationary samples that
    spans at least `span` seconds. Any moving sample restarts the run."""
    run_start = None
    last = None
    for stamp, v, w in odom:
        if stamp < t_from:
            continue
        if abs(v) <= v_tol and abs(w) <= w_tol:
            run_start = stamp if run_start is None else run_start
        else:
            run_start = None
        last = stamp
    return run_start is not None and last - run_start >= span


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
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # we own SIGINT/SIGTERM handling
    node = rclpy.create_node('rar_move', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    clock = {'t': None}
    node.create_subscription(Clock, '/clock', lambda m: clock.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
    odom = []
    if args.stop:
        node.create_subscription(Odometry, '/odom', lambda m: odom.append(
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z)), 50)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _request_stop)

    def spin_once(timeout=0.02):
        ex.spin_once(timeout_sec=timeout)

    status = 0
    delivery_unconfirmed = False  # --stop: zeros sent but not matched/acknowledged -> exit 7, never a silent success
    stop_unconfirmed = False      # --stop: delivered, but the robot was not seen stationary -> exit 8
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
        if others and args.stop:
            print('rar_move: warning: other /cmd_vel publisher(s) %s may override the zero' % others,
                  file=sys.stderr)
        # A freshly created publisher drops messages to subscribers it has not matched yet (VOLATILE QoS). Observed
        # in Task 6 with Nav2 running: `--stop` reported success, but the bridge never received the zeros. Wait,
        # bounded, until every /cmd_vel subscriber known in the graph is matched (at least one).
        def all_matched():
            known = len(node.get_subscriptions_info_by_topic('/cmd_vel'))
            return known > 0 and pub.get_subscription_count() >= known
        match_end = time.monotonic() + MATCH_TIMEOUT
        while not all_matched() and time.monotonic() < match_end and _stop['signal'] is None:
            spin_once(0.05)
        if _stop['signal'] is not None and not args.stop:
            print('rar_move: interrupted (%s) before any command was sent' % _stop['signal'], file=sys.stderr)
            return 130
        if not all_matched():
            if not args.stop:
                print('rar_move: refusing: no /cmd_vel subscriber matched within %.1f s (commands would be lost)'
                      % MATCH_TIMEOUT, file=sys.stderr)
                return 6
            print('rar_move: warning: no /cmd_vel subscriber matched; sending zeros anyway', file=sys.stderr)
            delivery_unconfirmed = True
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
                # Keep the writer alive until every RELIABLE reader acknowledged; destroying it earlier can discard
                # zeros a slowly-discovering reader (the bridge) never received (observed in Task 6).
                from rclpy.duration import Duration
                t_zero = clock['t']
                if pub.wait_for_all_acked(Duration(seconds=ACK_TIMEOUT)) and not delivery_unconfirmed:
                    if not args.stop:
                        print('rar_move: sent zero velocity')
                    elif t_zero is None:      # no /clock (e.g. the bridge is down): a stop cannot be verified
                        stop_unconfirmed = True
                        print('rar_move: warning: no /clock, robot stop not verified', file=sys.stderr)
                    else:
                        # Delivery to the bridge is not a stop: confirm in wheel odometry (bounded, sim time).
                        guard = time.monotonic() + 4.0 * STOP_CONFIRM_TIMEOUT + 5.0
                        while (not stationary_since(odom, t_zero) and clock['t'] < t_zero + STOP_CONFIRM_TIMEOUT
                               and time.monotonic() < guard):
                            spin_once(0.05)
                        if stationary_since(odom, t_zero):
                            print('rar_move: sent zero velocity; robot stationary in wheel odometry')
                        else:
                            stop_unconfirmed = True
                            print('rar_move: warning: zero velocity delivered but the robot was not confirmed '
                                  'stationary within %.1f s (%d odometry messages)' % (
                                      STOP_CONFIRM_TIMEOUT, sum(1 for o in odom if o[0] >= t_zero)),
                                  file=sys.stderr)
                else:
                    delivery_unconfirmed = True
                    print('rar_move: warning: zero velocity sent but delivery not confirmed (unmatched or not '
                          'acknowledged within %.1f s)' % ACK_TIMEOUT, file=sys.stderr)
        finally:
            ex.shutdown()
            node.destroy_node()
            rclpy.shutdown()
    if args.stop and delivery_unconfirmed and status == 0:
        return 7
    if args.stop and stop_unconfirmed and status == 0:
        return 8
    return status


if __name__ == '__main__':
    raise SystemExit(main())
