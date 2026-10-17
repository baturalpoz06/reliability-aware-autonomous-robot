"""rar_move refusal paths must not publish on /cmd_vel (single command owner). Needs ROS, not Gazebo (~25 s)."""

import json
import os
import subprocess
import sys
import textwrap

DOMAIN = 150 + os.getpid() % 60  # 150-209, inside the valid ROS range 0-232

DRIVER = textwrap.dedent('''
    import json, subprocess, sys, time
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    rclpy.init()
    node = rclpy.create_node('ownership_probe')
    seen = []
    node.create_subscription(Twist, '/cmd_vel', lambda m: seen.append((m.linear.x, m.angular.z)), 50)

    def run_helper(args, spin_s=0.0):
        seen.clear()
        p = subprocess.Popen(['ros2', 'run', 'rar_sim_bringup', 'rar_move'] + args, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, start_new_session=True)
        end = time.monotonic() + 40
        while p.poll() is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        if p.poll() is None:
            p.kill()
        out = p.communicate()[0]
        for _ in range(25):                       # drain late deliveries
            rclpy.spin_once(node, timeout_sec=0.02)
        return {'rc': p.returncode, 'msgs': list(seen), 'out': out.strip()[-200:]}

    res = {}
    res['no_clock'] = run_helper(['--linear', '0.1', '--duration', '1'])           # exit 3, no publication
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    owner_pub = node.create_publisher(Twist, '/cmd_vel', 10)                         # a competing owner, silent
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    t = {'v': 0.0, 'odom': None}                    # odom: None = silent, else the reported (v, w)
    def tick():
        t['v'] += 0.01
        m = Clock(); m.clock.sec = int(t['v']); m.clock.nanosec = int((t['v'] % 1) * 1e9); clock_pub.publish(m)
        if t['odom'] is not None and int(round(t['v'] * 100)) % 3 == 0:     # ~33 Hz, stamped with the clock
            o = Odometry(); o.header.stamp = m.clock
            o.twist.twist.linear.x, o.twist.twist.angular.z = t['odom']
            odom_pub.publish(o)
    node.create_timer(0.01, tick)
    time.sleep(1.0)
    res['other_owner'] = run_helper(['--linear', '0.1', '--duration', '1'])        # exit 4, no publication
    t['odom'] = (0.0, 0.0)
    res['stop_with_owner'] = run_helper(['--stop'])      # explicit stop still zeros; stationary odometry -> 0
    t['odom'] = (0.0, 0.3)
    res['stop_moving'] = run_helper(['--stop'])          # zeros delivered, odometry still turning -> 8
    t['odom'] = None
    res['stop_no_odom'] = run_helper(['--stop'])         # zeros delivered, no odometry -> 8
    print(json.dumps(res))
    rclpy.shutdown()
''')


def test_refusals_publish_nothing_and_explicit_stop_sends_zeros_and_requires_a_verified_stop():
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    cp = subprocess.run([sys.executable, '-c', DRIVER], env=env, capture_output=True, text=True, timeout=150)
    assert cp.returncode == 0, cp.stderr[-600:]
    res = json.loads(cp.stdout.strip().splitlines()[-1])
    assert res['no_clock']['rc'] == 3 and res['no_clock']['msgs'] == [], res['no_clock']
    assert res['other_owner']['rc'] == 4 and res['other_owner']['msgs'] == [], res['other_owner']
    stop = res['stop_with_owner']
    assert stop['rc'] == 0 and len(stop['msgs']) >= 5 and all(m == [0.0, 0.0] or tuple(m) == (0.0, 0.0)
                                                              for m in stop['msgs']), stop
    assert 'robot stationary in wheel odometry' in stop['out'] and 'may override the zero' in stop['out'], stop
    for key in ('stop_moving', 'stop_no_odom'):
        r = res[key]
        assert r['rc'] == 8 and 'not confirmed stationary' in r['out'], (key, r)
        assert len(r['msgs']) >= 5 and all(tuple(m) == (0.0, 0.0) for m in r['msgs']), (key, r)


INTERRUPT_DRIVER = textwrap.dedent('''
    import json, os, random, signal, subprocess, sys, time
    import rclpy
    from geometry_msgs.msg import Twist
    from rosgraph_msgs.msg import Clock
    rclpy.init()
    node = rclpy.create_node('interrupt_probe')
    seen = []
    node.create_subscription(Twist, '/cmd_vel', lambda m: seen.append((m.linear.x, m.angular.z)), 200)
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    t = {'v': 0.0}
    def tick():
        t['v'] += 0.01
        m = Clock(); m.clock.sec = int(t['v']); m.clock.nanosec = int((t['v'] % 1) * 1e9); clock_pub.publish(m)
    node.create_timer(0.01, tick)
    random.seed(7)
    results = []
    for trial in range(8):
        seen.clear()
        sig = signal.SIGINT if trial % 2 == 0 else signal.SIGTERM
        # the module itself, so the exit code is the helper's (the `ros2 run` wrapper dies of a group SIGTERM)
        p = subprocess.Popen([sys.executable, '-m', 'rar_sim_bringup.manual_motion', '--linear', '0.1', '--duration', '8'],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)
        # wait until the helper is demonstrably commanding, then interrupt after a random delay
        end = time.monotonic() + 30
        while time.monotonic() < end and not any(m[0] == 0.1 for m in seen) and p.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.01)
        delay = random.uniform(0.0, 0.6)
        stop_at = time.monotonic() + delay
        while time.monotonic() < stop_at:
            rclpy.spin_once(node, timeout_sec=0.005)
        os.killpg(p.pid, sig)   # like a terminal: the signal reaches the whole foreground group, not only `ros2 run`
        end = time.monotonic() + 20
        while p.poll() is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        killed = p.poll() is None
        if killed:
            p.kill()
        out, err = p.communicate()
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0.01)
        results.append({'sig': int(sig), 'rc': p.returncode, 'killed': killed, 'moving_msgs': sum(1 for m in seen if m[0] == 0.1),
                        'tail': list(seen[-5:]), 'err': err.strip()[-160:]})
    print(json.dumps(results))
    rclpy.shutdown()
''')


def test_interrupts_at_random_moments_always_exit_130_with_zero_tail():
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN + 1 if DOMAIN < 209 else DOMAIN - 1),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    cp = subprocess.run([sys.executable, '-c', INTERRUPT_DRIVER], env=env, capture_output=True, text=True, timeout=300)
    assert cp.returncode == 0, cp.stderr[-600:]
    results = json.loads(cp.stdout.strip().splitlines()[-1])
    assert len(results) == 8
    for r in results:
        assert not r['killed'], r
        assert r['rc'] == 130, r
        assert 'interrupted' in r['err'], r
        assert r['moving_msgs'] >= 1, r
        assert len(r['tail']) == 5 and all(tuple(m) == (0.0, 0.0) for m in r['tail']), r


NO_SUB_DRIVER = textwrap.dedent('''
    import json, subprocess, time
    import rclpy
    from rosgraph_msgs.msg import Clock
    rclpy.init()
    node = rclpy.create_node('no_subscriber_probe')       # publishes /clock, nobody subscribes to /cmd_vel
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    t = {'v': 0.0}
    def tick():
        t['v'] += 0.01
        m = Clock(); m.clock.sec = int(t['v']); m.clock.nanosec = int((t['v'] % 1) * 1e9); clock_pub.publish(m)
    node.create_timer(0.01, tick)
    def run_helper(args):
        p = subprocess.Popen(['ros2', 'run', 'rar_sim_bringup', 'rar_move'] + args, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, start_new_session=True)
        end = time.monotonic() + 40
        while p.poll() is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        if p.poll() is None:
            p.kill()
        return {'rc': p.returncode, 'out': p.communicate()[0].strip()[-300:]}
    time.sleep(1.0)
    print(json.dumps({'move': run_helper(['--linear', '0.1', '--duration', '1']), 'stop': run_helper(['--stop'])}))
    rclpy.shutdown()
''')


def test_no_matched_subscriber_refuses_motion_and_warns_on_stop():
    """Task 6 fix: commands are not sent into an unmatched publisher (they would be silently dropped)."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN + 21 if DOMAIN + 21 <= 232 else DOMAIN - 21),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    cp = subprocess.run([sys.executable, '-c', NO_SUB_DRIVER], env=env, capture_output=True, text=True, timeout=150)
    assert cp.returncode == 0, cp.stderr[-600:]
    res = json.loads(cp.stdout.strip().splitlines()[-1])
    assert res['move']['rc'] == 6 and 'no /cmd_vel subscriber matched' in res['move']['out'], res['move']
    # --stop still attempts the zeros but must not report success when delivery is unconfirmed
    assert res['stop']['rc'] == 7 and 'warning: no /cmd_vel subscriber matched' in res['stop']['out'], res['stop']
