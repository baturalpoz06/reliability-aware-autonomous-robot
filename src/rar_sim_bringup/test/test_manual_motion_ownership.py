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
    t = {'v': 0.0}
    def tick():
        t['v'] += 0.01
        m = Clock(); m.clock.sec = int(t['v']); m.clock.nanosec = int((t['v'] % 1) * 1e9); clock_pub.publish(m)
    node.create_timer(0.01, tick)
    time.sleep(1.0)
    res['other_owner'] = run_helper(['--linear', '0.1', '--duration', '1'])        # exit 4, no publication
    res['stop_with_owner'] = run_helper(['--stop'])                                  # explicit stop still zeros
    print(json.dumps(res))
    rclpy.shutdown()
''')


def test_refusals_publish_nothing_and_explicit_stop_sends_zeros():
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    cp = subprocess.run([sys.executable, '-c', DRIVER], env=env, capture_output=True, text=True, timeout=150)
    assert cp.returncode == 0, cp.stderr[-600:]
    res = json.loads(cp.stdout.strip().splitlines()[-1])
    assert res['no_clock']['rc'] == 3 and res['no_clock']['msgs'] == [], res['no_clock']
    assert res['other_owner']['rc'] == 4 and res['other_owner']['msgs'] == [], res['other_owner']
    stop = res['stop_with_owner']
    assert stop['rc'] == 0 and len(stop['msgs']) >= 5 and all(m == [0.0, 0.0] or tuple(m) == (0.0, 0.0)
                                                              for m in stop['msgs']), stop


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
