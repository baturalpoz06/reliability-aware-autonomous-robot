"""Task 12B real-stream relay (stream_relay.py) and the benchmark bridge remap: real processes, rclpy only, no Gazebo.

The relay test plays the bridge with fake /rar_raw/* publishers (bridge QoS) and checks what reaches the real topics
under each gate mode. The remap test starts the real ros_gz_bridge parameter_bridge (no gz server: it only creates its
ROS endpoints) from a nested launch that mirrors nav2_benchmark -> nav2_headless -> spawn_tb3 and checks that no healthy
bridge publisher remains on /scan, /odom or /tf.
"""

import importlib.util
import json
import os
import re
import signal
import subprocess
import sys
import textwrap
import time

import pytest

DOMAIN = 231
BRIDGE_YAML = '/opt/ros/jazzy/share/nav2_minimal_tb3_sim/configs/turtlebot3_waffle_bridge.yaml'
SPAWN_TB3 = '/opt/ros/jazzy/share/nav2_minimal_tb3_sim/launch/spawn_tb3.launch.py'
LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch', 'nav2_benchmark.launch.py')


def _env(domain):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    env['PYTHONPATH'] = os.path.abspath(os.path.join(os.path.dirname(__file__), '..')) + os.pathsep + \
        env.get('PYTHONPATH', '')
    return env


@pytest.fixture
def ros():
    os.environ.update(ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    import rclpy
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()


def _stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(5)


def test_relay_forwards_and_applies_each_gate_mode(ros, tmp_path):
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped
    bridge_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    n = ros.create_node('fake_bridge_and_consumer')
    pub = {'scan': n.create_publisher(LaserScan, '/rar_raw/scan', bridge_qos),
           'odom': n.create_publisher(Odometry, '/rar_raw/odom', bridge_qos),
           'tf': n.create_publisher(TFMessage, '/rar_raw/tf', bridge_qos)}
    got = {'scan': [], 'odom': [], 'tf': []}
    n.create_subscription(LaserScan, '/scan', lambda m: got['scan'].append(
        (m.header.stamp.sec, m.ranges[0])), bridge_qos)
    n.create_subscription(Odometry, '/odom', lambda m: got['odom'].append(m.twist.twist.angular.z), bridge_qos)
    n.create_subscription(TFMessage, '/tf', lambda m: got['tf'].append(m.transforms[0].child_frame_id), bridge_qos)
    gate = str(tmp_path)
    proc = subprocess.Popen([sys.executable, '-m', 'rar_sim_bringup.stream_relay', '--gate-dir', gate, '--wait-s', '20'],
                            env=_env(DOMAIN), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    k = [0]

    def publish_round(rounds=10):
        for _ in range(rounds):
            k[0] += 1
            s = LaserScan()
            s.header.stamp.sec = k[0]
            s.ranges = [float(k[0])]
            pub['scan'].publish(s)
            o = Odometry()
            o.twist.twist.angular.z = 0.2
            pub['odom'].publish(o)
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = 'odom', 'base_footprint'
            pub['tf'].publish(TFMessage(transforms=[t]))
            end = time.monotonic() + 0.03
            while time.monotonic() < end:
                ros.spin_once(n, timeout_sec=0.005)

    def phase(mode_files):
        for g in ('lidar', 'odom'):
            p = os.path.join(gate, 'gate_' + g)
            if g in mode_files:
                open(p, 'w').write(mode_files[g])
            elif os.path.exists(p):
                os.remove(p)
        for v in got.values():
            v.clear()
        publish_round()
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            ros.spin_once(n, timeout_sec=0.01)
        return {s: list(v) for s, v in got.items()}
    try:
        end = time.monotonic() + 20
        while time.monotonic() < end and not n.get_publishers_info_by_topic('/scan'):
            ros.spin_once(n, timeout_sec=0.1)
        assert [i.node_name for i in n.get_publishers_info_by_topic('/scan')] == ['rar_stream_relay']
        time.sleep(1.0)
        clean = phase({})
        assert len(clean['scan']) >= 8 and len(clean['odom']) >= 8 and len(clean['tf']) >= 8
        assert all(z == pytest.approx(0.2) for z in clean['odom'])
        lidar = phase({'lidar': 'drop'})
        assert lidar['scan'] == [] and len(lidar['odom']) >= 8 and len(lidar['tf']) >= 8
        odom = phase({'odom': 'drop'})
        assert odom['odom'] == [] and odom['tf'] == [] and len(odom['scan']) >= 8
        topic = phase({'odom': 'drop_topic'})
        assert topic['odom'] == [] and len(topic['tf']) >= 8
        bias = phase({'odom': 'bias=0.10'})
        assert bias['odom'] and all(z == pytest.approx(0.3) for z in bias['odom'])
        frz = phase({'lidar': 'freeze'})
        assert len(frz['scan']) >= 8
        assert len({r for _, r in frz['scan']}) == 1                     # frozen content ...
        assert len({s for s, _ in frz['scan']}) == len(frz['scan'])      # ... with fresh stamps
        bad = phase({'lidar': 'bogus'})
        assert bad['scan'] == []                                         # unknown gate value = drop
        back = phase({})
        assert len(back['scan']) >= 8 and len(back['odom']) >= 8
    finally:
        _stop(proc)
        n.destroy_node()
    c = json.load(open(os.path.join(gate, 'stream_relay_counts.json')))
    assert c['error'] is None and c['gate_invalid'] == 1 and c['foreign_publishers'] == {}
    assert c['streams']['scan']['qos']['used'] == {'history': 'KEEP_LAST', 'depth': 10, 'reliability': 'RELIABLE',
                                                    'durability': 'VOLATILE'}
    assert c['streams']['scan']['dropped'] >= 16 and c['streams']['scan']['frozen'] >= 8
    assert c['streams']['tf']['dropped'] >= 8 and c['streams']['odom']['biased'] >= 8
    assert 'odom>base_footprint' in c['tf_child_frames']
    modes = [(e['group'], e['mode']) for e in c['edges']]
    assert ('lidar', 'drop') in modes and ('odom', 'bias') in modes and ('lidar', 'freeze') in modes


def test_relay_refuses_when_a_healthy_publisher_already_owns_the_real_topic(ros, tmp_path):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    n = ros.create_node('fake_bridge_plus_duplicate')
    keep = [n.create_publisher(LaserScan, '/rar_raw/scan', 10), n.create_publisher(Odometry, '/rar_raw/odom', 10),
            n.create_publisher(TFMessage, '/rar_raw/tf', 10),
            n.create_publisher(LaserScan, '/scan', 10)]          # e.g. an un-remapped bridge
    try:
        cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.stream_relay', '--gate-dir', str(tmp_path),
                             '--wait-s', '10'], env=_env(DOMAIN), capture_output=True, text=True, timeout=60)
    finally:
        n.destroy_node()
    assert cp.returncode == 2, cp.stdout + cp.stderr
    c = json.load(open(os.path.join(str(tmp_path), 'stream_relay_counts.json')))
    assert 'would mask injected faults' in c['error'] and len(keep) == 4


def test_spawn_tb3_bridge_node_name_matches_the_targeted_remap():
    spec = importlib.util.spec_from_file_location('nav2_benchmark_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    text = open(SPAWN_TB3).read()
    bridge = text[text.index('bridge = Node('):text.index('spawn_model = Node(')]
    assert "executable='parameter_bridge'" in bridge and 'name=' not in bridge     # default node name ros_gz_bridge
    assert mod.BRIDGE_NODE == 'ros_gz_bridge'
    assert mod.RAW == {'/scan': '/rar_raw/scan', '/odom': '/rar_raw/odom', '/tf': '/rar_raw/tf'}
    names = re.findall(r'topic_name: "([^"]+)"', open(BRIDGE_YAML).read())
    assert {'scan', 'odom', 'tf', 'imu', '/clock', 'cmd_vel'} <= set(names)


def test_nested_launch_remap_moves_only_the_bridge_outputs(ros, tmp_path):
    """outer group (SetRemap as nav2_benchmark) -> include with its own group (as nav2_headless) -> bridge Node (as
    spawn_tb3). Real parameter_bridge, no gz server."""
    inner = tmp_path / 'inner.launch.py'
    inner.write_text(textwrap.dedent('''
        from launch import LaunchDescription
        from launch_ros.actions import Node
        def generate_launch_description():
            return LaunchDescription([Node(package='ros_gz_bridge', executable='parameter_bridge',
                parameters=[{'config_file': '%s', 'expand_gz_topic_names': True, 'use_sim_time': True}],
                output='screen')])
        ''' % BRIDGE_YAML))
    mid = tmp_path / 'mid.launch.py'
    mid.write_text(textwrap.dedent('''
        from launch import LaunchDescription
        from launch.actions import GroupAction, IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from launch_ros.actions import SetRemap
        def generate_launch_description():
            return LaunchDescription([GroupAction([SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'),
                IncludeLaunchDescription(PythonLaunchDescriptionSource('%s'))])])
        ''' % inner))
    outer = tmp_path / 'outer.launch.py'
    outer.write_text(textwrap.dedent('''
        import importlib.util
        from launch import LaunchDescription
        from launch.actions import GroupAction, IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from launch_ros.actions import SetRemap
        spec = importlib.util.spec_from_file_location('b', '%s')
        b = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(b)
        def generate_launch_description():
            return LaunchDescription([GroupAction([SetRemap(src='%%s:%%s' %% (b.BRIDGE_NODE, k), dst=v)
                                                   for k, v in b.RAW.items()] +
                [IncludeLaunchDescription(PythonLaunchDescriptionSource('%s'))])])
        ''' % (os.path.abspath(LAUNCH), mid)))
    proc = subprocess.Popen(['ros2', 'launch', str(outer)], env=_env(DOMAIN), stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, start_new_session=True)
    n = ros.create_node('remap_probe')
    try:
        topics = ('/scan', '/odom', '/tf', '/imu', '/clock', '/rar_raw/scan', '/rar_raw/odom', '/rar_raw/tf')
        end = time.monotonic() + 25
        pubs = {}
        while time.monotonic() < end:
            ros.spin_once(n, timeout_sec=0.2)
            pubs = {t: sorted(i.node_name for i in n.get_publishers_info_by_topic(t)) for t in topics}
            if all(pubs[t] for t in ('/rar_raw/scan', '/rar_raw/odom', '/rar_raw/tf', '/imu', '/clock')) and \
                    not any('_NODE_NAME_UNKNOWN_' in v for v in pubs.values()):
                break
        assert pubs['/rar_raw/scan'] == pubs['/rar_raw/odom'] == pubs['/rar_raw/tf'] == ['ros_gz_bridge'], pubs
        assert pubs['/scan'] == pubs['/odom'] == pubs['/tf'] == [], pubs          # no healthy duplicate left
        assert pubs['/imu'] == pubs['/clock'] == ['ros_gz_bridge']                # unrelated routes untouched
        subs = sorted(i.node_name for i in n.get_subscriptions_info_by_topic('/cmd_vel'))
        assert subs == ['ros_gz_bridge']
    finally:
        n.destroy_node()
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(5)
