"""Task 12B: benchmark-only fault decisions for the REAL navigation sensor streams (pure Python, no ROS imports).

Opt-in (launch/nav2_benchmark.launch.py only). The Gazebo bridge's ROS outputs for /scan, /odom and /tf are remapped to
/rar_raw/* and stream_relay.py republishes them onto the real topics, so Nav2 (AMCL, costmaps, controller, BT), the
Collision Monitor and, in the proposed arm, the reliability monitor all consume the same, possibly faulted, stream.

Dependencies (traced 2026-11-26, docs/BENCHMARK_DESIGN.md section 10):
  /scan  AMCL, local + global costmap obstacle layers, Collision Monitor (source_timeout 1.0 s: an invalid source
         stops the robot in Jazzy), sensor-health monitor
  /odom  controller_server (speed), bt_navigator, sensor-health monitor + consistency check, supervisor
  /tf    the bridge's /tf carries DiffDrive's odom -> base_footprint only; robot_state_publisher (wheel joints) and
         AMCL (map -> odom) publish /tf themselves and are not relayed

Fault groups (one gate file per group; absent = pass everything unchanged):
  lidar  drop       no /scan
         freeze     every incoming scan is replaced by the last pre-fault scan with the new header (fresh, frozen)
  odom   drop       no /odom and no bridge /tf (odometry source lost: odom -> base_footprint disappears)
         drop_topic no /odom; TF kept (odometry message loss only)
         bias=<x>   x rad/s added to /odom twist.angular.z (TF unchanged)
An unreadable or unknown gate value is treated as `drop` (conservative) and counted as invalid.
"""

import math

STREAMS = {                       # stream -> (source, target, type)
    'scan': ('/rar_raw/scan', '/scan', 'sensor_msgs/msg/LaserScan'),
    'odom': ('/rar_raw/odom', '/odom', 'nav_msgs/msg/Odometry'),
    'tf': ('/rar_raw/tf', '/tf', 'tf2_msgs/msg/TFMessage'),
}
GROUPS = {'lidar': ('scan',), 'odom': ('odom', 'tf')}
GROUP_OF = {s: g for g, ss in GROUPS.items() for s in ss}
MODES = {'lidar': ('drop', 'freeze'), 'odom': ('drop', 'drop_topic', 'bias')}
PASS, DROP, FREEZE, BIAS = 'pass', 'drop', 'freeze', 'bias'


def parse_mode(group, text):
    """Gate-file text -> (kind, value, valid). None (no gate file) = pass."""
    if group not in GROUPS:
        raise ValueError('unknown group %r' % group)
    if text is None:
        return PASS, None, True
    t = text.strip() or 'drop'
    if t.startswith('bias='):
        try:
            x = float(t[5:])
        except ValueError:
            return DROP, None, False
        if group == 'odom' and math.isfinite(x):
            return BIAS, x, True
        return DROP, None, False
    if t in MODES[group]:
        return t, None, True
    return DROP, None, False


def action(stream, kind, value=None):
    """What the relay does with one message of `stream` under its group's mode -> (action, value)."""
    if stream not in STREAMS:
        raise ValueError('unknown stream %r' % stream)
    if kind == PASS:
        return PASS, None
    if kind == DROP:
        return DROP, None
    if kind == 'drop_topic':
        return (DROP, None) if stream == 'odom' else (PASS, None)
    if kind == FREEZE:
        return (FREEZE, None) if stream == 'scan' else (PASS, None)
    if kind == BIAS:
        return (BIAS, value) if stream == 'odom' else (PASS, None)
    raise ValueError('unknown mode %r' % kind)


def validate_schedule(group, windows):
    """Benchmark schedule [(start_s, end_s or None, mode_text)] relative to onset: ordered, non-overlapping, valid."""
    prev_end = 0.0
    for i, (a, b, mode) in enumerate(windows):
        kind, _, ok = parse_mode(group, mode)
        if not ok or kind == PASS:
            raise ValueError('window %d: invalid mode %r for %s' % (i, mode, group))
        if not (math.isfinite(a) and a >= prev_end):
            raise ValueError('window %d starts before the previous one ends' % i)
        if b is not None and not (math.isfinite(b) and b > a):
            raise ValueError('window %d needs end > start' % i)
        if b is None and i != len(windows) - 1:
            raise ValueError('only the last window may be permanent')
        prev_end = b if b is not None else math.inf
    return True


def gate_at(windows, t_rel):
    """Mode text active at t_rel sim seconds after onset (None = pass). Windows are [start, end)."""
    if t_rel is None or t_rel < 0:
        return None
    for a, b, mode in windows:
        if a <= t_rel and (b is None or t_rel < b):
            return mode
    return None
