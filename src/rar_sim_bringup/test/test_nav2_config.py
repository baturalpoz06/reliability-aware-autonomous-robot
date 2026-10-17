"""Task 6 configuration and pure-logic tests (no simulator): params/map provenance, map/world alignment, velocity
bounds, launch wiring, and the Nav2 check functions."""

import difflib
import hashlib
import math
import os
import re

import pytest
import yaml

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
PARAMS = os.path.join(PKG, 'params', 'nav2_params.yaml')
MAP_YAML = os.path.join(PKG, 'maps', 'tb3_sandbox.yaml')
LAUNCH = os.path.join(PKG, 'launch', 'nav2_headless.launch.py')
UP_PARAMS = '/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml'
UP_MAPS = '/opt/ros/jazzy/share/nav2_bringup/maps'
MAP_PGM_SHA256 = '0103b9dfaa3b79592af71cc35d64f69cfbd3565d173160820ad8ef56cd27b3fc'


def _params():
    with open(PARAMS) as f:
        return yaml.safe_load(f)


@pytest.mark.skipif(not os.path.exists(UP_PARAMS), reason='nav2_bringup not installed')
def test_params_differ_from_upstream_only_by_marked_lines():
    up, own = open(UP_PARAMS).read().splitlines(), open(PARAMS).read().splitlines()
    diff = list(difflib.unified_diff(up, own, lineterm='', n=0))
    added = [d[1:] for d in diff if d.startswith('+') and not d.startswith('+++')]
    removed = [d[1:].strip() for d in diff if d.startswith('-') and not d.startswith('---')]
    assert all(a.lstrip().startswith('#') or '# RAR:' in a for a in added), [a for a in added if '# RAR:' not in a]
    # every removed upstream line is replaced by a marked line for the same key
    keys_changed = {a.split(':')[0].strip() for a in added if '# RAR:' in a}
    assert all(r.split(':')[0].strip() in keys_changed for r in removed), removed
    assert len([a for a in added if '# RAR:' in a]) == 13


def test_velocity_bounds_consistent_and_within_plugin_limits():
    p = _params()
    sm = p['velocity_smoother']['ros__parameters']
    mp = p['controller_server']['ros__parameters']['FollowPath']
    assert sm['max_velocity'] == [nc.V_MAX, 0.0, nc.W_MAX] and sm['min_velocity'] == [0.0, 0.0, -nc.W_MAX]
    assert sm['velocity_timeout'] == nc.VELOCITY_TIMEOUT
    assert mp['vx_max'] <= nc.V_MAX and mp['vx_min'] == 0.0 and mp['wz_max'] <= nc.W_MAX
    # DiffDrive limits in the SDF: 0.46 m/s, 1.9 rad/s, 1 m/s^2, 2 rad/s^2
    assert sm['max_accel'][0] <= 1.0 and sm['max_accel'][2] <= 2.0 and nc.V_MAX <= 0.46 and nc.W_MAX <= 1.9
    assert sm['max_decel'] == [-a for a in sm['max_accel']]


def test_amcl_initial_pose_equals_launch_start_pose():
    a = _params()['amcl']['ros__parameters']
    assert a['set_initial_pose'] is True
    ip = a['initial_pose']
    m = re.search(r"START_POSE = \('([-0-9.]+)', '([-0-9.]+)', '([-0-9.]+)'\)", open(LAUNCH).read())
    assert m, 'START_POSE not found in launch file'
    launch_pose = tuple(float(v) for v in m.groups())
    assert (ip['x'], ip['y'], ip['yaw']) == launch_pose == nc.START_POSE


def test_launch_routes_docking_through_smoother_and_keeps_processes_separate():
    text = open(LAUNCH).read()
    assert "SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav')" in text
    assert "'use_composition': 'False'" in text and "'use_respawn': 'False'" in text


def test_map_is_pinned_copy_of_nav2_bringup_map():
    assert hashlib.sha256(open(os.path.join(PKG, 'maps', 'tb3_sandbox.pgm'), 'rb').read()).hexdigest() == MAP_PGM_SHA256
    if os.path.exists(UP_MAPS):
        for f in ('tb3_sandbox.pgm', 'tb3_sandbox.yaml'):
            assert open(os.path.join(PKG, 'maps', f), 'rb').read() == open(os.path.join(UP_MAPS, f), 'rb').read()


def test_map_metadata_and_world_alignment():
    m = nc.OccupancyMap(MAP_YAML)
    assert (m.w, m.h, m.res, m.ox, m.oy) == (384, 384, 0.05, -10.0, -10.0)
    al = nc.pillar_alignment(m.occupied_points())
    assert all(a['n'] > 0 for a in al), 'every world pillar must appear in the map'
    offs = [a['offset'] for a in al]
    assert max(math.hypot(*o) for o in offs) <= 0.07          # observed max 0.064
    mean = (sum(o[0] for o in offs) / 9, sum(o[1] for o in offs) / 9)
    assert abs(mean[0]) <= 0.04 and abs(mean[1]) <= 0.04      # observed (+0.029, -0.001): sub-cell offset in x


def test_start_goal_and_straight_path_are_free_with_robot_clearance():
    m = nc.OccupancyMap(MAP_YAML)
    occ = m.occupied_points()
    (sx, sy, _), (gx, gy, _) = nc.START_POSE, nc.GOAL_POSE
    for k in range(21):
        x, y = sx + (gx - sx) * k / 20, sy + (gy - sy) * k / 20
        assert min(math.hypot(px - x, py - y) for px, py in occ) >= nc.ROBOT_RADIUS + 0.2
    assert nc.path_clearance([(sx, sy), (gx, gy)]) >= nc.ROBOT_RADIUS


def _write_map(tmp_path, w, h, occupied):
    px = bytearray([254] * (w * h))
    for r, c in occupied:
        px[r * w + c] = 0
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# CREATOR: test\n%d %d\n255\n' % (w, h) + bytes(px))
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n'
                                     'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return nc.OccupancyMap(str(tmp_path / 'm.yaml'))


def test_raycast_and_scan_comparison_on_synthetic_map(tmp_path):
    # 20 x 20 cells of 0.1 m; a wall in column 15 (x in [1.5, 1.6)); image row 0 is the top (y = 2.0)
    m = _write_map(tmp_path, 20, 20, [(r, 15) for r in range(20)])
    assert m.occupied(1.55, 1.0) and not m.occupied(1.45, 1.0)
    d = m.raycast(0.5, 1.0, 0.0, 3.0)
    assert abs(d - 1.0) <= 0.025 + 1e-9
    assert m.raycast(0.5, 1.0, math.pi, 3.0) is None
    # base at x = 0.564 facing +x puts the scanner (0.064 m behind it) at x = 0.5, 1.0 m from the wall boundary
    ranges = [1.0] + [float('inf')] * 359
    sv = nc.scan_vs_map(m, (0.5 + 0.064, 1.0, 0.0), 0.0, 2 * math.pi / 360, ranges, 0.12, 3.5)
    assert sv['n'] == 1 and sv['median'] <= 0.03
    sg = nc.scan_vs_map_signed(m, (0.5 + 0.064, 1.0, 0.0), 0.0, 2 * math.pi / 360, ranges, 0.12, 3.5)
    assert sg['sectors']['front']['n'] == 1 and sg['sectors']['back']['n'] == 0


def test_pose_error_wraps_heading():
    p, y = nc.pose_error((0.0, 0.0, math.pi - 0.01), (0.3, 0.4, -math.pi + 0.01))
    assert abs(p - 0.5) < 1e-12 and abs(y + 0.02) < 1e-9


def test_launch_log_classification():
    lines = ['[INFO] [amcl-6]: process started with pid [1]',
             "[ERROR] [amcl-6]: process has died [pid 1, exit code -2, cmd '/opt/ros/jazzy/lib/nav2_amcl/amcl --ros-args']",
             '[INFO] [x-1]: process has finished cleanly [pid 2]']
    r = nc.classify_launch_log(lines)
    assert r['ok'] and r['died_sigint'] == 1 and r['started'] == 1 and r['finished_cleanly'] == 1
    bad = lines + ["[ERROR] [velocity_smoother-15]: process has died [pid 3, exit code -9, cmd "
                   "'/opt/ros/jazzy/lib/nav2_velocity_smoother/velocity_smoother']"]
    assert not nc.classify_launch_log(bad)['ok']
    assert nc.classify_launch_log(bad, expected_kill=('velocity_smoother',))['ok']
    hang = lines + ["[ERROR] [gz-1]: process[gz-1] failed to terminate '5' seconds after receiving 'SIGINT', "
                    "escalating to 'SIGTERM'"]
    assert not nc.classify_launch_log(hang)['ok'] and nc.classify_launch_log(hang)['hang_lines']


def test_message_filter_warnings_counted_only_after_navigation_active():
    marker = '[lifecycle_manager_navigation]: Managed nodes are active'
    lines = ['Message Filter dropping message: frame base_scan', marker, 'Lookup would require extrapolation into the future']
    r = nc.message_filter_warnings(lines)
    assert r['active_marker_found'] and r['count'] == 1
    assert nc.message_filter_warnings(['no marker'])['active_marker_found'] is False


def _goal_metrics(**kw):
    m = {'status': 'SUCCEEDED', 'final_gt_vs_goal': (0.2, 0.01), 'final_amcl_vs_gt': (0.02, 0.01),
         'amcl_vs_gt_time_matched': (0.02, 0.01), 'tf_estimate_vs_gt': (0.03, 0.01), 'time_to_goal': 5.0,
         'clearance': 0.5, 'post_settle': 0.3, 'last_cmd_zero': True, 'nonzero_after_quiet': 0,
         'max_cmd': (0.14, 0.1), 'plans': 2, 'feedback': 50, 'rtf': 1.0}
    m.update(kw)
    return m


def test_goal_gate_and_informational_checks():
    assert nc.gate_passes(nc.evaluate_goal(_goal_metrics()))
    # the stale pre-registered comparison is informational only (Amendment 2)
    c = nc.evaluate_goal(_goal_metrics(final_amcl_vs_gt=(0.2, 0.0)))
    assert nc.gate_passes(c) and not next(x for x in c if x['id'] == 'G4_prereg')['pass']
    for bad in (dict(status='ABORTED'), dict(final_gt_vs_goal=(0.31, 0.0)), dict(tf_estimate_vs_gt=(0.11, 0.0)),
                dict(amcl_vs_gt_time_matched=None), dict(max_cmd=(0.16, 0.0)), dict(clearance=0.2),
                dict(nonzero_after_quiet=1), dict(post_settle=None), dict(plans=0), dict(rtf=0.7)):
        assert not nc.gate_passes(nc.evaluate_goal(_goal_metrics(**bad))), bad


def test_watchdog_gate():
    ok = {'zero_after_last_input': 0.58, 'gt_settle_after_last_input': 0.66, 'gt_held_still': True,
          'gt_disp_during': 0.09, 'nonzero_after_zero': 0, 'max_cmd': (0.05, 0.0)}
    assert nc.gate_passes(nc.evaluate_watchdog(ok))
    for bad in (dict(zero_after_last_input=None), dict(zero_after_last_input=0.8), dict(gt_held_still=False),
                dict(gt_disp_during=0.01), dict(nonzero_after_zero=2), dict(max_cmd=(0.2, 0.0))):
        assert not nc.gate_passes(nc.evaluate_watchdog(dict(ok, **bad))), bad
    assert not nc.gate_passes([])
