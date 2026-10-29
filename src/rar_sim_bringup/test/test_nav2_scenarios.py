"""Task 7 pure-logic tests (no simulator): scenario geometry, collision-footprint clearance, start-pose params rewrite,
odometry-vs-ground-truth drift, and the scenario gate (results/task7/PREREGISTRATION.md)."""

import math
import os

import pytest
import yaml

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
PARAMS = os.path.join(PKG, 'params', 'nav2_params.yaml')
MAP_YAML = os.path.join(PKG, 'maps', 'tb3_sandbox.yaml')
LAUNCH = os.path.join(PKG, 'launch', 'nav2_headless.launch.py')


def test_footprint_distance_box_wheels_and_rotation():
    assert nc.footprint_distance((0.0, 0.0, 0.0), (0.0, 0.0)) == 0.0                 # inside the base box
    assert nc.footprint_distance((0.0, 0.0, 0.0), (0.173, 0.0)) == pytest.approx(0.1)  # 0.1 m ahead of the camera
    assert nc.footprint_distance((0.0, 0.0, 0.0), (0.1685, 0.1)) == pytest.approx(0.1)  # beside it: the base box
    assert nc.footprint_distance((0.0, 0.0, 0.0), (-0.2965, 0.0)) == pytest.approx(0.1)  # behind the rear
    assert nc.footprint_distance((0.0, 0.0, 0.0), (0.0, 0.203)) == pytest.approx(0.05)  # beside the left wheel
    # rotated and translated: a point 0.1 m in front of a robot at (1, 2) facing +y
    assert nc.footprint_distance((1.0, 2.0, math.pi / 2), (1.0, 2.173)) == pytest.approx(0.1)
    assert nc.footprint_distance((1.0, 2.0, math.pi / 2), (1.0, 2.0 - 0.2965)) == pytest.approx(0.1)


def test_collision_footprint_extends_beyond_nav2_circle():
    """Measured from the SDF: the rear box corners lie 0.237 m from base_footprint, outside Nav2's 0.22 m radius."""
    far = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))
    assert far == pytest.approx(math.hypot(0.1965, 0.1325))
    assert far > nc.ROBOT_RADIUS


def test_pillar_clearance_detects_contact():
    d, i, c = nc.footprint_pillar_clearance([(-2.0, -0.5, 0.0), (-1.1 - 0.15 - 0.073 - 0.02, 0.0, 0.0)])
    assert i == 1 and c == (-1.1, 0.0) and d == pytest.approx(0.02)
    d, _, _ = nc.footprint_pillar_clearance([(-1.1 - 0.15, 0.0, 0.0)])                 # front face inside the pillar
    assert d <= 0.0


def test_map_clearance_on_a_single_cell():
    d, i, q = nc.footprint_map_clearance([(0.0, 0.0, 0.0)], [(0.5, 0.0)], res=0.05)
    assert i == 0 and d == pytest.approx(0.5 - 0.073 - 0.025)                         # camera front face (Task 8)
    assert nc.footprint_map_clearance([(0.0, 0.0, 0.0)], [(5.0, 0.0)])[0] == float('inf')   # outside the window


@pytest.mark.parametrize('name', sorted(nc.SCENARIOS))
def test_scenario_start_and_goal_are_free(name):
    sc = nc.SCENARIOS[name]
    occ = nc.OccupancyMap(MAP_YAML).occupied_points()
    for pose in (sc['start'], sc['goal']):
        # Task 8.1 F3 scenarios start next to a pillar on purpose (footprint test); still clear of it at both poses
        near = sc.get('near_pillar')
        assert nc.footprint_pillar_clearance([pose])[0] >= (0.03 if near else 0.3)
        assert nc.footprint_map_clearance([pose], occ)[0] >= (0.03 if near else 0.2)


def test_scenarios_exercise_turning_avoidance_and_a_different_start():
    s = nc.SCENARIOS
    assert nc.angle_diff(s['turn']['goal'][2], s['turn']['start'][2]) == pytest.approx(math.pi / 2)
    assert nc.angle_diff(s['start2']['goal'][2], s['start2']['start'][2]) == pytest.approx(math.pi / 2)
    assert s['start2']['start'] != nc.START_POSE and s['turn']['start'] == s['around']['start'] == nc.START_POSE
    half_width = max(abs(y) for r in nc.FOOTPRINT_RECTS for y in r[2:])
    assert nc.segment_blocked_by_pillar(s['around']['start'], s['around']['goal'], half_width)
    assert nc.segment_blocked_by_pillar(s['heldout']['start'], s['heldout']['goal'], half_width)
    assert nc.angle_diff(s['heldout']['goal'][2], s['heldout']['start'][2]) == pytest.approx(-math.pi / 2)
    assert not nc.segment_blocked_by_pillar(s['turn']['start'], s['turn']['goal'], half_width)
    assert not nc.segment_blocked_by_pillar(s['start2']['start'], s['start2']['goal'], half_width)


def test_with_initial_pose_changes_only_the_amcl_line():
    text = open(PARAMS).read()
    new = nc.with_initial_pose(text, -0.55, -0.55, math.pi / 2)
    changed = [(a, b) for a, b in zip(text.splitlines(), new.splitlines()) if a != b]
    assert len(text.splitlines()) == len(new.splitlines()) and len(changed) == 1
    assert '# RAR:' in changed[0][1]                                              # the trailing comment is kept
    ip = yaml.safe_load(new)['amcl']['ros__parameters']['initial_pose']
    assert (ip['x'], ip['y'], ip['z'], ip['yaw']) == (-0.55, -0.55, 0.0, math.pi / 2)
    assert yaml.safe_load(nc.with_initial_pose(text, *nc.START_POSE)) == yaml.safe_load(text)
    with pytest.raises(RuntimeError):
        nc.with_initial_pose('a: 1\n', 0, 0, 0)
    with pytest.raises(RuntimeError):
        nc.with_initial_pose('initial_pose: {x: 0}\ninitial_pose: {x: 1}\n', 0, 0, 0)


def test_launch_sets_spawn_and_amcl_prior_from_the_same_arguments():
    text = open(LAUNCH).read()
    assert 'with_initial_pose' in text
    for k in ('x_pose', 'y_pose', 'yaw'):
        assert "'%s': LaunchConfiguration('%s')" % (k, k) in text


def test_goal_checker_tolerances_match_the_preregistration():
    gc = yaml.safe_load(open(PARAMS))['controller_server']['ros__parameters']['general_goal_checker']
    assert (gc['xy_goal_tolerance'], gc['yaw_goal_tolerance']) == (nc.T7['checker_pos'], nc.T7['checker_yaw'])
    assert gc['stateful'] is True
    assert nc.T7['checker_pos'] < nc.T7['goal_pos'] and nc.T7['checker_yaw'] < nc.T7['goal_yaw']


def _odom_world(start, gt_rows):
    """Inverse of the odom-frame mapping in odom_vs_gt_drift (for synthetic data)."""
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    return [(t, c * (x - sx) + s * (y - sy), -s * (x - sx) + c * (y - sy), yaw - syaw) for t, x, y, yaw in gt_rows]


def test_odom_vs_gt_drift_zero_for_consistent_data_and_grows_with_slip():
    start = (-0.55, -0.55, math.pi / 2)
    gt = [(0.1 * k, -0.55 - 0.01 * k, -0.55, math.pi / 2 + 0.02 * k) for k in range(50)]
    odom = _odom_world(start, gt)
    dp, dy = nc.odom_vs_gt_drift(gt, odom, start, 0.0, 10.0)
    assert dp == pytest.approx(0.0, abs=1e-9) and dy == pytest.approx(0.0, abs=1e-9)
    slipped = [(t, x + (0.004 * k if k > 25 else 0.0), y, yaw) for k, (t, x, y, yaw) in enumerate(odom)]
    dp, _ = nc.odom_vs_gt_drift(gt, slipped, start, 0.0, 10.0)
    assert dp == pytest.approx(0.004 * 49)
    assert nc.odom_vs_gt_drift(gt, odom, start, 20.0, 30.0) is None


def test_path_reversals():
    assert nc.path_reversals([(0, 0), (1, 0), (2, 0), (2, 1)]) == 0                    # straight, then 90 deg
    assert nc.path_reversals([(0, 0), (0.02, 0.01), (0.0, 0.0), (0.02, 0.01), (1, 0)]) == 2   # zig-zag
    assert nc.path_reversals([(0, 0), (0, 0), (1, 0)]) == 0                             # repeated point ignored


def _metrics(**over):
    m = {'status': 'SUCCEEDED', 'final_gt_vs_goal': (0.06, 0.05), 'pillar_clearance': 0.2, 'map_clearance': 0.15,
         'max_tilt': 0.001, 'odom_drift': (0.01, 0.002), 'time_to_goal': 20.0, 'post_settle': 0.4,
         'last_cmd_zero': True, 'nonzero_after_quiet': 0, 'amcl_vs_gt_time_matched': (0.01, 0.01),
         'tf_estimate_vs_gt': (0.01, 0.01), 'recoveries': 0, 'max_cmd': (0.15, 0.5), 'plans': 3, 'feedback': 100,
         'rtf': 1.0}
    m.update(over)
    return m


def test_scenario_gate():
    assert nc.gate_passes(nc.evaluate_scenario(_metrics()))
    ids = [c['id'] for c in nc.evaluate_scenario(_metrics())]
    assert ids == ['T1', 'T2', 'T3', 'T2i', 'T4', 'T5', 'T6', 'T7', 'T8', 'T9', 'T10', 'T11', 'T12', 'T13']
    # informational: outside the checker tolerance but inside the GT gate
    c = {x['id']: x for x in nc.evaluate_scenario(_metrics(final_gt_vs_goal=(0.12, 0.05)))}
    assert not c['T2i']['pass'] and c['T2i']['info'] and c['T2']['pass']
    for over, cid in (({'status': 'ABORTED'}, 'T1'), ({'final_gt_vs_goal': (0.16, 0.0)}, 'T2'),
                      ({'final_gt_vs_goal': (0.05, -0.21)}, 'T3'), ({'pillar_clearance': 0.04}, 'T4'),
                      ({'map_clearance': None}, 'T5'), ({'max_tilt': 0.06}, 'T6'), ({'odom_drift': None}, 'T6'),
                      ({'time_to_goal': None}, 'T7'), ({'last_cmd_zero': False}, 'T8'),
                      ({'tf_estimate_vs_gt': (0.2, 0.0)}, 'T9'), ({'recoveries': 1}, 'T10'),
                      ({'max_cmd': (0.2, 0.0)}, 'T11'), ({'plans': 0}, 'T12'), ({'rtf': 0.5}, 'T13')):
        checks = nc.evaluate_scenario(_metrics(**over))
        assert not nc.gate_passes(checks), cid
        assert [x['id'] for x in checks if not x['pass'] and not x['info']] == [cid]
