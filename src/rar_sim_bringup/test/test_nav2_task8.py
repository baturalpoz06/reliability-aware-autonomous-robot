"""Task 8 pure-logic tests (no simulator): footprint geometry incl. the camera box, box-obstacle clearance, Nav2
footprint coverage, progress-checker replay, recovery labels, the unmapped-obstacle scenario and the Task 8 gates
(results/task8/PREREGISTRATION.md)."""

import math
import os

import pytest

from rar_sim_bringup import nav2_checks as nc

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_YAML = os.path.join(HERE, '..', 'maps', 'tb3_sandbox.yaml')


def test_camera_box_is_part_of_the_footprint():
    # the camera collision box (front face x = 0.073) protrudes 4.5 mm in front of the base box (x = 0.0685)
    assert nc.footprint_distance((0.0, 0.0, 0.0), (0.1730, 0.0)) == pytest.approx(0.1)
    assert nc.footprint_distance((0.0, 0.0, 0.0), (0.1730, 0.1)) > 0.1                 # beside the camera: base box
    far = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))
    assert far == pytest.approx(0.2370, abs=1e-4) and far < nc.NAV2_ROBOT_RADIUS * math.cos(math.pi / 16)


def test_convex_distance_and_box_clearance():
    a = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert nc.convex_distance(a, [(2, 0), (3, 0), (3, 1), (2, 1)]) == pytest.approx(1.0)
    assert nc.convex_distance(a, [(0.5, 0.5), (2, 0.5), (2, 2), (0.5, 2)]) == 0.0          # overlap
    assert nc.convex_distance(a, [(2, 2), (3, 2), (3, 3), (2, 3)]) == pytest.approx(math.sqrt(2))
    ob = {'centre': (1.0, 0.0), 'size': (0.2, 0.2, 0.5)}
    # robot facing +x at the origin: camera front face 0.073, box west face 0.9 -> 0.827
    d, i = nc.footprint_box_clearance([(0.0, 0.0, 0.0)], ob)
    assert i == 0 and d == pytest.approx(0.827)
    # facing -x: the rear face (x = -0.1965) is the nearest part to a box behind the robot
    d, _ = nc.footprint_box_clearance([(0.0, 0.0, math.pi)], {'centre': (-1.0, 0.0), 'size': (0.2, 0.2, 0.5)})
    assert d == pytest.approx(0.827)
    d, _ = nc.footprint_box_clearance([(0.85, 0.0, 0.0)], ob)                                 # overlap
    assert d == 0.0
    assert nc.footprint_box_clearance([(5.0, 5.0, 0.0)], ob) == (float('inf'), None)       # outside the window


def test_footprint_coverage_and_robot_frame_conversion():
    square = [(-0.3, -0.3), (0.3, -0.3), (0.3, 0.3), (-0.3, 0.3)]
    cov = nc.footprint_coverage(square)
    assert cov['margin'] == pytest.approx(0.3 - 0.1965) and cov['inscribed'] == pytest.approx(0.3)
    assert nc.footprint_coverage(list(reversed(square)))['margin'] == pytest.approx(0.3 - 0.1965)   # orientation
    # a footprint published in the world at pose (1, 2, pi/2) maps back to the robot-frame polygon
    pose = (1.0, 2.0, math.pi / 2)
    world = [(1.0 - y, 2.0 + x) for x, y in square]
    back = nc.footprint_in_robot_frame(world, pose)
    assert all(math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-12 for a, b in zip(back, square))
    small = [(-0.19, -0.19), (0.19, -0.19), (0.19, 0.19), (-0.19, 0.19)]
    assert nc.footprint_coverage(small)['margin'] < 0.0                                   # rear corners outside


def _rotate_then_drive(rot_s, w=0.5, v=0.15, total=20.0, dt=0.05):
    poses, t, yaw, x = [], 0.0, 0.0, 0.0
    while t <= total:
        if t < rot_s:
            yaw = w * t
        else:
            x += v * dt
        poses.append((t, x, 0.0, yaw))
        t += dt
    return poses


def test_progress_checker_replay_simple_versus_pose():
    # 8 s of rotation in place, then 0.15 m/s: 0.5 m is reached at 11.3 s -> the simple checker fails at 10 s
    poses = _rotate_then_drive(8.0)
    simple = nc.replay_progress_checker(poses, [0.0])
    assert len(simple) == 1 and simple[0] == pytest.approx(10.05, abs=0.06)
    assert nc.replay_progress_checker(poses, [0.0], angle=0.5) == []                       # rotation counts
    # 4 s of rotation: 0.5 m by 7.4 s, no failure for either
    assert nc.replay_progress_checker(_rotate_then_drive(4.0), [0.0]) == []
    # a true stall is detected by both
    still = [(0.05 * k, 0.0, 0.0, 0.0) for k in range(300)]
    assert len(nc.replay_progress_checker(still, [0.0])) == 1
    assert len(nc.replay_progress_checker(still, [0.0], angle=0.5)) == 1
    # a reset (new controller goal) restarts the window
    assert nc.replay_progress_checker(still[:240], [0.0, 6.0]) == []


def test_motion_window_and_recovery_labels():
    w = nc.motion_window(_rotate_then_drive(8.0), 0.0, 10.0)
    assert w['rotating_in_place_s'] == pytest.approx(8.0, abs=0.1)
    assert w['translating_s'] == pytest.approx(2.0, abs=0.1)
    assert w['net_displacement'] == pytest.approx(0.3, abs=0.01)
    start, goal = (0.0, 0.0, 0.0), (2.0, 0.0, 0.0)
    assert nc.classify_recovery(10.0, 0.0, (0.1, 0.0, 1.0), start, goal, w) == [
        'initial_rotation_phase', 'rotation_dominated_window']
    assert nc.classify_recovery(30.0, 0.0, (1.9, 0.0, 1.0), start, goal, None) == ['near_goal']
    still = {'path_length': 0.0, 'yaw_travel': 0.0, 'rotating_in_place_s': 0.0}
    assert nc.classify_recovery(30.0, 0.0, (1.0, 0.0, 0.0), start, goal, still) == ['path_following', 'no_motion']


def test_unmapped_scenario_geometry():
    sc = nc.SCENARIOS['unmapped']
    ob = sc['obstacles'][0]
    m = nc.OccupancyMap(MAP_YAML)
    box = nc.box_polygon(ob['centre'], ob['size'])
    # absent from the static map: no occupied cell within 0.05 m of the box
    for x in [box[0][0] - 0.05 + 0.025 * k for k in range(17)]:
        for y in [box[0][1] - 0.05 + 0.025 * k for k in range(17)]:
            assert not m.occupied(x, y)
    # the straight drive from start to goal would hit the box
    line = [(sc['start'][0], sc['start'][1] + (sc['goal'][1] - sc['start'][1]) * k / 100, math.pi / 2)
            for k in range(101)]
    assert nc.footprint_box_clearance(line, ob)[0] == 0.0
    # east gap to pillar (-1.1, 0) is narrower than the robot (0.306 m wide), west gap to the mapped wall is not
    east = (-1.1 - nc.PILLAR_RADIUS) - box[1][0]
    assert east == pytest.approx(0.45) and east < 2 * nc.NAV2_ROBOT_RADIUS
    west_wall = max(x for x, y in m.occupied_points() if abs(y - ob['centre'][1]) < 0.05 and x < box[0][0])
    assert box[0][0] - west_wall > 2 * nc.NAV2_ROBOT_RADIUS + 0.2
    assert ob['size'][2] > 0.2                                      # taller than the LiDAR plane


def test_heldout8_is_the_seeded_draw():
    sc = nc.SCENARIOS['heldout8']
    assert sc['start'] == (0.2, -1.75, 0.26) and sc['goal'] == (1.85, 0.5, -2.77)
    for k in ('turn', 'around', 'start2', 'heldout'):
        assert math.hypot(sc['start'][0] - nc.SCENARIOS[k]['start'][0], sc['start'][1] - nc.SCENARIOS[k]['start'][1]) >= 0.5
        assert math.hypot(sc['goal'][0] - nc.SCENARIOS[k]['goal'][0], sc['goal'][1] - nc.SCENARIOS[k]['goal'][1]) >= 0.5


def _setup(**over):
    fp = {'margin': 0.01, 'inscribed': 0.25, 'circumscribed': 0.27, 'vertices': 16}
    m = {'spawn_ok': True, 'in_scene': True, 'map_cells_occupied': 0, 'map_cells_checked': 100, 'scan_hits': 20,
         'costmap_lethal_cells': 12, 'scan_frame': 'base_scan', 'costmap_frame': 'odom', 'scan_age': 0.1,
         'costmap_age': 0.4, 'wd_status_age': 0.3, 'guarded_age': 0.05, 'footprint_local': fp, 'footprint_global': fp,
         'cm_footprint_subscribed': True}
    m.update(over)
    return m


def test_obstacle_setup_gate():
    assert nc.gate_passes(nc.evaluate_obstacle_setup(_setup()))
    for over, cid in (({'spawn_ok': False}, 'O1'), ({'map_cells_occupied': 1}, 'O2'), ({'scan_hits': 4}, 'O3'),
                      ({'costmap_lethal_cells': 2}, 'O4'), ({'costmap_frame': 'map'}, 'O5'), ({'scan_age': 0.9}, 'O5'),
                      ({'costmap_age': None}, 'O5'), ({'wd_status_age': None}, 'O6'), ({'guarded_age': 0.6}, 'O6'),
                      ({'footprint_local': None}, 'O7'), ({'cm_footprint_subscribed': False}, 'O7'),
                      ({'footprint_global': {'margin': -0.001}}, 'O7')):
        checks = nc.evaluate_obstacle_setup(_setup(**over))
        assert [c['id'] for c in checks if not c['pass']] == [cid], over


def test_unmapped_gate_adds_obstacle_clearance():
    from test_nav2_scenarios import _metrics
    assert nc.gate_passes(nc.evaluate_unmapped(_metrics(obstacle_clearance=0.2)))
    for oc in (0.04, None):
        checks = nc.evaluate_unmapped(_metrics(obstacle_clearance=oc))
        assert [c['id'] for c in checks if not c['pass'] and not c['info']] == ['U1']


def _cm(**over):
    m = {'cm_approach_msgs': 1, 'cm_states': [(1.0, 3, 'FootprintApproach')], 'cm_reduced_msgs': 40,
         'act_reduced_msgs': 40, 'gt_speed_end': 0.001, 'gt_travel': 0.24, 'free_travel': 0.8, 'min_clearance': 0.18,
         'guard_tripped': False, 'final_clearance': 0.18, 'wd_timeouts_during': 0, 'zero_at_actuator_after_end': 0.5}
    m.update(over)
    return m


def test_cm_gate():
    assert nc.gate_passes(nc.evaluate_cm(_cm()))
    c = {x['id']: x for x in nc.evaluate_cm(_cm(final_clearance=0.3))}
    assert not c['C6']['pass'] and c['C6']['info'] and nc.gate_passes(list(c.values()))
    for over, cid in (({'cm_approach_msgs': 0}, 'C1'), ({'cm_reduced_msgs': 4}, 'C2'), ({'act_reduced_msgs': 0}, 'C3'),
                      ({'gt_speed_end': 0.05}, 'C4'), ({'gt_travel': 0.75}, 'C4'), ({'guard_tripped': True}, 'C5'),
                      ({'min_clearance': 0.04}, 'C5'), ({'wd_timeouts_during': 1}, 'C7'),
                      ({'zero_at_actuator_after_end': None}, 'C7')):
        checks = nc.evaluate_cm(_cm(**over))
        assert [x['id'] for x in checks if not x['pass'] and not x['info']] == [cid], over


def test_spawned_box_collision_equals_visual():
    """O1 relies on the spawned SDF: the box's collision geometry must be the same box as its visual (the LiDAR is a
    gpu_lidar and sees visuals), static, and resting on the ground."""
    import xml.etree.ElementTree as ET
    from rar_sim_bringup.nav2_experiment import BOX_SDF
    ob = nc.SCENARIOS['unmapped']['obstacles'][0]
    sx, sy, sz = ob['size']
    root = ET.fromstring(BOX_SDF.format(name=ob['name'], x=ob['centre'][0], y=ob['centre'][1], z=sz / 2.0,
                                        sx=sx, sy=sy, sz=sz))
    model = root.find('model')
    assert model.find('static').text == 'true'
    assert [float(v) for v in model.find('pose').text.split()][:3] == [ob['centre'][0], ob['centre'][1], sz / 2.0]
    sizes = {el.tag: el.find('geometry/box/size').text for el in model.find('link') if el.tag in ('collision', 'visual')}
    assert sizes == {'collision': '%s %s %s' % (sx, sy, sz), 'visual': '%s %s %s' % (sx, sy, sz)}
