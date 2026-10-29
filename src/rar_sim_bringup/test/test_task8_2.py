"""Task 8.2 unit tests (no simulation): received-order stamp lag, M2 interpolation and localization, the stop analysis,
the pillar_rot_45 scenario and the map/world candidate transforms (results/task8_2/PREREGISTRATION.md)."""

import math

import pytest

from rar_sim_bringup import criteria
from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup.motion_stats import interpolate_pose, received_order_clock

STEP = 0.003


def test_received_order_clock_removes_the_processing_order_inversion():
    """A probe stall: /clock samples 1..8 (3 ms apart) arrive before an odom message stamped at sample 8, but the
    single-threaded executor handles the odom message first, while its last processed clock is sample 1. The Week 1
    metric then shows the stamp 7 steps ahead; the received-order reference shows none."""
    clock_rx = [(1000 + 10 * k, k * STEP) for k in range(1, 9)]
    odom_rx, odom_stamp, processed_clock = 1085, 8 * STEP, 1 * STEP
    legacy = processed_clock - odom_stamp
    ref = received_order_clock([odom_rx], clock_rx)[0]
    assert legacy == pytest.approx(-7 * STEP) and legacy < -criteria.TOL4['lag_min_step_s']
    assert ref - odom_stamp == pytest.approx(0.0)


def test_received_order_clock_running_max_and_before_first_clock():
    rows = [(10, 0.003), (20, 0.009), (30, 0.006)]          # a reordered older /clock must not lower the reference
    assert received_order_clock([5, 25, 35], rows) == [None, 0.009, 0.009]


def test_stamp_lag_gate_received_order_variant():
    s = {'lag_min': -0.024, 'lag_max': 0.0, 'rx_lag_min': 0.0, 'rx_lag_max': 0.003}
    assert not criteria.stamp_lag_ok(s, 0.01)
    assert criteria.stamp_lag_ok(s, 0.01, received_order=True)
    assert not criteria.stamp_lag_ok(dict(s, rx_lag_min=-0.006), 0.01, received_order=True)
    assert not criteria.stamp_lag_ok(dict(s, rx_lag_min=None), 0.01, received_order=True)


def test_interpolate_pose_linear_exact_and_gaps():
    g = [(0.0, 0.0, 0.0, 0.0), (0.017, 0.17, 0.0, 0.1), (0.034, 0.34, 0.0, 0.2)]
    p, gap = interpolate_pose(g, 0.0255, 0.040)
    assert p[0] == pytest.approx(0.255) and p[2] == pytest.approx(0.15) and gap == pytest.approx(0.017)
    p, gap = interpolate_pose(g, 0.017, 0.040)
    assert p == pytest.approx((0.17, 0.0, 0.1)) and gap == 0.0
    assert interpolate_pose(g, -0.001, 0.040) is None and interpolate_pose(g, 0.035, 0.040) is None
    assert interpolate_pose([(0.0, 0, 0, 0), (0.05, 1, 0, 0)], 0.02, 0.040) is None


def test_interpolate_pose_across_the_wrap():
    g = [(0.0, 0.0, 0.0, math.pi - 0.05), (0.02, 0.0, 0.0, -math.pi + 0.05)]
    p, _ = interpolate_pose(g, 0.01, 0.040)
    assert abs(abs(p[2]) - math.pi) < 1e-9


def test_localization_m2_matches_interpolated_gt_and_flags_invalid():
    gt = [(t * 0.017, 0.1 * t * 0.017, 0.0, 0.0) for t in range(200)]
    amcl = (1.0, 0.1, 0.0, 0.02)
    lm = nc.localization_m2(gt, amcl, (0.1, 0.0, 0.02), 1.0)
    assert lm['valid'] and lm['amcl']['pos'] == pytest.approx(0.0, abs=1e-9) and lm['amcl']['yaw'] == pytest.approx(0.02)
    assert lm['d1_nearest_before_s'] == pytest.approx(1.0 - 58 * 0.017)
    assert set(lm) >= {'world_fit', 'world_icp'}
    assert not nc.localization_m2(gt, amcl, (0.1, 0.0, 0.02), 99.0)['valid']        # TF stamp beyond the GT data


def test_map_to_world_candidates_rotate_by_their_angle():
    for th, tx, ty in nc.MAP_TO_WORLD_CANDIDATES.values():
        x, y, yaw = nc.map_to_world((1.0, 0.0, 0.0), (th, tx, ty))
        assert (x, y, yaw) == pytest.approx((math.cos(th) + tx, math.sin(th) + ty, th))


def test_scenario_gate_uses_m2_when_present_and_keeps_legacy_informational():
    gt = [(t * 0.017, 0.0, 0.0, 0.0) for t in range(200)]
    lm = nc.localization_m2(gt, (1.0, 0.0, 0.0, 0.04), (0.0, 0.0, 0.04), 1.0)
    m = {'status': 'SUCCEEDED', 'final_gt_vs_goal': (0.05, 0.05), 'pillar_clearance': 0.2, 'map_clearance': 0.2,
         'max_tilt': 0.0, 'odom_drift': (0.0, 0.0), 'time_to_goal': 10.0, 'post_settle': 0.5, 'last_cmd_zero': True,
         'nonzero_after_quiet': 0, 'amcl_vs_gt_time_matched': (0.0, 0.06), 'tf_estimate_vs_gt': (0.0, 0.0),
         'recoveries': 0, 'max_cmd': (0.1, 0.4), 'plans': 1, 'feedback': 1, 'rtf': 1.0, 'loc_m2': lm}
    c = {x['id']: x for x in nc.evaluate_scenario(m)}
    assert c['T9']['pass'] and not c['T9']['info']
    assert not c['T9_legacy']['pass'] and c['T9_legacy']['info'] and c['T9w_fit']['info']
    assert nc.gate_passes(list(c.values()))
    lm['amcl']['yaw'] = 0.06
    assert not {x['id']: x for x in nc.evaluate_scenario(m)}['T9']['pass']
    lm['amcl']['yaw'], lm['valid'] = 0.0, False
    assert not {x['id']: x for x in nc.evaluate_scenario(m)}['T9']['pass']            # invalid timing never passes


def _timeline(v=0.15, decel=0.5, t_halt=10.0, delay=0.05, dt=0.017):
    gt, x, t, vv = [], 0.0, 0.0, v
    while t < t_halt + 4.0:
        if t > t_halt + delay:
            vv = max(0.0, vv - decel * dt)
        gt.append((t, x, 0.0, 0.0))
        x += vv * dt
        t += dt
    cmd = [(k * 0.05, v if k * 0.05 < t_halt else 0.0, 0.0) for k in range(int((t_halt + 4) / 0.05))]
    act = [(c[0], c[1], c[2], 'input') for c in cmd]
    return {'events': [(t_halt, 'controller_server', 'Cancellation was successful. Stopping the robot.')],
            'cmd_vel_nav': cmd, 'cmd_vel_smoothed': cmd, 'cmd_vel': cmd, 'actuator': act, 'gt': gt}


def test_stop_analysis_on_a_synthetic_deceleration():
    tl = _timeline()
    sa = nc.stop_analysis(tl, 10.02)
    assert sa['t_halt'] == 10.0 and sa['halt_source'] == 'controller_log'
    assert sa['gt_speed_at_halt'] == pytest.approx(0.15, abs=1e-6)
    assert 0.3 < sa['stop_after_halt_s'] < 0.45                    # 0.05 s delay + 0.3 s ramp + speed window
    assert sa['travel_after_halt_m'] == pytest.approx(0.15 * 0.05 + 0.15 ** 2 / 1.0, abs=0.005)
    assert all(c['pass'] for c in nc.evaluate_stop(sa, True))


def test_stop_analysis_fails_when_the_robot_keeps_moving():
    tl = _timeline(decel=0.0)
    sa = nc.stop_analysis(tl, None)
    assert sa['stop_after_halt_s'] is None
    c = {x['id']: x for x in nc.evaluate_stop(sa, True)}
    assert not c['P2']['pass'] and not c['P3']['pass'] and not c['P4']['pass']


def test_pillar_rot_45_geometry():
    sc = nc.SCENARIOS['pillar_rot_45']
    assert sc['near_pillar'] and sc['start'][:2] == pytest.approx((-0.65, 0.0))
    far = max(math.hypot(x, y) for x0, x1, y0, y1 in nc.FOOTPRINT_RECTS for x in (x0, x1) for y in (y0, y1))
    assert 0.45 - far - nc.PILLAR_RADIUS == pytest.approx(0.063, abs=0.001)
