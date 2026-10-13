"""Pure-logic tests for the Task 4 helpers: angle handling, kinematic paths, settle detection, validation."""

import math

import pytest

from rar_sim_bringup import criteria, manual_motion
from rar_sim_bringup.motion_stats import (PILLARS, ROBOT_RADIUS, align_odom_to_world, angle_diff, hold,
                                          max_path_error, min_clearance, path_length, rotate_xy, settle_time,
                                          steady_rate, unicycle_path, wrap_angle)


def test_wrap_and_diff_across_pi():
    assert wrap_angle(3.0 + 0.3) == pytest.approx(3.3 - 2 * math.pi)
    assert angle_diff(-3.1, 3.1) == pytest.approx(2 * math.pi - 6.2)  # short way around +-pi
    assert angle_diff(0.1, 0.1) == 0.0
    assert wrap_angle(math.pi) == pytest.approx(math.pi)


def test_rotate_xy_quarter_turn():
    x, y = rotate_xy(1.0, 0.0, math.pi / 2)
    assert (x, y) == pytest.approx((0.0, 1.0), abs=1e-12)


def test_unicycle_straight_and_circle():
    p = unicycle_path(1.0, 2.0, math.pi / 2, [(0.1, 0.0, 2.0)])
    assert p[-1] == pytest.approx((1.0, 2.2), abs=1e-9)
    # full circle: v = 0.1, w = 0.2 -> radius 0.5, period 2*pi/0.2
    circle = unicycle_path(0.0, 0.0, 0.0, [(0.1, 0.2, 2 * math.pi / 0.2)], dt=0.001)
    assert circle[-1] == pytest.approx((0.0, 0.0), abs=2e-3)
    assert path_length(circle) == pytest.approx(2 * math.pi * 0.5, rel=1e-3)


def test_hold_semantics():
    s = [(0.0, 1), (1.0, 2), (2.0, 3)]
    assert hold(s, 1.5) == (1.0, 2)
    assert hold(s, 2.0) == (2.0, 3)
    assert hold(s, -1.0) == (0.0, 1)  # before the data: first sample


def _decel_series(t_stop, v0=0.15, a=1.0, hz=56.0, until=3.0):
    out, x, prev = [], 0.0, None
    for i in range(int(until * hz)):
        t = i / hz
        v = v0 if t < t_stop else max(0.0, v0 - a * (t - t_stop))
        if prev is not None:
            x += v * (t - prev)
        prev = t
        if v > 0.0 or t < t_stop:  # Gazebo publishes no pose once the body is at rest
            out.append((t, x, 0.0, 0.0))
    return out


def test_settle_time_detects_deceleration_and_silence():
    s = _decel_series(1.0)
    st = settle_time(s, 1.0, 0.01, 0.02, t_end=3.0)
    assert st is not None and 0.1 <= st <= 0.35  # 0.15 m/s at 1 m/s^2 stops in 0.15 s, 0.1 s smoothing
    # without the sentinel the silent tail looks like "still moving at the end of the data"
    assert settle_time(s, 1.0, 0.01, 0.02) is None


def test_settle_time_never_settles_and_timeout():
    moving = [(i / 56.0, 0.1 * i / 56.0, 0.0, 0.0) for i in range(200)]
    assert settle_time(moving, 1.0, 0.01, 0.02, t_end=3.5) is None
    slow = _decel_series(1.0, v0=0.15, a=0.05)  # takes 3 s to stop
    assert settle_time(slow, 1.0, 0.01, 0.02, timeout_s=1.0, t_end=4.0) is None


def test_steady_rate_on_arc():
    pts = [(t / 50.0,) + p for t, p in enumerate(unicycle_path(0, 0, 0.5, [(0.1, 0.2, 2.0)], dt=0.02))]
    yaw = [0.5 + 0.2 * s[0] for s in pts]
    samples = [(s[0], s[1], s[2], wrap_angle(y)) for s, y in zip(pts, yaw)]
    v, w = steady_rate(samples, 0.2, 1.8)
    assert v == pytest.approx(0.1, rel=1e-3) and w == pytest.approx(0.2, rel=1e-3)
    with pytest.raises(ValueError):
        steady_rate(samples, 0.0, 0.01)


def test_align_odom_and_path_error():
    odom = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0)]  # odom frame starts at the spawn pose, +x forward
    world = align_odom_to_world(odom, 0.0, (0.55, 0.55), math.pi / 2)
    assert world == pytest.approx([(0.55, 0.55), (0.55, 0.65), (0.55, 0.75)], abs=1e-12)
    times = [0.0, 1.0, 2.0]
    assert max_path_error(world, times, world, times) == 0.0
    shifted = [(x + 0.01, y) for x, y in world]
    assert max_path_error(shifted, times, world, times) == pytest.approx(0.01)


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, 3.0, -math.pi / 2])
def test_planned_scenarios_clear_the_pillars(yaw):
    segs = [(v, w, d) for _, v, w, d in criteria.MOTION_SEGMENTS]
    x, y = criteria.SPAWN_XY
    clearance = min_clearance(unicycle_path(x, y, yaw, segs), PILLARS, ROBOT_RADIUS)
    assert clearance >= criteria.TOL4['plan_clearance_min']


def test_pillar_clearance_detects_collision():
    straight_into_pillar = unicycle_path(0.55, 0.0, math.pi, [(0.1, 0.0, 4.0)])  # drives into (0, 0)
    assert min_clearance(straight_into_pillar, PILLARS, ROBOT_RADIUS) < 0.0


def test_manual_motion_validation_limits():
    assert manual_motion.validate(0.2, -1.0, 10.0) == (0.2, -1.0, 10.0)
    assert manual_motion.validate(-0.2, 1.0, 0.1) == (-0.2, 1.0, 0.1)
    for args in ((0.21, 0.0, 1.0), (0.0, 1.01, 1.0), (0.1, 0.0, 10.1), (0.1, 0.0, 0.05), (0.1, 0.0, 0.0),
                 (float('nan'), 0.0, 1.0), (0.0, float('inf'), 1.0), (0.1, 0.0, float('nan'))):
        with pytest.raises(ValueError):
            manual_motion.validate(*args)


def test_manual_motion_cli_rejects_before_touching_ros(capsys):
    assert manual_motion.main(['--linear', '0.5', '--duration', '1']) == 2
    assert 'rejected' in capsys.readouterr().err


def test_imu_convention_classifier():
    from rar_sim_bringup.motion_stats import classify_imu_convention as c
    assert c(0.0, 0.0, 0.0) == 'ambiguous'                    # spawn yaw ~ 0: conventions coincide
    assert c(0.5, 0.0, 0.0) == 'other'
    assert c(0.0, 3.0, 0.0) == 'odom'                          # IMU yaw starts at the spawn-relative zero
    assert c(3.0, 3.0, 0.0) == 'world'
    assert c(-3.1, 3.1, 0.0) == 'other'
    assert c(3.14, -3.14, 0.0) == 'other' or c(3.14, -3.14, 0.0) == 'world'  # wrap-aware comparison (0.0033 rad apart)
    assert c(0.2, 3.0, 0.0) == 'other'
