import math

import pytest

from rar_sim_bringup.motion_stats import (expected_specific_force, is_strictly_increasing, mean_std,
                                          roll_pitch_from_quaternion, slope, unwrap, window,
                                          yaw_from_quaternion)


def _quat_from_rpy(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


@pytest.mark.parametrize('rpy', [(0.0, 0.0, 0.0), (0.1, -0.2, 3.0), (-0.3, 0.05, -2.5)])
def test_quaternion_roundtrip(rpy):
    q = _quat_from_rpy(*rpy)
    r, p = roll_pitch_from_quaternion(*q)
    assert r == pytest.approx(rpy[0], abs=1e-12)
    assert p == pytest.approx(rpy[1], abs=1e-12)
    assert yaw_from_quaternion(*q) == pytest.approx(rpy[2], abs=1e-12)


def test_unwrap_continuous_rotation():
    true = [0.5 * k * 0.1 for k in range(200)]  # 10 rad, crosses +pi several times
    wrapped = [math.atan2(math.sin(a), math.cos(a)) for a in true]
    assert unwrap(wrapped) == pytest.approx(true, abs=1e-9)


def test_unwrap_negative_rotation():
    true = [-0.3 * k * 0.1 for k in range(300)]
    wrapped = [math.atan2(math.sin(a), math.cos(a)) for a in true]
    assert unwrap(wrapped) == pytest.approx(true, abs=1e-9)


def test_slope_linear_and_errors():
    t = [0.0, 1.0, 2.0, 3.0]
    assert slope(t, [1.0 + 0.5 * x for x in t]) == pytest.approx(0.5)
    with pytest.raises(ValueError):
        slope([1.0], [1.0])
    with pytest.raises(ValueError):
        slope([1.0, 1.0], [0.0, 1.0])


def test_window_and_mean_std():
    s = [(0.0, 1), (1.0, 2), (2.0, 3), (3.0, 4)]
    assert window(s, 1.0, 2.0) == [(1.0, 2), (2.0, 3)]
    m, sd = mean_std([2.0, 4.0])
    assert (m, sd) == (3.0, 1.0)
    with pytest.raises(ValueError):
        mean_std([])


def test_strictly_increasing():
    assert is_strictly_increasing([0.0, 0.003, 0.006])
    assert not is_strictly_increasing([0.0, 0.003, 0.003])


def test_expected_specific_force_level_and_pitched():
    assert expected_specific_force(0.0, 0.0, 9.8) == pytest.approx((0.0, 0.0, 9.8))
    # Nose-up body (negative ZYX pitch): R^T (0, 0, g) has x = -g*sin(pitch) > 0.
    fx, fy, fz = expected_specific_force(0.0, -0.005694, 9.8)
    assert fx == pytest.approx(0.0558, abs=1e-4)
    assert math.sqrt(fx * fx + fy * fy + fz * fz) == pytest.approx(9.8)
