"""Pure logic of the Task 6.1 stop metrics and checks, on synthetic series (no ROS, no Gazebo)."""

import math

import pytest

from rar_sim_bringup import watchdog_checks as wc

DT = 0.018   # ground-truth sample period (~56 Hz, as observed)


def _plant(v, w, t_kill, t_end, t_zero=None, decel=True, t0=0.0):
    """Unicycle at (v, w) until t_zero (default t_kill + T), then constant deceleration at the DiffDrive limits."""
    t_zero = t_kill + wc.T_WD if t_zero is None else t_zero
    gt, wheels, t = [], [], t0
    x = y = th = 0.0
    vc, wcur = v, w
    while t <= t_end:
        gt.append((round(t, 6), x, y, th))
        wheels.append((round(t, 6), (vc - wcur * 0.144) / 0.033, (vc + wcur * 0.144) / 0.033))
        if decel and t >= t_zero:
            vc = math.copysign(max(abs(vc) - wc.A_LIN * DT, 0.0), v) if v else 0.0
            wcur = math.copysign(max(abs(wcur) - wc.A_ANG * DT, 0.0), w) if w else 0.0
        x += vc * math.cos(th) * DT
        y += vc * math.sin(th) * DT
        th = math.atan2(math.sin(th + wcur * DT), math.cos(th + wcur * DT))
        t += DT
    return gt, wheels


def _cmds(v, w, t_kill, t_end, t_last=None, zero_after=True, t0=0.0):
    t_last = t_kill - 0.003 if t_last is None else t_last
    act, obs, t = [], [], t0
    while t <= t_last:
        act.append((round(t, 6), v, w, 'input', round(t, 6)))
        obs.append((round(t + 0.003, 6), v, w))
        t += 0.05
    last_in = act[-1][0]
    if zero_after:
        tz = last_in + wc.T_WD + 0.001
        while tz <= t_end:
            act.append((round(tz, 6), 0.0, 0.0, 'timeout' if not any(a[3] == 'timeout' for a in act) else 'repeat',
                        last_in))
            tz += 0.1
    return act, obs


@pytest.mark.parametrize('v,w', [(0.2, 0.0), (0.0, 1.0), (0.0, -1.0), (0.15, 0.0), (0.0, 0.5)])
def test_ideal_watchdog_stop_passes_every_check(v, w):
    t_kill, t_end = 3.0, 8.0
    act, obs = _cmds(v, w, t_kill, t_end)
    t_zero = next(a[0] for a in act if a[3] == 'timeout')
    gt, wheels = _plant(v, w, t_kill, t_end, t_zero=t_zero)
    m = wc.stop_metrics(gt, wheels, act, obs, t_kill, t_end)
    checks = wc.evaluate_watchdog_stop(m, v, w)
    assert [c['id'] for c in checks if not c['pass']] == [], [c for c in checks if not c['pass']]
    # residual after the zero equals the kinematic braking distance v^2 / 2a within one sample of discretisation
    assert m['residual_after_zero'][0] == pytest.approx(v * v / (2 * wc.A_LIN), abs=0.005)
    assert m['residual_after_zero'][1] == pytest.approx(w * w / (2 * wc.A_ANG), abs=0.03)


def test_held_command_without_zero_fails():
    """The pre-Task-6.1 plant: no watchdog output, the robot keeps the last command."""
    v, w, t_kill, t_end = 0.0, 0.5, 3.0, 8.0
    act, obs = _cmds(v, w, t_kill, t_end, zero_after=False)
    gt, wheels = _plant(v, w, t_kill, t_end, decel=False)
    m = wc.stop_metrics(gt, wheels, act, obs, t_kill, t_end)
    failed = {c['id'] for c in wc.evaluate_watchdog_stop(m, v, w) if not c['pass']}
    assert {'P2', 'P3', 'P5', 'P6', 'P7', 'P9', 'P11'} <= failed
    control = wc.evaluate_no_watchdog_control(dict(m, t_zero=None), v, w)
    assert all(c['pass'] for c in control)


def test_late_zero_fails_detection_and_kill_bounds():
    v, w, t_kill, t_end = 0.2, 0.0, 3.0, 8.0
    act, obs = _cmds(v, w, t_kill, t_end)
    late = [(a[0] + 0.2, *a[1:]) if a[3] != 'input' else a for a in act]
    t_zero = next(a[0] for a in late if a[3] == 'timeout')
    gt, wheels = _plant(v, w, t_kill, t_end, t_zero=t_zero)
    m = wc.stop_metrics(gt, wheels, late, obs, t_kill, t_end)
    failed = {c['id'] for c in wc.evaluate_watchdog_stop(m, v, w) if not c['pass']}
    assert {'P3', 'P4', 'P5'} <= failed


def test_nonzero_after_zero_is_reported():
    v, w, t_kill, t_end = 0.2, 0.0, 3.0, 8.0
    act, obs = _cmds(v, w, t_kill, t_end)
    t_zero = next(a[0] for a in act if a[3] == 'timeout')
    act.append((t_zero + 1.0, 0.1, 0.0, 'input', t_zero + 1.0))
    gt, wheels = _plant(v, w, t_kill, t_end, t_zero=t_zero)
    m = wc.stop_metrics(gt, wheels, sorted(act), obs, t_kill, t_end)
    assert m['nonzero_after_zero'] == 1
    assert not next(c for c in wc.evaluate_watchdog_stop(m, v, w) if c['id'] == 'P10')['pass']


def test_motion_validity_rejects_a_plant_that_did_not_move():
    v, w, t_kill, t_end = 0.2, 0.0, 3.0, 8.0
    act, obs = _cmds(v, w, t_kill, t_end)
    gt, wheels = _plant(0.0, 0.0, t_kill, t_end)
    m = wc.stop_metrics(gt, wheels, act, obs, t_kill, t_end)
    assert not next(c for c in wc.evaluate_watchdog_stop(m, v, w) if c['id'] == 'P1')['pass']


def test_gt_rates_and_first_still():
    gt = [(i * 0.01, 0.1 * i * 0.01, 0.0, 0.5 * i * 0.01) for i in range(101)]
    rates = wc.gt_rates(gt, 0.1)
    assert all(r[1] == pytest.approx(0.1) and r[2] == pytest.approx(0.5) for r in rates)
    s = [(0, 1), (1, 0), (2, 1), (3, 0), (4, 0)]
    assert wc.first_still(s, 0, lambda x: x[1] == 0) == 3
    assert wc.first_still(s[:3], 0, lambda x: x[1] == 0) is None


def test_brake_bounds_and_smoother_bound_values():
    lin, ang = wc.brake_bounds(0.2, 1.0)
    assert lin == pytest.approx(1.5 * 0.02 + 0.01) and ang == pytest.approx(1.5 * 0.25 + 0.02)
    assert wc.brake_time(0.15, 0.5) == pytest.approx(0.15 + 0.25)
    assert wc.smoother_zero_bound(0.15, 0.0) == pytest.approx(0.05 + 0.5 + 0.3 + 0.1)


def test_resume_and_goal_actuator_checks():
    gt, _ = _plant(0.0, 0.5, 10.0, 3.0, decel=False)
    assert wc.resume_metrics(gt, 0.0, 3.0, 0.0, 0.5) == pytest.approx(0.1, abs=0.02)
    ok = {'nonzero_during_goal': 50, 'timeouts_during_goal': 0, 'last_cmd_after_result': [9.0, 0.0, 0.0, 'timeout'],
          'nonzero_after_quiet': 0}
    assert all(c['pass'] for c in wc.evaluate_actuator_goal(ok))
    bad = dict(ok, timeouts_during_goal=1)
    assert [c['id'] for c in wc.evaluate_actuator_goal(bad) if not c['pass']] == ['N2']
