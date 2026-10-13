"""Pure-logic tests for the Task 5 A/B evaluation (no simulator)."""

import copy
import math

from rar_sim_bringup import wheel_separation_ab as ab


def _phase(cmd, rho, disp=0.01, v=None):
    v = cmd[0] if v is None else v
    w = cmd[1] * rho
    return {'cmd': list(cmd), 'gt_v': v, 'gt_w': w, 'imu_wz': w, 'rho': rho if cmd[1] else None,
            'd_odom_gt': abs(cmd[1]) * 8 * (1 - rho) if cmd[1] else 0.0, 'gt_disp': disp,
            'settle_s': 0.2, 'rest_m': 1e-4, 'rest_rad': 1e-6}


def _run(rho, tag):
    phases = {name: _phase((v, w), rho) for name, v, w, _ in ab.PHASES}
    return {'run_id': tag, 'phases': phases, 'stationary': {'acc_mean': [0.057, 0.0, 9.8], 'acc_norm': 9.8},
            'shutdown_ok': True, 'log_errors': 0, 'error': None}


def _set(rho, n=4):
    return [_run(rho, 'r%d' % i) for i in range(n)]


def test_predicted_outcome_passes():
    checks = ab.evaluate(_set(ab.RHO_A), _set(1.0))
    assert all(c['pass'] for c in checks), [c for c in checks if not c['pass']]


def test_candidate_without_improvement_fails_primary():
    checks = {c['name']: c for c in ab.evaluate(_set(ab.RHO_A), _set(ab.RHO_A))}
    assert not checks['P1_B_rho_within_tol_all_runs_both_signs']['pass']
    assert not checks['P4_B_bias_at_most_0.2x_A']['pass']


def test_reference_that_misses_prediction_is_flagged():
    checks = {c['name']: c for c in ab.evaluate(_set(1.0), _set(1.0))}
    assert not checks['R1_A_reproduces_0.287_over_0.288']['pass']


def test_asymmetric_rotation_signs_fail_symmetry():
    b = _set(1.0)
    b[0]['phases']['rot_neg'] = _phase((0.0, -0.5), 1.002)
    checks = {c['name']: c for c in ab.evaluate(_set(ab.RHO_A), b)}
    assert not checks['P3_B_rotation_sign_symmetry']['pass']


def test_translation_regression_detected():
    b = _set(1.0)
    for r in b:
        r['phases']['straight']['gt_v'] = 0.0985
    checks = {c['name']: c for c in ab.evaluate(_set(ab.RHO_A), b)}
    assert not checks['G1a_translational_speed_unchanged']['pass']


def test_too_few_runs_fail_and_unclean_shutdown_fails():
    checks = {c['name']: c for c in ab.evaluate(_set(ab.RHO_A, 2), _set(1.0, 2))}
    assert not checks['repetitions']['pass']
    b = _set(1.0)
    b[1]['shutdown_ok'] = False
    checks = {c['name']: c for c in ab.evaluate(_set(ab.RHO_A), b)}
    assert not checks['G7_clean_logs_and_shutdown']['pass']


def test_empty_configuration_does_not_crash():
    assert not ab.evaluate([], _set(1.0))[0]['pass']


def test_unwrapped_change_across_the_pi_boundary():
    # yaw increasing by 0.2 rad per sample from 3.0: wraps once; total change must be 0.8, not -5.48
    t = [i * 0.1 for i in range(5)]
    yaw = [math.atan2(math.sin(3.0 + 0.2 * i), math.cos(3.0 + 0.2 * i)) for i in range(5)]
    samples = [(ti, 0.0, 0.0, y) for ti, y in zip(t, yaw)]
    assert abs(ab.unwrapped_change(samples, 0.0, 0.4) - 0.8) < 1e-9


def test_reduce_phase_recovers_rate_ratio():
    # synthetic constant-rate rotation at 0.5 * rho, GT sampled at 50 Hz, odometry reporting the command
    rho, t0, t1, t_end = ab.RHO_A, 0.0, 8.0, 9.5
    gt = [(i * 0.02, 0.0, 0.0, math.atan2(math.sin(0.5 * rho * i * 0.02), math.cos(0.5 * rho * i * 0.02)))
          for i in range(int(t1 / 0.02) + 1)]
    gt += [(t1 + 0.02 * k, 0.0, 0.0, math.atan2(math.sin(0.5 * rho * t1), math.cos(0.5 * rho * t1))) for k in range(1, 76)]
    odom = [(i * 0.036, 0.0, 0.0, math.atan2(math.sin(0.5 * i * 0.036), math.cos(0.5 * i * 0.036)), 0.0, 0.5)
            for i in range(int(t1 / 0.036) + 1)]
    imu = [(i * 0.005, 0.0, 0.0, 0.5 * rho) for i in range(int(t_end / 0.005))]
    m = ab.reduce_phase((0.0, 0.5), (t0, t1, t1, t_end), gt, odom, imu)
    assert abs(m['rho'] - rho) < 1e-6
    assert abs(m['imu_wz'] - 0.5 * rho) < 1e-9
    assert abs(m['d_odom_gt'] - 0.5 * 8 * (1 - rho)) < 5e-3
    copy.deepcopy(m)


def test_exploratory_stamp_lag_gate_allows_exactly_one_physics_step():
    from rar_sim_bringup.criteria import stamp_lag_ok
    assert stamp_lag_ok({'lag_min': -0.003, 'lag_max': 0.003}, 0.01)        # observed 1-step case
    assert not stamp_lag_ok({'lag_min': -0.006, 'lag_max': 0.003}, 0.01)    # two steps ahead still fails
    assert not stamp_lag_ok({'lag_min': 0.0, 'lag_max': 0.02}, 0.01)        # max-lag limit unchanged
