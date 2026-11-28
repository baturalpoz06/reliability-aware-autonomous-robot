"""Task 10B: yaw-rate consistency core (pure Python; synthetic 200 Hz IMU / 27.8 Hz odometry streams, no ROS)."""

import math
import random

import pytest

from rar_sim_bringup import sensor_consistency as sc

IMU_DT, ODOM_DT = 0.005, 0.036


def stream(c, t0, t1, w_imu, w_odom, noise=2e-4, seed=1, eval_dt=0.05, healthy=lambda t: (True, True)):
    """Feed IMU and odometry samples in stamp order, evaluating every eval_dt. w_*(t) give the yaw rates."""
    rng = random.Random(seed)
    events = []
    k = int(round(t0 / IMU_DT))
    while k * IMU_DT < t1 + 1e-9:
        events.append((round(k * IMU_DT, 6), 0, 'imu'))
        k += 1
    k = int(math.ceil(t0 / ODOM_DT))
    while k * ODOM_DT < t1 + 1e-9:
        events.append((round(k * ODOM_DT, 6), 1, 'odom'))
        k += 1
    k = int(math.ceil(t0 / eval_dt))
    while k * eval_dt < t1 + 1e-9:
        events.append((round(k * eval_dt, 6), 2, 'eval'))
        k += 1
    out = []
    for t, _, kind in sorted(events):
        if kind == 'imu':
            c.add_imu(t, w_imu(t) + rng.gauss(0.0, noise))
        elif kind == 'odom':
            c.add_odom(t, w_odom(t))
        else:
            ih, oh = healthy(t)
            out.append((t, c.evaluate(t, ih, oh, [] if ih and oh else ['INPUT_TEST'])))
    return out


def first(out, state, after=-1.0):
    return next((t for t, s in out if s.state == state and t >= after), None)


def const(v):
    return lambda t: v


def test_config_validation():
    with pytest.raises(ValueError):
        sc.ConsistencyConfig(tolerance_rad_s=0.03, clear_tolerance_rad_s=0.05)
    with pytest.raises(ValueError):
        sc.ConsistencyConfig(persist_on_s=0.0)


def test_startup_is_unavailable_until_enough_consistent_evidence():
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 3.0, const(0.5), const(0.5))
    assert out[0][1].state == sc.UNAVAILABLE
    t_ok = first(out, sc.CONSISTENT)
    assert t_ok is not None and 1.0 + 0.5 <= t_ok <= 1.0 + 0.5 + 2 * ODOM_DT + 0.05 + 1e-9
    assert all(s.state != sc.SUSPECT for _, s in out)
    final = out[-1][1]
    assert abs(final.residual) < 1e-3 and final.residuals_used > 40 and final.residuals_rejected == 0


def test_normal_agreement_while_turning_including_noise():
    """Rotation profile with a step; the gyro noise (sigma 2e-4) is far below the 0.05 rad/s tolerance."""
    c = sc.YawRateConsistency()
    w = lambda t: 0.5 if 2.0 <= t < 5.0 else 0.0              # noqa: E731
    out = stream(c, 1.0, 7.0, w, w)
    assert first(out, sc.SUSPECT) is None
    assert out[-1][1].state == sc.CONSISTENT


@pytest.mark.parametrize('bias', [0.06, 0.1, 0.3])
def test_persistent_imu_bias_detected_with_bounded_latency_and_recovers(bias):
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 8.0, lambda t: 0.4 + (bias if 3.0 <= t < 5.0 else 0.0), const(0.4))
    t_s = first(out, sc.SUSPECT, 3.0)
    assert t_s is not None and 3.0 + 0.5 <= t_s <= 3.0 + 0.5 + 2 * ODOM_DT + 0.05 + 1e-9
    s = next(st for t, st in out if t == t_s)
    assert s.reasons == [sc.R_RESIDUAL_HIGH] and s.residual == pytest.approx(bias, abs=0.01)
    t_c = first(out, sc.CONSISTENT, 5.0)
    assert t_c is not None and 5.0 + 0.5 <= t_c <= 5.0 + 0.5 + 2 * ODOM_DT + 0.05 + 1e-9
    assert first(out, sc.SUSPECT) == t_s                     # no SUSPECT before the fault


def test_bias_below_tolerance_is_not_detected():
    """Documented limit: a 0.02 rad/s bias is inside the 0.05 rad/s tolerance and stays CONSISTENT."""
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 6.0, lambda t: 0.02 if t >= 2.0 else 0.0, const(0.0))
    assert first(out, sc.SUSPECT) is None and out[-1][1].state == sc.CONSISTENT
    assert out[-1][1].residual == pytest.approx(0.02, abs=0.002)   # the bias is visible, just below tolerance


def test_persistent_odometry_offset_is_detected_but_not_attributed():
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 5.0, const(0.3), lambda t: 0.3 - (0.1 if t >= 2.0 else 0.0))
    t_s = first(out, sc.SUSPECT, 2.0)
    assert t_s is not None and t_s <= 2.0 + 0.5 + 2 * ODOM_DT + 0.05 + 1e-9
    s = next(st for t, st in out if t == t_s)
    assert s.residual > 0 and s.reasons == [sc.R_RESIDUAL_HIGH]   # the residual says "disagree", not "which one"


def test_short_spikes_do_not_raise_suspect():
    c = sc.YawRateConsistency()
    spike_imu = lambda t: 5.0 if abs(t - 2.5) < 1e-9 else 0.0             # noqa: E731  one 5 rad/s IMU sample
    spike_odom = lambda t: 1.0 if 3.5 <= t < 3.5 + ODOM_DT else 0.0        # noqa: E731  one 1 rad/s odom sample
    out = stream(c, 1.0, 5.0, spike_imu, spike_odom)
    assert first(out, sc.SUSPECT) is None
    assert max(s.max_abs_residual or 0 for _, s in out) > 0.5            # the spikes were seen, just not persistent


def test_disagreement_just_shorter_than_persistence_is_ignored():
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 5.0, lambda t: 0.2 if 2.0 <= t < 2.4 else 0.0, const(0.0))
    assert first(out, sc.SUSPECT) is None and out[-1][1].state == sc.CONSISTENT
    assert max(s.max_abs_residual or 0 for _, s in out) > 0.15        # the 0.4 s disagreement was measured


def test_hysteresis_band_holds_the_decision():
    """|r| between clear (0.03) and tolerance (0.05) neither raises nor clears SUSPECT."""
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 6.0, lambda t: 0.1 if 2.0 <= t < 3.0 else (0.04 if t >= 3.0 else 0.0), const(0.0))
    t_s = first(out, sc.SUSPECT, 2.0)
    assert t_s is not None and first(out, sc.CONSISTENT, t_s) is None and out[-1][1].state == sc.SUSPECT


def test_timestamp_alignment_waits_for_imu_coverage():
    """An odometry sample arriving before the IMU samples of its interval is held, not compared early."""
    c = sc.YawRateConsistency()
    for k in range(0, 21):
        c.add_imu(1.0 + k * IMU_DT, 0.5)                    # IMU up to t = 1.1
    c.add_odom(1.036, 0.5)
    c.add_odom(1.2, 0.5)                                     # interval (1.036, 1.2] is not covered by IMU yet
    assert c.used == 0 and len(c.pending_odom) == 1
    for k in range(21, 42):
        c.add_imu(1.0 + k * IMU_DT, 0.5)                    # now up to t = 1.205
    assert c.used == 1 and c.last_residual.n_imu == 33 and abs(c.last_residual.r) < 1e-12


def test_lag_parameter_shifts_the_imu_window():
    """Odometry delayed by 0.1 s against the IMU. Without compensation the residual is ~0.5 rad/s for the ~0.1 s of
    delay (about 3 odometry intervals); with lag_s = 0.1 at most the one interval containing the step is affected."""
    def residuals(lag):
        c = sc.YawRateConsistency(sc.ConsistencyConfig(lag_s=lag))
        seen = []
        orig = c._decide
        c._decide = lambda res, dt: (seen.append(res.r), orig(res, dt))
        stream(c, 1.0, 4.0, lambda t: 0.5 if t >= 2.0 else 0.0, lambda t: 0.5 if t >= 2.1 else 0.0, noise=0.0)
        return seen
    plain, comp = residuals(0.0), residuals(0.1)
    assert sum(1 for r in plain if abs(r) > 0.1) >= 2
    assert sum(1 for r in comp if abs(r) > 0.1) <= 1
    assert len(plain) > 50 and len(comp) > 50


def test_unhealthy_input_makes_it_unavailable_and_discards_evidence():
    c = sc.YawRateConsistency()
    bias = lambda t: 0.2 if t >= 2.0 else 0.0                # noqa: E731
    healthy = lambda t: (not (2.2 <= t < 2.8), True)         # noqa: E731  IMU not HEALTHY in Task 10A
    out = stream(c, 1.0, 5.0, bias, const(0.0), healthy=healthy)
    during = [s for t, s in out if 2.2 <= t < 2.8]
    assert during and all(s.state == sc.UNAVAILABLE and s.reasons == ['INPUT_TEST'] for s in during)
    t_s = first(out, sc.SUSPECT)
    assert t_s is not None and t_s >= 2.8 + 0.5 - 1e-9     # evidence from before the input fault did not count


def test_insufficient_evidence_cases():
    c = sc.YawRateConsistency()
    for k in range(5):                                       # odometry only, no IMU: nothing is compared
        c.add_odom(1.0 + k * ODOM_DT, 0.0)
    st = c.evaluate(1.2, True, True)
    assert st.state == sc.UNAVAILABLE and st.reasons == [sc.R_NO_RESIDUAL]
    c = sc.YawRateConsistency()
    stream(c, 1.0, 2.0, const(0.0), const(0.0))
    st = c.evaluate(2.0 + 0.6, True, True)                   # no residual for > 0.5 s (streams stopped)
    assert st.state == sc.UNAVAILABLE and st.reasons[0] == sc.R_NO_RECENT
    c = sc.YawRateConsistency()
    c.add_imu(1.0, 0.0)
    c.add_odom(1.0, 0.0)
    c.add_imu(1.3, 0.0)
    c.add_odom(1.3, 0.0)                                     # 0.3 s odometry gap > max_interval 0.2 s
    assert c.used == 0 and c.rejected == 1 and c.last_reject == 'ODOM_INTERVAL_TOO_LONG'
    c = sc.YawRateConsistency()
    for t in (1.0, 1.036):
        c.add_odom(t, 0.0)
    c.add_imu(1.036, 0.0)                                    # one IMU sample in the interval < min 2
    assert c.rejected == 1 and c.last_reject == sc.R_IMU_SPARSE


def test_clock_discontinuity_resets_evidence():
    c = sc.YawRateConsistency()
    stream(c, 10.0, 12.0, const(0.0), const(0.0))
    assert c.evaluate(12.0, True, True).state == sc.CONSISTENT
    c.add_imu(1.0, 0.0)                                      # stamps went backwards (world reset)
    st = c.evaluate(1.0, True, True)
    assert st.state == sc.UNAVAILABLE and sc.R_STAMP_BACK in st.reasons and c.used == 0
    c.reset(sc.R_RESET)                                      # explicit reset from the monitor's clock events
    assert c.evaluate(1.0, True, True).reasons[0] == sc.R_RESET


def test_frozen_imu_value_is_suspect_even_at_rest():
    c = sc.YawRateConsistency()
    out = stream(c, 1.0, 3.0, const(0.0), const(0.0))
    assert out[-1][1].state == sc.CONSISTENT
    for k in range(1, 60):                                   # stuck-at: bit-identical value, fresh stamps
        c.add_imu(3.0 + k * IMU_DT, 0.000123)
        if k % 7 == 0:
            c.add_odom(3.0 + k * IMU_DT, 0.0)
    st = c.evaluate(3.3, True, True)
    assert st.state == sc.SUSPECT and st.reasons == [sc.R_IMU_FROZEN]
    disabled = sc.YawRateConsistency(sc.ConsistencyConfig(imu_frozen_count=0))
    for k in range(60):
        disabled.add_imu(1.0 + k * IMU_DT, 0.0)
    assert disabled.evaluate(1.3, True, True).reasons != [sc.R_IMU_FROZEN]


def test_stuck_imu_while_turning_is_detected_by_the_residual():
    """Stuck at the pre-turn value (0) while the wheels report 0.5 rad/s: residual -0.5 rad/s (frozen check off)."""
    c = sc.YawRateConsistency(sc.ConsistencyConfig(imu_frozen_count=0))
    out = stream(c, 1.0, 5.0, const(0.0), lambda t: 0.5 if t >= 2.0 else 0.0, noise=0.0)
    t_s = first(out, sc.SUSPECT, 2.0)
    assert t_s is not None and t_s <= 2.0 + 0.5 + 2 * ODOM_DT + 0.05 + 1e-9


def test_duplicate_odometry_stamp_is_ignored():
    c = sc.YawRateConsistency()
    for k in range(20):
        c.add_imu(1.0 + k * IMU_DT, 0.0)
    c.add_odom(1.0, 0.0)
    c.add_odom(1.036, 0.0)
    used = c.used
    c.add_odom(1.036, 0.7)
    assert c.used == used and c.rejected == 0
