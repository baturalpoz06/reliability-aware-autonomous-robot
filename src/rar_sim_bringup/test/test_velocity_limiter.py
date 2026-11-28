"""Task 11B: velocity-limiter core (pure Python, deterministic; no ROS)."""

import math
import random

import pytest

from rar_sim_bringup import velocity_limiter as vl

T = 100.0
ENV = {vl.NORMAL: (0.15, 0.5), vl.DEGRADED: (0.075, 0.25), vl.RECOVERY_PENDING: (0.075, 0.25),
       vl.STOP_REQUIRED: (0.0, 0.0)}
A_V, A_W, P = 0.5, 1.0, 0.05          # Nav2 velocity_smoother max_accel and its 20 Hz period
DV, DW = A_V * P, A_W * P             # largest upward step per command in recovery: 0.025 m/s, 0.05 rad/s


def dec(state, t=T, v=None, w=None, stop=None):
    v0, w0 = ENV[state]
    return vl.Decision(state, v0 if v is None else v, w0 if w is None else w,
                       (state == vl.STOP_REQUIRED) if stop is None else stop, t)


def lim(state=vl.NORMAL, **kw):
    x = vl.VelocityLimiter()
    assert x.receive(dec(state, **kw), T) == 'accepted'
    return x


def cmd(x, v, w, now=T + 0.05):
    lin, ang, f, r = x.limit((v, 0.0, 0.0), (0.0, 0.0, w), now)
    return lin[0], ang[2], f, r


# ---- scaling --------------------------------------------------------------------------------------------------------

def test_normal_passes_commands_within_the_existing_limits_unchanged():
    x = lim()
    assert cmd(x, 0.1, 0.3) == (0.1, 0.3, 1.0, vl.R_OK)
    assert cmd(x, 0.0, -0.5) == (0.0, -0.5, 1.0, vl.R_OK)       # rotation in place, either direction
    assert cmd(x, 0.0, 0.0) == (0.0, 0.0, 1.0, vl.R_OK)
    assert not x.recovering


def test_degraded_scales_both_components_by_one_factor_and_keeps_curvature():
    x = lim(vl.DEGRADED)
    v, w, f, r = cmd(x, 0.1, 0.4)                             # w is the binding bound: f = 0.25 / 0.4
    assert f == pytest.approx(0.625) and v == pytest.approx(0.0625) and w == pytest.approx(0.25) and r == vl.DEGRADED
    assert v / w == pytest.approx(0.1 / 0.4)
    v, w, f, _ = cmd(x, 0.15, 0.05)                           # v binding
    assert v == pytest.approx(0.075) and w == pytest.approx(0.025)
    v, w, _, _ = cmd(x, 0.0, 0.5)                             # rotation in place: only the angular bound applies
    assert (v, w) == (0.0, pytest.approx(0.25))


def test_reverse_and_negative_rotation_keep_their_sign():
    x = lim(vl.DEGRADED)
    v, w, f, _ = cmd(x, -0.15, -0.5)                          # factor min(0.075/0.15, 0.25/0.5) = 0.5
    assert f == pytest.approx(0.5) and v == pytest.approx(-0.075) and w == pytest.approx(-0.25)


def test_negative_control_output_never_exceeds_input_or_envelope():
    rng = random.Random(11)
    for state in ENV:
        x = lim(state)
        vmax, wmax = ENV[state]
        for _ in range(2000):
            lin = tuple(rng.uniform(-1, 1) for _ in range(3))
            ang = tuple(rng.uniform(-3, 3) for _ in range(3))
            olin, oang, f, _ = x.limit(lin, ang, T + 0.1)
            assert 0.0 <= f <= 1.0
            for a, b in zip(olin + oang, lin + ang):
                assert abs(a) <= abs(b) + 1e-12 and (a == 0.0 or math.copysign(1, a) == math.copysign(1, b))
            assert math.hypot(*olin[:2], olin[2]) <= vmax + 1e-9 and math.sqrt(sum(a * a for a in oang)) <= wmax + 1e-9


def test_supervisor_cannot_raise_the_envelope():
    x = lim(vl.NORMAL, v=5.0, w=9.0)                          # inflated / malformed values in a valid message
    assert cmd(x, 1.0, 0.0)[0] == pytest.approx(0.15)
    x = lim(vl.RECOVERY_PENDING, v=0.15, w=0.5, stop=False)   # recovery never gets the NORMAL envelope
    assert cmd(x, 0.15, 0.0)[0] == pytest.approx(0.075)


# ---- zero conditions ------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('state,stop,reason', [(vl.STOP_REQUIRED, True, vl.R_STOP),
                                               (vl.RECOVERY_PENDING, True, vl.R_RECOVERY_STOP)])
def test_stop_and_recovery_after_stop_give_zero(state, stop, reason):
    x = lim(state, stop=stop)
    assert cmd(x, 0.1, 0.5) == (0.0, 0.0, 0.0, reason)


def test_stop_required_wins_even_with_a_nonzero_envelope_in_the_message():
    x = lim(vl.STOP_REQUIRED, v=0.15, w=0.5, stop=False)
    assert cmd(x, 0.1, 0.5)[:3] == (0.0, 0.0, 0.0)


def test_no_decision_gives_zero():
    assert cmd(vl.VelocityLimiter(), 0.1, 0.5) == (0.0, 0.0, 0.0, vl.R_NO_DECISION)


def test_stale_decision_gives_zero_after_the_timeout():
    x = lim()
    assert cmd(x, 0.1, 0.0, now=T + 0.25)[0] == 0.1          # boundary: still fresh at exactly 0.25 s
    assert cmd(x, 0.1, 0.0, now=T + 0.2501) == (0.0, 0.0, 0.0, vl.R_STALE)


def test_old_decision_received_now_is_stale():
    """Decision time (supervisor's monotonic clock) 0.4 s old, delivered just now: stale despite the fresh receipt."""
    x = vl.VelocityLimiter()
    x.receive(dec(vl.NORMAL, t=T - 0.4), T)
    assert cmd(x, 0.1, 0.0, now=T) == (0.0, 0.0, 0.0, vl.R_STALE)


def test_duplicate_and_out_of_order_decisions_do_not_refresh():
    x = lim()
    assert x.receive(dec(vl.NORMAL, t=T), T + 0.2) == 'duplicate'
    assert x.receive(dec(vl.NORMAL, t=T - 0.1), T + 0.2) == 'out_of_order'
    assert cmd(x, 0.1, 0.0, now=T + 0.3)[3] == vl.R_STALE


def test_out_of_order_old_normal_cannot_override_a_newer_stop():
    x = lim(vl.STOP_REQUIRED, t=T)
    assert x.receive(dec(vl.NORMAL, t=T - 0.05), T + 0.01) == 'out_of_order'
    assert cmd(x, 0.1, 0.0, now=T + 0.02)[0] == 0.0


@pytest.mark.parametrize('kv,problem', [
    ({}, 'MISSING_OR_UNPARSABLE_KEY'),
    ({'state': 'NORMAL', 'v_max_mps': 'x', 'w_max_radps': '0.5', 'decision_wall_s': '1', 'stop_required': 'false'},
     'MISSING_OR_UNPARSABLE_KEY'),
    ({'state': 'FAST', 'v_max_mps': '1', 'w_max_radps': '0.5', 'decision_wall_s': '1', 'stop_required': 'false'},
     'UNKNOWN_STATE'),
    ({'state': 'NORMAL', 'v_max_mps': 'nan', 'w_max_radps': '0.5', 'decision_wall_s': '1', 'stop_required': 'false'},
     'BAD_NUMBER'),
    ({'state': 'NORMAL', 'v_max_mps': '-1', 'w_max_radps': '0.5', 'decision_wall_s': '1', 'stop_required': 'false'},
     'BAD_NUMBER'),
    ({'state': 'NORMAL', 'v_max_mps': '0.1', 'w_max_radps': '0.5', 'decision_wall_s': '1', 'stop_required': 'yes'},
     'BAD_STOP_FLAG'),
])
def test_malformed_decisions_are_rejected_and_force_zero(kv, problem):
    d, p = vl.parse_decision(kv)
    assert d is None and p == problem
    x = lim()
    assert x.receive(d, T + 0.01, p) == 'malformed'
    assert cmd(x, 0.1, 0.0, now=T + 0.02) == (0.0, 0.0, 0.0, vl.R_MALFORMED)


def test_malformed_message_does_not_reset_the_ordering_memory():
    """Review M2: after a malformed message, a late NORMAL older than the newest accepted STOP must stay ignored."""
    x = lim(vl.STOP_REQUIRED, t=T)
    x.receive(None, T + 0.01, 'UNKNOWN_STATE')
    assert x.receive(dec(vl.NORMAL, t=T - 0.05), T + 0.02) == 'out_of_order'
    assert cmd(x, 0.1, 0.0, now=T + 0.03)[:3] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('n,zero', [(0, True), (1, False), (2, True), (5, True)])
def test_more_than_one_decision_publisher_forces_zero(n, zero):
    x = lim()
    x.set_publisher_count(n)
    out = cmd(x, 0.1, 0.0)
    assert (out[:3] == (0.0, 0.0, 0.0)) == zero
    if n > 1:
        assert out[3] == vl.R_PUBLISHERS


def test_decision_time_in_the_future_is_malformed():
    x = vl.VelocityLimiter()
    assert x.receive(dec(vl.NORMAL, t=T + 1.0), T) == 'malformed'
    assert cmd(x, 0.1, 0.0, now=T)[3] == vl.R_MALFORMED


def test_parse_valid_decision():
    d, p = vl.parse_decision({'state': 'DEGRADED', 'v_max_mps': '0.0750', 'w_max_radps': '0.2500',
                              'decision_wall_s': '123.4500', 'stop_required': 'false', 'extra': 'ignored'})
    assert p == vl.R_OK and d == vl.Decision('DEGRADED', 0.075, 0.25, False, 123.45)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_commands_are_rejected(bad):
    x = lim()
    assert x.limit((bad, 0.0, 0.0), (0.0, 0.0, 0.1), T + 0.01) == ((0.0,) * 3, (0.0,) * 3, 0.0, vl.R_NONFINITE)
    assert x.limit((0.1, 0.0, 0.0), (0.0, 0.0, bad), T + 0.01)[3] == vl.R_NONFINITE


# ---- zero from the decision itself (no new command needed) ----------------------------------------------------------

def moving():
    x = lim()
    assert cmd(x, 0.1, 0.5, now=T + 0.01) == (0.1, 0.5, 1.0, vl.R_OK)
    return x


@pytest.mark.parametrize('event', ['stop', 'recovery_stop', 'malformed', 'future', 'publishers'])
def test_restrictive_decision_requires_exactly_one_zero_without_a_command(event):
    x = moving()
    t = T + 0.02
    if event == 'stop':
        x.receive(dec(vl.STOP_REQUIRED, t=t), t)
    elif event == 'recovery_stop':
        x.receive(dec(vl.RECOVERY_PENDING, t=t, stop=True), t)
    elif event == 'malformed':
        x.receive(None, t, 'UNKNOWN_STATE')
    elif event == 'future':
        x.receive(dec(vl.NORMAL, t=t + 1.0), t)
    else:
        x.set_publisher_count(2)
    assert x.must_stop(t)
    x.note_zero(t)
    assert not x.moving and not x.must_stop(t) and not x.must_stop(t + 0.05)    # one zero, no repetition
    assert x.counts['stop_zeros'] == 1


def test_stale_decision_requires_one_zero_from_the_timer():
    x = moving()
    assert not x.must_stop(T + 0.25)
    assert x.must_stop(T + 0.26)
    x.note_zero(T + 0.26)
    assert not x.must_stop(T + 0.31)


def test_no_zero_needed_when_not_moving_or_envelope_nonzero():
    x = lim()
    x.receive(dec(vl.STOP_REQUIRED, t=T + 0.01), T + 0.01)
    assert not x.must_stop(T + 0.01)                          # never moved
    x = moving()
    x.receive(dec(vl.DEGRADED, t=T + 0.02), T + 0.02)
    assert not x.must_stop(T + 0.02)                          # the next command is reduced; nothing is replayed


# ---- Task 11B.1: rate-bounded upward release ------------------------------------------------------------------------

def stopped_then(state=vl.NORMAL, stop=None):
    """Moving at (0.1, 0.5), STOP at T+0.02 with its zero sent, then `state` at T+0.1. Commands from T+0.12."""
    x = moving()
    x.receive(dec(vl.STOP_REQUIRED, t=T + 0.02), T + 0.02)
    assert x.must_stop(T + 0.02)
    x.note_zero(T + 0.02)
    x.receive(dec(state, t=T + 0.1, stop=stop), T + 0.1)
    assert x.recovering
    return x


def ramp(x, v, w, n, t0=T + 0.12):
    """n commands at 20 Hz from t0; the decision is refreshed (same content) 5 ms before each so it stays fresh."""
    out = []
    for k in range(n):
        t = t0 + P * k
        d = x.decision
        x.receive(vl.Decision(d.state, d.v_max, d.w_max, d.stop_required, t - 0.005), t - 0.005)
        out.append(cmd(x, v, w, now=t))
    return out


def test_stop_then_normal_releases_at_the_smoother_rate():
    x = stopped_then()
    out = ramp(x, 0.1, 0.5, 12)
    # w binds: the k-th command gives factor 0.1 k (0.05 rad/s per 0.05 s = 1.0 rad/s^2; v 0.01 k <= 0.025 k)
    for k, (v, w, f, r) in enumerate(out[:9], 1):
        assert (v, w, f) == (pytest.approx(0.01 * k), pytest.approx(0.05 * k), pytest.approx(0.1 * k))
        assert r == vl.R_RAMP and v / w == pytest.approx(0.2)                    # along the input
    assert out[9:] == [(0.1, 0.5, 1.0, vl.R_OK)] * 3                            # caught up after 10 commands
    assert not x.recovering and x.counts['recovered'] == 1
    prev = (0.0, 0.0)
    for v, w, _, _ in out:
        assert v - prev[0] <= DV + 1e-9 and w - prev[1] <= DW + 1e-9
        prev = (v, w)


def test_degraded_then_normal_releases_from_the_degraded_output():
    x = moving()
    x.receive(dec(vl.DEGRADED, t=T + 0.02), T + 0.02)
    assert cmd(x, 0.1, 0.5, now=T + 0.05)[:2] == (pytest.approx(0.05), pytest.approx(0.25))   # immediate reduction
    assert not x.recovering
    x.receive(dec(vl.NORMAL, t=T + 0.08), T + 0.08)
    assert x.recovering
    out = ramp(x, 0.1, 0.5, 6, t0=T + 0.10)
    for k, (v, w, _, r) in enumerate(out[:4], 1):                               # 0.30, 0.35, 0.40, 0.45 rad/s
        assert w == pytest.approx(0.25 + DW * k) and v == pytest.approx(w / 5) and r == vl.R_RAMP
    assert out[4:] == [(0.1, 0.5, 1.0, vl.R_OK)] * 2


def test_stop_then_degraded_releases_up_to_the_degraded_envelope_only():
    x = stopped_then(vl.RECOVERY_PENDING, stop=False)
    out = ramp(x, 0.1, 0.5, 7)
    for k, (v, w, _, r) in enumerate(out[:4], 1):
        assert w == pytest.approx(DW * k) and r == vl.R_RAMP
    assert [o[:2] for o in out[4:]] == [(pytest.approx(0.05), pytest.approx(0.25))] * 3
    assert out[-1][3] == vl.RECOVERY_PENDING and not x.recovering


def test_pure_rotation_release():
    x = stopped_then()
    out = ramp(x, 0.0, -0.5, 11)
    for k, (v, w, _, _) in enumerate(out[:9], 1):
        assert v == 0.0 and w == pytest.approx(-DW * k)
    assert out[-1] == (0.0, -0.5, 1.0, vl.R_OK)


def test_reverse_release_keeps_sign():
    x = stopped_then()
    v, w, _, r = ramp(x, -0.1, -0.5, 1)[0]
    assert (v, w) == (pytest.approx(-0.01), pytest.approx(-0.05)) and r == vl.R_RAMP


def test_linear_reversal_gets_no_credit_from_current_speed():
    x = stopped_then()
    out = ramp(x, 0.1, 0.0, 2)
    assert out[-1][0] == pytest.approx(2 * DV)                                   # +0.05 m/s
    v, w, _, r = ramp(x, -0.1, 0.0, 1, t0=T + 0.22)[0]
    assert v == pytest.approx(-DV) and w == 0.0 and r == vl.R_RAMP              # -0.025, not -0.075


def test_angular_reversal_gets_no_credit_from_current_speed():
    x = stopped_then()
    assert ramp(x, 0.0, 0.5, 3)[-1][1] == pytest.approx(3 * DW)
    assert ramp(x, 0.0, -0.5, 1, t0=T + 0.27)[0][1] == pytest.approx(-DW)


def test_component_zero_only_binds_the_nonzero_component():
    x = stopped_then()
    out = ramp(x, 0.1, 0.0, 5)                                                   # linear only: 0.025 per command
    assert [o[0] for o in out[:3]] == [pytest.approx(DV * k) for k in (1, 2, 3)]
    assert all(o[1] == 0.0 for o in out)
    assert out[3:] == [(0.1, 0.0, 1.0, vl.R_OK)] * 2


def test_zero_command_during_release_re_anchors_at_zero():
    x = stopped_then()
    ramp(x, 0.1, 0.5, 5)                                                         # w = 0.25
    assert ramp(x, 0.0, 0.0, 1, t0=T + 0.37)[0][:2] == (0.0, 0.0)
    assert x.recovering and not x.moving
    assert ramp(x, 0.1, 0.5, 1, t0=T + 0.42)[0][:2] == (pytest.approx(0.01), pytest.approx(0.05))


def test_nonfinite_command_restarts_the_release_from_zero():
    x = moving()
    assert x.limit((math.nan, 0.0, 0.0), (0.0, 0.0, 0.5), T + 0.02)[3] == vl.R_NONFINITE
    assert x.prev_env == (0.0, 0.0) and not x.moving
    assert cmd(x, 0.1, 0.5, now=T + 0.07) == (pytest.approx(0.01), pytest.approx(0.05), pytest.approx(0.1), vl.R_RAMP)
    assert x.recovering


@pytest.mark.parametrize('fault', ['stale', 'publishers', 'malformed'])
def test_trust_loss_then_fresh_normal_releases_from_zero(fault):
    x = moving()
    t = T + 0.3
    if fault == 'stale':
        assert x.must_stop(t)
    elif fault == 'publishers':
        t = T + 0.1
        x.set_publisher_count(0)
        assert x.must_stop(t)
    else:
        x.receive(None, t, 'BAD_NUMBER')
        assert x.must_stop(t)
    x.note_zero(t)
    x.set_publisher_count(1)
    x.receive(dec(vl.NORMAL, t=t + 0.03), t + 0.03)
    assert cmd(x, 0.1, 0.5, now=t + 0.05)[:2] == (pytest.approx(0.01), pytest.approx(0.05))


def test_gap_credit_is_one_period_and_long_gap_re_anchors_at_zero():
    x = stopped_then()
    ramp(x, 0.1, 0.5, 3)                                                         # w = 0.15 at T+0.22
    x.receive(dec(vl.NORMAL, t=T + 0.40), T + 0.40)
    assert cmd(x, 0.1, 0.5, now=T + 0.42)[1] == pytest.approx(0.20)             # 0.2 s gap earns 0.05 s only
    x.receive(dec(vl.NORMAL, t=T + 1.00), T + 1.00)
    g = x.counts['gap_reanchors']
    assert cmd(x, 0.1, 0.5, now=T + 1.02)[1] == pytest.approx(DW)               # 0.6 s gap: anchor zero
    assert x.counts['gap_reanchors'] == g + 1


def test_same_interval_is_never_credited_twice():
    x = stopped_then()
    assert cmd(x, 0.1, 0.5, now=T + 0.12)[1] == pytest.approx(0.05)
    assert cmd(x, 0.1, 0.5, now=T + 0.12)[1] == pytest.approx(0.05)             # same instant: no growth
    assert cmd(x, 0.1, 0.5, now=T + 0.11)[1] == pytest.approx(0.05)             # clock behind: no growth
    assert cmd(x, 0.1, 0.5, now=T + 0.12)[1] == pytest.approx(0.05)             # [0.11, 0.12] was already used
    ws = [cmd(x, 0.1, 0.5, now=T + 0.12 + 0.01 * k)[1] for k in range(1, 6)]   # 100 Hz: 0.01 rad/s each
    assert ws == [pytest.approx(0.05 + 0.01 * k) for k in range(1, 6)]


def test_timer_zero_consumes_the_credit_interval():
    x = moving()
    x.set_publisher_count(2)
    assert x.must_stop(T + 0.03)
    x.note_zero(T + 0.03)
    x.set_publisher_count(1)
    assert cmd(x, 0.1, 0.5, now=T + 0.04)[1] == pytest.approx(0.01)             # 0.01 s since the zero


def test_restrictive_reevaluation_during_release_is_immediate():
    x = stopped_then()
    ramp(x, 0.1, 0.5, 8)                                                         # w = 0.40 at T+0.47
    x.receive(dec(vl.DEGRADED, t=T + 0.49), T + 0.49)
    assert cmd(x, 0.1, 0.5, now=T + 0.50)[:2] == (pytest.approx(0.05), pytest.approx(0.25))
    x.receive(dec(vl.NORMAL, t=T + 0.53), T + 0.53)
    assert x.recovering
    assert cmd(x, 0.1, 0.5, now=T + 0.55)[1] == pytest.approx(0.30)             # re-anchored at the reduced output
    x.receive(dec(vl.STOP_REQUIRED, t=T + 0.56), T + 0.56)
    assert x.must_stop(T + 0.56)
    assert cmd(x, 0.1, 0.5, now=T + 0.57) == (0.0, 0.0, 0.0, vl.R_STOP)


def test_release_is_never_faster_than_the_bound_under_random_sequences():
    """Random decisions (incl. malformed and stale gaps), commands (incl. reversals, 3-D, zeros) and spacing."""
    rng = random.Random(1101)
    cfg = vl.LimiterConfig()
    checked = 0
    for _ in range(40):
        x, t = vl.VelocityLimiter(), T
        for _ in range(400):
            t += rng.choice([0.0, 0.01, 0.05, 0.05, 0.05, 0.07, 0.2, 0.4])
            if rng.random() < 0.3:
                if rng.random() < 0.05:
                    x.receive(None, t, 'BAD_NUMBER')
                else:
                    s = rng.choice([vl.NORMAL, vl.NORMAL, vl.DEGRADED, vl.STOP_REQUIRED, vl.RECOVERY_PENDING])
                    x.receive(dec(s, t=t, stop=(s == vl.STOP_REQUIRED) or (rng.random() < 0.3)), t)
            if rng.random() < 0.1 and x.must_stop(t):
                x.note_zero(t)
            lin = tuple(rng.choice([0.0, rng.uniform(-0.2, 0.2)]) for _ in range(3))
            ang = tuple(rng.choice([0.0, rng.uniform(-0.7, 0.7)]) for _ in range(3))
            pe, rec = x.prev_env, x.recovering
            env = x.envelope(t)
            plin, pang, pt = x.prev_lin, x.prev_ang, x.prev_t
            olin, oang, f, _ = x.limit(lin, ang, t)
            assert 0.0 <= f <= 1.0
            assert vl._norm(olin) <= env[0] + 1e-9 and vl._norm(oang) <= env[1] + 1e-9
            for a, b in zip(olin + oang, lin + ang):
                assert abs(a) <= abs(b) + 1e-12 and (a == 0.0 or math.copysign(1, a) == math.copysign(1, b))
            if rec or (pe is not None and (env[0] > pe[0] or env[1] > pe[1])):
                checked += 1
                gap = pt is None or t - pt > cfg.recovery_gap_s
                credit = P if gap else min(max(0.0, t - pt), P)
                for o, i, p, a in ((olin, lin, plin, A_V), (oang, ang, pang, A_W)):
                    n = vl._norm(i)
                    if n > 0:
                        base = 0.0 if gap else max(0.0, sum(u * q for u, q in zip(p, i)) / n)
                        assert vl._norm(o) <= base + a * credit + 1e-9
    assert checked > 500                                      # the recovery bound was actually exercised


def test_state_sequence_normal_degraded_stop_recovery_normal():
    x = vl.VelocityLimiter()
    out = []
    seq = [(vl.NORMAL, False), (vl.DEGRADED, False), (vl.STOP_REQUIRED, True), (vl.RECOVERY_PENDING, True),
           (vl.NORMAL, False), (vl.RECOVERY_PENDING, False)]
    for k, (s, stop) in enumerate(seq):
        t = T + 0.1 * k
        x.receive(dec(s, t=t, stop=stop), t)
        out.append(cmd(x, 0.1, 0.5, now=t + 0.01)[:2])
    assert out[0] == (0.1, 0.5)
    assert out[1] == (pytest.approx(0.05), pytest.approx(0.25))                  # reduction: immediate
    assert out[2] == (0.0, 0.0) and out[3] == (0.0, 0.0)
    assert out[4] == (pytest.approx(0.01), pytest.approx(0.05))                  # release: one 0.05 s step
    assert out[5] == (pytest.approx(0.02), pytest.approx(0.10))                  # within DEGRADED, still bounded
    out = ramp(x, 0.1, 0.5, 4, t0=T + 0.56)
    assert out[-1][:2] == (pytest.approx(0.05), pytest.approx(0.25)) and not x.recovering
    x.receive(dec(vl.NORMAL, t=T + 0.75), T + 0.75)
    assert cmd(x, 0.1, 0.5, now=T + 0.76)[:2] == (pytest.approx(0.06), pytest.approx(0.30))


def test_config_validation():
    with pytest.raises(ValueError):
        vl.LimiterConfig(decision_timeout_s=0)
    with pytest.raises(ValueError):
        vl.LimiterConfig(decision_timeout_s=float('inf'))
    with pytest.raises(ValueError):
        vl.LimiterConfig(v_degraded=0.2)
    for bad in ({'recovery_accel_v': 0.6}, {'recovery_accel_w': 1.5}, {'recovery_credit_s': 0.1},
                {'recovery_accel_v': 0.0}, {'recovery_accel_w': float('nan')}, {'recovery_gap_s': 0.0},
                {'recovery_gap_s': float('inf')}, {'recovery_credit_s': -0.01}):
        with pytest.raises(ValueError):
            vl.LimiterConfig(**bad)
    c = vl.LimiterConfig()
    assert (c.recovery_accel_v, c.recovery_accel_w, c.recovery_credit_s) == (0.5, 1.0, 0.05)
    assert (c.v_normal, c.w_normal, c.v_degraded, c.w_degraded) == (0.15, 0.5, 0.075, 0.25)


# ---- ReceptionClock: DDS reception stamps (CLOCK_REALTIME) across realtime steps (b05 false stop) -----------------

OFF = 1_795_592_177_382_600_000


def _rc(samples):
    c = vl.ReceptionClock()
    for m, off in samples:
        c.sample(m, round(m * 1e9) + off)
    return c


def test_reception_clock_without_a_step_equals_the_plain_conversion():
    rng = random.Random(7)
    c = vl.ReceptionClock()
    for i in range(500):
        now = 100.0 + 0.01 * i
        real_now = round(now * 1e9) + OFF
        recv = real_now - rng.randint(-2_000_000, 600_000_000)
        expect = now - max(0.0, (real_now - recv) * 1e-9)
        got = c.reception(recv, now, real_now)
        assert got == pytest.approx(expect, abs=1e-6) or (recv > real_now + 1_000_000 and got == -math.inf)
    assert c.steps == 0 and vl.ReceptionClock().reception(None, 7.0, OFF) == 7.0


@pytest.mark.parametrize('step', [3.0102, 2.89, 0.2, -2.93])
def test_reception_before_or_after_a_step_keeps_its_true_age(step):
    s = round(step * 1e9)
    pre = _rc([(10.000, OFF), (10.050, OFF)])                       # last sample before the step: 10.050
    rx_true = 10.0990                                               # received under the old offset, then the step
    got = pre.reception(round(rx_true * 1e9) + OFF, 10.100, round(10.100 * 1e9) + OFF + s)
    assert got == pytest.approx(rx_true, abs=1e-6) and pre.steps == 1
    post = _rc([(10.000, OFF), (10.050, OFF)])
    rx_true = 10.0995                                               # received under the new offset
    got = post.reception(round(rx_true * 1e9) + OFF + s, 10.100, round(10.100 * 1e9) + OFF + s)
    if step > 0:
        assert got == pytest.approx(rx_true, abs=1e-6)
    else:                                                           # ambiguous after a backward step: never younger
        assert got <= rx_true + 1e-6


def test_reception_clock_ambiguity_and_inconsistency_fail_closed():
    c = _rc([(10.0, OFF)])
    # no history across a step that is shorter than the gap: the older candidate is returned
    got = c.reception(round(10.95 * 1e9) + OFF, 11.0, round(11.0 * 1e9) + OFF + 300_000_000)
    assert got == pytest.approx(10.95 - 0.3, abs=1e-6)
    # a stamp later than now under every known offset: the reception time is unknown -> -inf (stale)
    c = _rc([(10.0, OFF)])
    assert c.reception(round(10.2 * 1e9) + OFF, 10.05, round(10.05 * 1e9) + OFF) == -math.inf
