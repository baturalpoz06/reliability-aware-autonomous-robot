"""Task 12A benchmark stop classification (benchmark_scoring.py): permanent faults, false stops, recovery, missing data."""

import json
import pathlib

import pytest

from rar_sim_bringup import benchmark_scoring as bs

DT = 0.05                     # smoother / limiter period (20 Hz)
V = 0.13                      # cruise demand (m/s), as in b09


def ts(t0, t1, dt=DT):
    n = int(round((t1 - t0) / dt))
    return [round(t0 + i * dt, 6) for i in range(n)]


def stream(t0, t1, zero_spans=(), drop_spans=(), v=V):
    """(t, v, w) samples; zero inside zero_spans, missing inside drop_spans."""
    out = []
    for t in ts(t0, t1):
        if any(a <= t < b for a, b in drop_spans):
            continue
        z = any(a <= t < b for a, b in zero_spans)
        out.append((t, 0.0 if z else v, 0.0))
    return out


def rec(arm='proposed', t0=0.0, t1=60.0, lim_zero=(), out_zero=None, faults=(), demand_drop=(), lim_drop=(),
        out_drop=(), cm=()):
    out_zero = lim_zero if out_zero is None else out_zero
    return bs.RunRecord(arm=arm, t_start=t0, t_end=t1, demand=stream(t0, t1, drop_spans=demand_drop),
                        output=stream(t0, t1, zero_spans=out_zero, drop_spans=out_drop),
                        limited=stream(t0, t1, zero_spans=lim_zero, drop_spans=lim_drop) if arm == 'proposed' else None,
                        faults=faults, cm_active=cm)


def test_clean_run_has_no_halts_and_full_healthy_exposure_in_both_arms():
    for arm in bs.ARMS:
        s = bs.score(rec(arm))
        assert s.evaluable and s.episodes == []
        assert s.healthy_s == pytest.approx(60.0) and s.healthy_observed_s == pytest.approx(60.0)
        assert s.summary()['false_stops_per_min'] == 0.0


def test_permanent_component_loss_stop_is_intended_not_false():
    # b09 pattern: supervisor killed for good at 10 s; limiter zero (DECISION_STALE) from 10.25 s to the end.
    s = bs.score(rec(lim_zero=[(10.25, 60.0)], faults=[bs.FaultEvent('supervisor', 'stop', 10.0, None)]))
    assert s.windows == [(10.0, 60.0, 'supervisor', 'stop')]
    assert [e.cls for e in s.episodes] == ['intended_stop']
    assert s.count('false_stop') == 0 and s.episodes[0].overrun_s == 0.0
    assert s.healthy_s == pytest.approx(10.0)


def test_permanent_window_does_not_reopen_on_proposed_arm_decisions():
    # The r3 rule reopened the clean span 1 s after an in-flight NORMAL decision (b09: 1.04 s after the kill).
    # Windows here depend only on the injection schedule; the same faults give the same windows in both arms.
    f = [bs.FaultEvent('supervisor', 'stop', 10.0, None)]
    a = bs.score(rec('proposed', lim_zero=[(10.25, 60.0)], faults=f))
    b = bs.score(rec('baseline', faults=f))
    assert a.windows == b.windows and a.healthy_s == b.healthy_s
    old_rule_end = 10.0 + 0.04 + 1.0
    late = [e for e in a.episodes if e.end > old_rule_end]
    assert late and all(e.cls == 'intended_stop' for e in late)


def test_short_enforcement_zero_in_healthy_operation_is_a_false_stop():
    # b05 pattern: 2 limiter-zero samples (~50 ms) while the supervisor said NORMAL.
    s = bs.score(rec(lim_zero=[(20.0, 20.1)]))
    assert [e.cls for e in s.episodes] == ['false_stop']
    e = s.episodes[0]
    assert e.samples == 2 and e.duration_s == pytest.approx(0.05)
    assert s.summary()['false_stops_per_min'] == pytest.approx(1.0)


def test_recovery_period_stop_is_intended_and_later_stop_is_false():
    f = [bs.FaultEvent('odom', 'stop', 10.0, 15.0)]       # cleared at 15 s -> window to 20 s (allowance 5 s)
    s = bs.score(rec(lim_zero=[(10.3, 17.0), (25.0, 25.5)], faults=f))
    assert [e.cls for e in s.episodes] == ['intended_stop', 'false_stop']
    assert s.episodes[0].overrun_s == 0.0
    assert s.healthy_s == pytest.approx(50.0)


def test_slow_recovery_beyond_allowance_is_overrun_not_false_stop():
    f = [bs.FaultEvent('lidar', 'stop', 10.0, 15.0)]
    s = bs.score(rec(lim_zero=[(10.3, 22.0)], faults=f))
    assert [e.cls for e in s.episodes] == ['intended_stop']
    assert s.episodes[0].overrun_s == pytest.approx(21.95 - 20.0)
    assert s.summary()['intended_overrun_s'] == pytest.approx(1.95)


def test_stop_during_degrade_only_fault_is_over_response():
    f = [bs.FaultEvent('imu', 'degrade', 10.0, 20.0)]
    s = bs.score(rec(lim_zero=[(12.0, 13.0)], faults=f))
    assert [e.cls for e in s.episodes] == ['over_response']
    assert s.count('false_stop') == 0


def test_missing_demand_observations_make_false_stops_not_evaluable():
    s = bs.score(rec(demand_drop=[(5.0, 15.0)]))                  # 10 of 60 s unobserved
    assert not s.evaluable and 'observed' in s.reason
    assert s.healthy_observed_s == pytest.approx(50.0, abs=0.1)
    sm = s.summary()
    assert sm['false_stops_per_min'] is None and sm['healthy_halts_per_min'] is None


def test_small_gap_stays_evaluable_but_is_excluded_from_exposure():
    s = bs.score(rec(demand_drop=[(5.0, 7.0)]))
    assert s.evaluable and s.healthy_observed_s == pytest.approx(58.0, abs=0.1)


def test_limiter_gap_with_demand_is_unobserved_in_health_but_expected_after_limiter_kill():
    healthy_gap = bs.score(rec(lim_drop=[(30.0, 31.0)], out_zero=[]))
    assert healthy_gap.unobserved and healthy_gap.healthy_observed_s < healthy_gap.healthy_s
    f = [bs.FaultEvent('limiter', 'stop', 30.0, None)]
    killed = bs.score(rec(lim_drop=[(30.0, 60.0)], out_drop=[(30.05, 60.0)], faults=f))
    assert killed.unobserved == [] and killed.evaluable
    assert [e.cls for e in killed.episodes] == ['intended_stop']    # absent limiter output = enforcement stop


def test_absent_final_command_counts_as_halt():
    s = bs.score(rec('baseline', out_drop=[(20.0, 21.0)]))
    assert [(e.cls, e.cause) for e in s.episodes] == [('unattributed_halt', 'other')]


def test_collision_monitor_stop_has_the_same_class_in_both_arms():
    for arm in bs.ARMS:
        s = bs.score(rec(arm, out_zero=[(40.0, 41.0)], cm=[(39.9, 41.1)]))
        assert [e.cls for e in s.episodes] == ['cm_stop'], arm
        assert s.count('false_stop') == 0


def test_baseline_false_stop_count_is_structural_zero():
    sm = bs.score(rec('baseline')).summary()
    assert sm['false_stop_count'] == 0 and sm['false_stop_structural_zero'] is True


def test_no_demand_or_full_window_coverage_is_not_evaluable():
    r = bs.RunRecord('baseline', 0.0, 10.0, demand=[], output=[])
    assert not bs.score(r).evaluable
    s = bs.score(rec(faults=[bs.FaultEvent('odom', 'stop', 0.0, None)], lim_zero=[(0.2, 60.0)]))
    assert not s.evaluable and 'no healthy exposure' in s.reason


def test_input_validation():
    with pytest.raises(ValueError):
        bs.RunRecord('baseline', 0.0, 1.0, demand=[], output=[], limited=[])
    with pytest.raises(ValueError):
        bs.RunRecord('proposed', 0.0, 1.0, demand=[], output=[])
    with pytest.raises(ValueError):
        bs.FaultEvent('imu', 'warn', 0.0)
    with pytest.raises(ValueError):
        bs.FaultEvent('imu', 'stop', 5.0, 4.0)


B09 = pathlib.Path(__file__).resolve().parents[3] / 'results' / 'task11b_2' / 'live' / 'b09'


@pytest.mark.skipif(not (B09 / 'series.json').exists(), reason='frozen b09 evidence not present')
def test_b09_replay_permanent_supervisor_kill_gives_no_false_stops():
    """Read-only replay of frozen b09 evidence: the r3 scorer reported 17 'unexpected' limiter zeros, all after the
    permanent supervisor kill; with schedule-derived windows they are intended stops."""
    rec_ = json.loads((B09 / 'series.json').read_text())['rec']
    ev = {}
    for line in (B09 / 'events.jsonl').read_text().splitlines():
        e = json.loads(line)
        ev.setdefault(e['name'], []).append(e)
    tw = {k: [(r[0], r[2], r[3]) for r in rec_[k]] for k in ('smoothed', 'limited', 'cmd_vel')}
    kills = {e['target']: e['wall'] for e in ev['kill_sent']}
    faults = [bs.FaultEvent('monitor', 'stop', kills['monitor'], ev['restart_normal'][0]['wall']),
              bs.FaultEvent('supervisor', 'stop', kills['supervisor'], None)]
    r = bs.RunRecord('proposed', ev['goal1_goal_accepted'][0]['wall'], ev['goal2_goal_result'][0]['wall'],
                     demand=tw['smoothed'], output=tw['cmd_vel'], limited=tw['limited'], faults=faults)
    s = bs.score(r)
    assert s.count('false_stop') == 0
    assert s.count('intended_stop') >= 2
    assert s.evaluable
    # The flaw being corrected: closing the supervisor window 1.04 s after the kill turns its stops into false stops.
    early = [faults[0], bs.FaultEvent('supervisor', 'stop', kills['supervisor'], kills['supervisor'] + 1.04)]
    old = bs.score(bs.RunRecord('proposed', r.t_start, r.t_end, demand=r.demand, output=r.output,
                                limited=r.limited, faults=early), {'recovery_allowance_s': 0.0})
    assert old.count('false_stop') >= 1
