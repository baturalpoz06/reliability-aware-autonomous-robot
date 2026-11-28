"""Task 12C.2 harness corrections: schedule decoupled from the navigation result, confirmed gate edges, startup wait.
Deterministic; the pilot replay reads results/task12c_1 read-only (diagnostic, verdicts unchanged)."""

import json
import pathlib

import pytest

from rar_sim_bringup import benchmark_core as bc
from rar_sim_bringup import benchmark_scoring as bs
from rar_sim_bringup import stream_faults as sf


# ----------------------------------------------------------------------------- 1. schedule vs navigation result
def simulate(sid, onset, goal_done_at, accepted=0.0, dt=0.02, expire_at=None):
    """Drive next_action/gate_at like the harness loop; returns (gate edges [(t, mode)], end action, end time, cancels)."""
    t, gate, edges, cancels = accepted, None, [], []
    while True:
        t = round(t + dt, 4)
        done = (goal_done_at is not None and t >= goal_done_at) or bool(cancels and t >= cancels[0] + 0.1)
        if onset is not None and t >= onset:
            mode = sf.gate_at(bc.SCENARIOS[sid]['windows'], t - onset)
            if mode != gate:
                edges.append((round(t - onset, 2), mode))
                gate = mode
        act = bc.next_action(sid, t, accepted, onset if (onset is not None and t >= onset) else None, done,
                             expire_at is not None and t >= expire_at)
        if act == 'cancel' and not cancels:
            cancels.append(t)
        elif act.startswith('end'):
            return edges, act, t, cancels


def test_early_abort_does_not_truncate_a_temporary_fault():
    # pilot R1: Nav2 aborted 1.2 s after onset; the 3 s drop must still be applied in full, no re-sent goal
    edges, act, t_end, cancels = simulate('R1', onset=15.0, goal_done_at=16.2)
    assert edges == [(0.0, 'drop'), (3.0, None)]
    assert act == 'end' and t_end == pytest.approx(15.0 + 3.0 + bc.POST_SCHEDULE_S, abs=0.03) and cancels == []


def test_early_abort_keeps_every_intermittent_window():
    edges, act, t_end, _ = simulate('R3', onset=10.0, goal_done_at=11.2)
    assert edges == [(0.0, 'drop'), (1.0, None), (5.0, 'drop'), (6.0, None), (10.0, 'drop'), (11.0, None)]
    assert t_end == pytest.approx(10.0 + 11.0 + bc.POST_SCHEDULE_S, abs=0.03)


def test_permanent_fault_cancels_an_active_goal_and_holds_the_fault_to_the_end():
    edges, act, t_end, cancels = simulate('R4', onset=10.0, goal_done_at=None)
    assert edges == [(0.0, 'drop')] and cancels == [pytest.approx(25.0, abs=0.03)]
    assert act == 'end' and t_end == pytest.approx(27.0, abs=0.03)
    # aborted early: never cancelled (nothing to cancel), fault still held for the observation period
    edges, act, t_end, cancels = simulate('R4', onset=10.0, goal_done_at=11.1)
    assert cancels == [] and t_end == pytest.approx(27.0, abs=0.03) and edges == [(0.0, 'drop')]


def test_no_onset_outcomes():
    _, act, t_end, _ = simulate('R0', onset=None, goal_done_at=40.0)
    assert act == 'end' and t_end == pytest.approx(40.0, abs=0.03)
    _, act, _, _ = simulate('R1', onset=None, goal_done_at=None, expire_at=40.0)
    assert act == 'end_prefault'
    _, act, _, _ = simulate('R1', onset=None, goal_done_at=5.0)     # goal ended before the trigger: no fault
    assert act == 'end'
    assert bc.next_action('R1', bc.GOAL_TIMEOUT_SIM_S + 1, 0.0, 10.0, False, False) == 'end_timeout'


def test_schedule_end():
    assert bc.schedule_end('R1', 5.0) == 8.0 and bc.schedule_end('R3', 5.0) == 16.0
    assert bc.schedule_end('R4', 5.0) == 20.0 and bc.schedule_end('R0', 5.0) is None


# ----------------------------------------------------------------------------- 2. confirmed gate edges
CLOCK = [(1000.0 + i * 0.05, i * 0.05) for i in range(1200)]       # wall = sim + 1000


def res_with(edges, sid='R1', events=()):
    return {'spec': bc.RunSpec(sid, 'M1', 'baseline', 0).as_dict(), 'events': list(events),
            'relay_counts': {'stream_relay_counts.json': {'edges': edges}}}


def edge(w, mode, grp='lidar'):
    return {'mono': w, 'group': grp, 'mode': mode, 'value': None, 'valid': True}


def test_actual_windows_from_relay_edges_and_truncation_deviation():
    act, src = bc.actual_windows(res_with([edge(1015.9, 'drop'), edge(1017.1, 'pass')]), CLOCK)
    assert src == 'relay_edges' and act == [(pytest.approx(15.9), pytest.approx(17.1), 'drop')]
    dev = bc.schedule_deviation('R1', 15.885, act)['windows'][0]
    assert dev['applied'] and dev['duration_deviation_s'] == pytest.approx(-1.8, abs=0.01)


def test_actual_windows_open_permanent_and_other_group_ignored():
    act, _ = bc.actual_windows(res_with([edge(1010.0, 'drop'), edge(1011.0, 'drop_topic', 'odom')], 'R4'), CLOCK)
    assert act == [(pytest.approx(10.0), None, 'drop')]


def test_actual_windows_fallback_and_missing():
    ev = [{'name': 'gate', 'group': 'lidar', 'mode': 'drop', 'wall': 1010.0},
          {'name': 'gate', 'group': 'lidar', 'mode': None, 'wall': 1013.0}]
    act, src = bc.actual_windows(res_with([], events=ev), CLOCK)
    assert src == 'harness_gate_events' and act == [(pytest.approx(10.0), pytest.approx(13.0), 'drop')]
    act, src = bc.actual_windows(res_with([]), CLOCK)
    assert act == [] and src is None
    dev = bc.schedule_deviation('R3', 10.0, [(10.0, 11.0, 'drop')])
    assert [w['applied'] for w in dev['windows']] == [True, False, False]


def test_leakage_uses_the_confirmed_window_only():
    actual = [(15.9, 17.1)]                                       # truncated pilot R1 window
    after_clear = [17.3, 17.5, 18.0]                              # scans after the confirmed clear: not a leak
    assert bc.masking(after_clear, actual, 'scan')['ok']
    assert not bc.masking([16.5], actual, 'scan')['ok']          # a scan inside the confirmed window is a leak


# ----------------------------------------------------------------------------- 3. startup wait vs interruption
def tw(t0, t1, v=0.13, zero=(), dt=0.05):
    out, t = [], t0
    while t < t1 - 1e-9:
        z = any(a <= t < b for a, b in zero)
        out.append((round(t, 4), 0.0 if z else v, 0.0))
        t += dt
    return out


def classes(s):
    return [(e.cls, round(e.start, 2)) for e in s.episodes]


def test_demand_before_the_first_command_is_startup_wait_in_both_arms():
    for arm in bs.ARMS:
        r = bs.RunRecord(arm, 0.0, 10.0, demand=tw(0.0, 10.0), output=tw(0.08, 10.0),
                         limited=tw(0.0, 10.0) if arm == 'proposed' else None)
        s = bs.score(r)
        assert classes(s) == [('startup_wait', 0.0), ('startup_wait', 0.05)] or classes(s) == [('startup_wait', 0.0)]
        assert s.count('unattributed_halt') == 0 and s.count('false_stop') == 0


def test_observed_zero_at_start_is_still_a_halt():
    s = bs.score(bs.RunRecord('baseline', 0.0, 10.0, demand=tw(0.0, 10.0), output=tw(0.0, 10.0, zero=[(0.0, 0.3)])))
    assert classes(s) == [('unattributed_halt', 0.0)]


def test_observed_limiter_zero_at_start_is_enforcement_not_startup():
    r = bs.RunRecord('proposed', 0.0, 10.0, demand=tw(0.0, 10.0), output=tw(0.4, 10.0),
                     limited=tw(0.0, 10.0, zero=[(0.0, 0.4)]))
    assert bs.score(r).count('false_stop') == 1 and bs.score(r).count('startup_wait') == 0


def test_command_that_stops_after_being_seen_is_a_halt_without_grace():
    out = [x for x in tw(0.0, 10.0) if not (0.2 <= x[0] < 1.0)]     # /cmd_vel absent 0.2-1.0 s after it started
    s = bs.score(bs.RunRecord('baseline', 0.0, 10.0, demand=tw(0.0, 10.0), output=out))
    assert s.count('unattributed_halt') == 1 and s.count('startup_wait') == 0


def test_startup_wait_is_excluded_from_healthy_halts():
    r = bs.RunRecord('baseline', 0.0, 60.0, demand=tw(0.0, 60.0), output=tw(0.1, 60.0))
    sm = bs.score(r).summary()
    assert sm['startup_wait_count'] == 1 and sm['healthy_halts_per_min'] == 0.0


# ----------------------------------------------------------------------------- pilot replay (read-only, diagnostic)
PILOT = pathlib.Path(__file__).resolve().parents[3] / 'results' / 'task12c_1' / 'runs'


def replay(run_id):
    d = PILOT / run_id
    return bc.analyze(json.loads((d / 'result.json').read_text()), json.loads((d / 'series.json').read_text()))


@pytest.mark.skipif(not PILOT.exists(), reason='pilot evidence not present')
def test_pilot_replay_corrected_analysis():
    for rid in ('R0_M1_B_r00', 'R0_M1_P_r00'):
        a = replay(rid)
        assert a['stops']['startup_wait_count'] == 1 and a['stops']['unattributed_halt_count'] == 0, rid
    for rid in ('R1_M1_B_r00', 'R1_M1_P_r00'):
        a = replay(rid)
        assert a['fault_windows_source'] == 'relay_edges' and a['fault_confirmed']
        dev = a['schedule_deviation']['windows'][0]
        assert dev['actual_s'] == pytest.approx(1.2, abs=0.15) and a['fault_ended_before_schedule'], rid
        assert a['masking_ok'] is True, rid                       # the 12C.1 leak flag was a schedule artifact
    for rid in ('R5_M1_B_r00', 'R5_M1_P_r00'):
        a = replay(rid)
        dev = a['schedule_deviation']['windows'][0]
        assert abs(dev['duration_deviation_s']) < 0.1 and not a['fault_ended_before_schedule'] and a['masking_ok'], rid


# ----------------------------------------------------------------------------- Task 12C.6: active goals are not ended
def test_goal_still_active_after_the_schedule_runs_to_its_result():
    # R3 pilot pattern: Nav2 kept navigating through 3 x 1 s drops; it must not be harness-cancelled at +13 s
    edges, act, t_end, cancels = simulate('R3', onset=15.0, goal_done_at=48.0)
    assert len(edges) == 6 and cancels == [] and act == 'end'
    assert t_end == pytest.approx(48.0, abs=0.03)                 # ends at the actual result (> schedule end + 2 s)


def test_successful_navigation_after_temporary_fault_recovery():
    edges, act, t_end, cancels = simulate('R1', onset=15.0, goal_done_at=40.0)
    assert edges == [(0.0, 'drop'), (3.0, None)] and cancels == [] and t_end == pytest.approx(40.0, abs=0.03)


def test_result_shortly_after_schedule_still_gets_the_observation_period():
    _, _, t_end, _ = simulate('R3', onset=10.0, goal_done_at=21.5)    # schedule ends 21.0
    assert t_end == pytest.approx(23.0, abs=0.03)


def test_goal_that_never_finishes_ends_at_the_goal_timeout():
    edges, act, t_end, cancels = simulate('R1', onset=15.0, goal_done_at=None)
    assert act == 'end_timeout' and cancels == [] and len(edges) == 2
    assert t_end == pytest.approx(bc.GOAL_TIMEOUT_SIM_S, abs=0.05)


def test_permanent_cancel_rule_unchanged_and_bounded_if_cancel_never_completes():
    assert bc.next_action('R4', 25.0, 0.0, 10.0, False, False) == 'cancel'
    assert bc.next_action('R4', 26.0, 0.0, 10.0, False, False) == 'cancel'      # harness sends it once
    assert bc.next_action('R4', 27.1, 0.0, 10.0, True, False) == 'end'
    assert bc.next_action('R4', bc.GOAL_TIMEOUT_SIM_S + 1, 0.0, 10.0, False, False) == 'end_timeout'
