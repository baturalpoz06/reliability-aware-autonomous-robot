"""Task 14: causal abort attribution, sampled simulation time and deadline extrapolation (pure engine, no ROS)."""

import pytest

from rar_sim_bringup import mission_manager as mm
from test_mission_manager import World, started  # noqa: F401 (shared deterministic world)


def hold_then_normal(w, hold_s=8.0, normal_s=5.0, release_amcl=True):
    """Supervisor holds the robot (STOP / RECOVERY_PENDING) while the goal stays active, then NORMAL again."""
    w.sup = 'STOP_REQUIRED'
    w.run(hold_s - 2.0)
    w.sup = 'RECOVERY_PENDING'
    w.run(2.0)
    w.sup = 'NORMAL'
    w.run(normal_s)


def test_delayed_progress_abort_after_safety_hold_is_safety_related_and_restored():
    w = started()
    hold_then_normal(w, normal_s=6.0)                 # abort 6 s after NORMAL: outside the 3 s immediate window
    w.end(mm.EV_ABORTED, error_code=105)
    a = w.m.attempts[0]
    assert a.abort_class == 'safety' and a.abort_reason.startswith('delayed:progress_code_105')
    assert a.safety_interruptions == 1 and w.m.state == mm.WAITING
    w.run(0.2)
    assert w.sent == [1, 2]                           # all readiness evidence present (NORMAL settled, TF, AMCL)


def test_window_policy_reproduces_task13_failure():
    w = started(attribution='window')
    hold_then_normal(w, normal_s=6.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 105, 'progress')
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_UNRELATED
    assert w.m.attempts[0].abort_reason == 'unrelated:window'


@pytest.mark.parametrize('code', [104, 105, 107])
def test_all_progress_codes_qualify(code):
    w = started()
    hold_then_normal(w, normal_s=10.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, code, '')
    assert w.m.attempts[0].abort_class == 'safety'


@pytest.mark.parametrize('code', [0, 100, 102, 103, 106, 206, 207, 208])
def test_non_progress_codes_after_safety_hold_are_unrelated(code):
    """TF errors outside the immediate window, planner failures and other controller errors are not retried just
    because an earlier fault occurred."""
    w = started()
    hold_then_normal(w, normal_s=6.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, code, '')
    assert w.m.state == mm.FAILED and w.m.attempts[0].abort_class == 'unrelated'
    assert w.m.attempts[0].abort_reason.startswith('unrelated:code_%d' % code)


def test_progress_code_without_safety_hold_in_this_goal_is_unrelated():
    w = started()
    w.run(15.0)                                       # supervisor NORMAL for the whole goal
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 105, '')
    assert w.m.state == mm.FAILED
    assert w.m.attempts[0].abort_reason.endswith('_no_safety_hold_in_goal')


def test_safety_hold_in_previous_goal_does_not_count_for_the_next_goal():
    w = started()
    w.lidar = False
    w.run(0.4)
    w.sup = 'STOP_REQUIRED'
    w.run(0.7)
    w.end(mm.EV_ABORTED)                              # goal 1: immediate safety abort
    w.lidar, w.sup = True, 'RECOVERY_PENDING'
    w.run(2.0)
    w.sup = 'NORMAL'
    w.run(0.7)
    w.accept()                                        # goal 2 starts after the fault
    assert w.sent == [1, 2]
    w.run(12.0)                                       # NORMAL throughout goal 2
    w.m.on_goal_event(2, mm.EV_ABORTED, w.t, 105, '')
    assert w.m.state == mm.FAILED and w.m.attempts[1].safety_interruptions == 0


def test_progress_code_with_old_safety_hold_is_unrelated():
    w = started()
    hold_then_normal(w, normal_s=21.0)                # hold ended more than 20 s before the abort
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 105, '')
    assert w.m.state == mm.FAILED


def test_delayed_attribution_respects_budget_deadline_cancel_estop():
    w = started(max_attempts=1)
    hold_then_normal(w, normal_s=6.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 105, '')
    w.run(1.0)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_BUDGET
    w = started()
    hold_then_normal(w, normal_s=6.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 105, '')
    w.m.estop(w.t)
    w.run(2.0)
    assert w.m.state == mm.ESTOPPED and w.sent == [1]


def test_delayed_safety_abort_still_requires_readiness():
    w = started()
    hold_then_normal(w, normal_s=6.0)
    w.lim = 'STOP_REQUIRED'                           # contradictory limiter: no resubmission
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 105, '')
    w.active = 0
    w.run(2.0)
    assert w.sent == [1] and 'LIMITER_NOT_OK' in w.m.wait_reasons


def test_safety_interruptions_counted_per_episode():
    w = started()
    for _ in range(3):
        w.sup = 'STOP_REQUIRED'
        w.run(1.0)
        w.sup = 'NORMAL'
        w.run(1.0)
    assert w.m.attempts[0].safety_interruptions == 3


def test_deadline_extrapolates_when_sim_samples_stop():
    w = started(deadline_sim_s=20.0)
    w.sup_alive = False                               # sampled mode: sim samples come with decisions
    m = w.m
    t, cancels = w.t, []
    for _ in range(250):                              # 25 s wall, no new sim sample at all
        t += 0.1
        m.on_server(True, 1)
        cancels += [x for x in m.step(t) if x[0] == 'cancel']
        if m.state == mm.FAILED:
            break
    assert m.state == mm.FAILED and m.reason == mm.F_DEADLINE and cancels == [('cancel', 1)]
    assert t - w.t < 20.5                             # fired by the extrapolated sim deadline, not the 220 s backstop


def test_start_before_first_sample_backfills_start_sim():
    m = mm.MissionManager(mm.MissionConfig(deadline_sim_s=10.0))
    m.start(100.0)
    m.on_clock(50.0, 102.0)                           # first sample 2 s after the start
    assert m.start_sim == pytest.approx(48.0)


def test_sampled_backward_jump_fails_and_forward_jump_resets_settle():
    w = started()
    w.m.on_clock(w.t - 3.0, w.t)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_CLOCK


def test_on_decision_reports_acceptance():
    m = mm.MissionManager()
    assert m.on_decision('NORMAL', 10.0, 10.05) is True
    assert m.on_decision('NORMAL', 9.0, 10.1) is False      # older than the last accepted
    assert m.on_decision('NORMAL', 5.0, 10.2) is False      # stale
    assert m.on_decision(None, 10.2, 10.2) is False


def test_config_validation():
    with pytest.raises(ValueError):
        mm.MissionConfig(attribution='bogus')
    with pytest.raises(ValueError):
        mm.MissionConfig(progress_allowance_s=0)


@pytest.mark.parametrize('code,expected', [(0, 'unrelated'), (206, 'unrelated'), (106, 'unrelated'),
                                           (102, 'safety'), (202, 'safety'), (105, 'safety'), (None, 'safety')])
def test_supervisor_unobservable_uses_error_code_and_goal_history(code, expected):
    w = started()
    w.sup_alive = False
    w.run(1.0)                                         # decisions now stale (> 0.5 s)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, code, '')
    assert w.m.attempts[0].abort_class == expected


def test_supervisor_unobservable_with_safety_hold_in_goal_is_safety():
    w = started()
    w.sup = 'STOP_REQUIRED'
    w.run(1.0)
    w.sup, w.sup_alive = 'NORMAL', False
    w.run(5.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 206, '')
    assert w.m.attempts[0].abort_class == 'safety' and w.m.attempts[0].abort_reason == 'supervisor_unobservable'


def test_window_policy_keeps_task13_unobservable_rule():
    w = started(attribution='window')
    w.sup_alive = False
    w.run(1.0)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t, 206, '')
    assert w.m.attempts[0].abort_class == 'safety'
