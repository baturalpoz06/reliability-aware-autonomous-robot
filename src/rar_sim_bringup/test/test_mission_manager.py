"""Task 13: deterministic tests of the fault-aware mission manager engine (no ROS)."""

import pytest

from rar_sim_bringup import mission_manager as mm


class World:
    """Minimal deterministic environment: supervisor/limiter streams, TF, action server, clock (sim == wall)."""

    def __init__(self, policy='fault_aware', **cfg):
        self.m = mm.MissionManager(mm.MissionConfig(policy=policy, **cfg))
        self.t = 100.0
        self.sup = 'NORMAL'
        self.sup_alive = True
        self.lim = 'OK'
        self.lim_alive = True
        self.tf_ok = True
        self.amcl = 50.0                     # map->odom stamp; advances while the LiDAR works
        self.lidar = True
        self.server = True
        self.active = 0                      # active goals on the server
        self.sent = []                       # attempt ids sent
        self.canceled = []
        self.feed()

    def feed(self):
        m, t = self.m, self.t
        m.on_clock(t, t)
        if self.sup_alive:
            m.on_decision(self.sup, t, t)
        if self.lim_alive:
            m.on_limiter(self.lim, t)
        if self.lidar:
            self.amcl = t + 1.0
        m.on_tf(self.tf_ok, t if self.tf_ok else None, self.amcl)
        m.on_server(self.server, self.active)

    def run(self, seconds, dt=0.1):
        for _ in range(int(round(seconds / dt))):
            self.t += dt
            self.feed()
            for kind, aid in self.m.step(self.t):
                if kind == 'send':
                    self.sent.append(aid)
                else:
                    self.canceled.append(aid)

    def accept(self, aid=None):
        aid = aid or self.sent[-1]
        self.active = 1
        self.m.on_goal_event(aid, mm.EV_ACCEPTED, self.t)

    def end(self, event, aid=None, error_code=None):
        aid = aid or self.sent[-1]
        self.active = 0
        self.m.on_goal_event(aid, event, self.t, error_code)


def started(policy='fault_aware', **cfg):
    w = World(policy, **cfg)
    w.run(0.6)                                       # NORMAL settled for > ready_settle_s
    w.m.start(w.t)
    w.run(0.1)
    assert w.sent == [1]
    w.accept()
    assert w.m.state == mm.ACTIVE
    return w


def lidar_fault(w, abort_after=1.1):
    """LiDAR loss: supervisor STOP within 0.35 s, AMCL stops, Nav2 aborts ~1.1 s later."""
    w.lidar = False
    w.run(0.4)
    w.sup = 'STOP_REQUIRED'
    w.run(abort_after - 0.4)
    w.end(mm.EV_ABORTED)


def lidar_restored(w, recovery=2.3):
    w.lidar = True
    w.sup = 'RECOVERY_PENDING'
    w.run(recovery)
    w.sup = 'NORMAL'


def test_normal_mission_success():
    w = started()
    w.run(30)
    w.end(mm.EV_SUCCEEDED)
    assert w.m.state == mm.SUCCEEDED and w.sent == [1]


def test_first_submission_requires_fresh_normal_evidence():
    w = World()
    w.sup = 'STOP_REQUIRED'
    w.feed()
    w.m.start(w.t)
    w.run(2.0)
    assert w.sent == [] and 'SUPERVISOR_NOT_NORMAL' in w.m.wait_reasons
    w.sup = 'NORMAL'
    w.run(0.3)
    assert w.sent == [] and 'NORMAL_NOT_SETTLED' in w.m.wait_reasons       # settle 0.5 s
    w.run(0.4)
    assert w.sent == [1]


def test_temporary_lidar_loss_resubmits_after_positive_evidence():
    w = started()
    lidar_fault(w)
    assert w.m.state == mm.WAITING and w.m.attempts[0].abort_class == 'safety'
    w.run(1.9)                                       # fault still present
    assert w.sent == [1] and 'SUPERVISOR_NOT_NORMAL' in w.m.wait_reasons
    lidar_restored(w)
    assert w.sent == [1]
    w.run(0.3)
    assert w.sent == [1] and 'NORMAL_NOT_SETTLED' in w.m.wait_reasons
    w.run(0.4)
    assert w.sent == [1, 2] and w.m.state == mm.SUBMITTING
    w.accept()
    w.run(20)
    w.end(mm.EV_SUCCEEDED)
    assert w.m.state == mm.SUCCEEDED and w.m.summary()['resubmissions'] == 1


def test_temporary_odom_and_tf_loss_waits_for_tf():
    w = started()
    w.run(0.2)
    w.sup = 'STOP_REQUIRED'
    w.tf_ok = False
    w.run(1.2)
    w.end(mm.EV_ABORTED)
    w.run(3.0)
    w.sup = 'NORMAL'                                  # contradictory: supervisor NORMAL but TF still missing
    w.run(1.0)
    assert w.sent == [1] and 'TF_STALE' in w.m.wait_reasons
    w.tf_ok = True
    w.run(0.2)
    assert w.sent == [1, 2]


def test_failure_to_restore_tf_ends_as_permanent_fault():
    w = started()
    w.sup = 'STOP_REQUIRED'
    w.tf_ok = False
    w.run(1.2)
    w.end(mm.EV_ABORTED)
    w.sup = 'NORMAL'
    w.run(11.0)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_PERMANENT and w.sent == [1]


def test_amcl_must_resume_after_lidar_loss():
    """Supervisor NORMAL and TF lookups fine, but the map->odom stamp never advanced: no resubmission."""
    w = started()
    lidar_fault(w)
    w.sup = 'NORMAL'                                  # contradictory diagnostics: LiDAR still gone
    w.run(2.0)
    assert w.sent == [1] and 'AMCL_NOT_RESUMED' in w.m.wait_reasons
    w.lidar = True
    w.run(0.2)
    assert w.sent == [1, 2]


def test_permanent_sensor_failure_no_retries():
    w = started()
    lidar_fault(w)
    w.run(12.0)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_PERMANENT
    assert w.sent == [1]                              # never resubmitted while the fault persisted
    w.lidar, w.sup = True, 'NORMAL'
    w.run(5.0)
    assert w.sent == [1]                              # terminal: no revival


def test_repeated_intermittent_faults_bounded_by_budget():
    w = started(max_attempts=3)
    for _ in range(2):
        lidar_fault(w)
        lidar_restored(w)
        w.run(0.7)
        w.accept()
        w.run(1.0)
    assert w.sent == [1, 2, 3]
    lidar_fault(w)
    lidar_restored(w)
    w.run(2.0)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_BUDGET and w.sent == [1, 2, 3]


def test_unrelated_nav_abort_is_not_retried():
    w = started()
    w.run(10.0)                                       # supervisor NORMAL throughout
    w.end(mm.EV_ABORTED)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_UNRELATED and w.m.attempts[0].abort_class == 'unrelated'


def test_abort_shortly_after_supervisor_returned_normal_is_safety_related():
    w = started()
    w.sup = 'STOP_REQUIRED'
    w.run(1.0)
    w.sup = 'NORMAL'
    w.run(2.0)                                        # within the 3 s attribution window
    w.end(mm.EV_ABORTED)
    assert w.m.state == mm.WAITING and w.m.attempts[0].abort_class == 'safety'


def test_generic_policy_retries_any_abort_without_waiting_for_recovery():
    w = started(policy='generic')
    lidar_fault(w)                                    # aborted 1.1 s after the first submission
    w.run(1.7)
    assert w.sent == [1] and 'COOLDOWN' in w.m.wait_reasons   # 3 s since the last submission not yet over
    w.run(0.4)
    assert w.sent == [1, 2]                           # fault still present: generic does not care
    assert w.m.obs.decision_state == 'STOP_REQUIRED'


def test_generic_policy_budget_exhaustion_on_permanent_fault():
    w = started(policy='generic', max_attempts=3)
    lidar_fault(w)
    for _ in range(2):
        w.run(3.2)
        w.accept()
        w.run(0.5)
        w.end(mm.EV_ABORTED)
    w.run(3.5)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_BUDGET and w.sent == [1, 2, 3]


def test_none_policy_single_attempt():
    w = started(policy='none')
    lidar_fault(w)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_SINGLE


def test_mission_deadline_expiration_cancels_active_goal():
    w = started(deadline_sim_s=20.0)
    w.run(20.5)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_DEADLINE and w.canceled == [1]


def test_deadline_while_waiting():
    w = started(deadline_sim_s=5.0, max_interruption_s=60.0)
    lidar_fault(w)
    w.run(5.0)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_DEADLINE and w.canceled == []


def test_operator_cancel_during_recovery():
    w = started()
    lidar_fault(w)
    w.run(1.0)
    w.m.cancel(w.t)
    assert w.m.state == mm.CANCELED
    lidar_restored(w)
    w.run(3.0)
    assert w.sent == [1]


def test_operator_cancel_while_active_waits_for_confirmation():
    w = started()
    w.m.cancel(w.t)
    assert w.m.state == mm.CANCELING and w.m.take_pending_cancels() == [('cancel', 1)]
    w.end(mm.EV_CANCELED)
    assert w.m.state == mm.CANCELED


def test_cancel_confirmation_timeout_is_bounded():
    w = started()
    w.m.cancel(w.t)
    w.run(5.5)
    assert w.m.state == mm.CANCELED and w.m.reason == mm.F_CANCEL_TIMEOUT


def test_estop_overrides_pending_cancel_and_never_resubmits():
    w = started()
    w.m.cancel(w.t)
    w.m.estop(w.t)
    w.end(mm.EV_CANCELED)
    assert w.m.state == mm.ESTOPPED
    w.run(5.0)
    assert w.sent == [1]


def test_estop_while_waiting():
    w = started()
    lidar_fault(w)
    w.m.estop(w.t)
    assert w.m.state == mm.ESTOPPED


def test_supervisor_failure_blocks_resubmission_then_permanent():
    w = started()
    lidar_fault(w)
    w.sup_alive = False                               # supervisor killed: decisions stop
    w.lidar = True
    w.run(5.0)
    assert w.sent == [1] and 'SUPERVISOR_STALE' in w.m.wait_reasons
    w.run(6.0)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_PERMANENT


def test_abort_with_supervisor_unobservable_is_safety_related():
    w = started()
    w.sup_alive = False
    w.run(1.0)
    w.end(mm.EV_ABORTED)
    assert w.m.attempts[0].abort_class == 'safety'


def test_limiter_failure_or_contradiction_blocks_resubmission():
    w = started()
    lidar_fault(w)
    lidar_restored(w)
    w.lim = 'DECISION_STALE'                          # contradictory: supervisor NORMAL, limiter not OK
    w.run(2.0)
    assert w.sent == [1] and 'LIMITER_NOT_OK' in w.m.wait_reasons
    w.lim_alive = False
    w.run(1.0)
    assert 'LIMITER_STALE' in w.m.wait_reasons
    w.lim_alive, w.lim = True, 'OK'
    w.run(0.2)
    assert w.sent == [1, 2]


def test_duplicate_goal_prevention():
    w = started()
    lidar_fault(w)
    w.active = 1                                      # a goal is still active on the server (stale or foreign)
    lidar_restored(w)
    w.run(3.0)
    assert w.sent == [1] and 'GOAL_ACTIVE_ON_SERVER' in w.m.wait_reasons
    assert w.m.counters['duplicate_blocks'] > 0
    w.active = 0
    w.run(0.2)
    assert w.sent == [1, 2]


def test_no_status_message_yet_means_no_active_goal_but_own_open_goal_blocks():
    w = World()
    w.run(0.6)
    w.m.on_server(True, None)                         # transient-local status never published: no goal ever existed
    w.m.start(w.t)
    assert 'GOAL_ACTIVE_ON_SERVER' not in w.m.readiness(w.t)
    w.m.on_server(False, None)
    assert 'SERVER_NOT_READY' in w.m.readiness(w.t)
    w.m.on_server(True, None)
    w.m.step(w.t)
    assert w.m.state == mm.SUBMITTING
    w.m.on_server(True, None)                         # status not yet published for our own pending goal
    assert 'GOAL_ACTIVE_ON_SERVER' in w.m.readiness(w.t + 10)


def test_restart_loop_prevention_min_interval():
    w = started(min_resubmit_interval_s=3.0)
    w.run(0.1)
    w.sup = 'STOP_REQUIRED'
    w.run(0.2)
    w.end(mm.EV_ABORTED)
    w.sup = 'NORMAL'                                  # recovers almost at once
    w.run(1.0)
    w.lidar = True
    w.run(1.0)
    assert w.sent == [1] and 'COOLDOWN' in w.m.wait_reasons
    w.run(1.2)
    assert w.sent == [1, 2]
    times = [a.sent_wall for a in w.m.attempts]
    assert times[1] - times[0] >= 3.0 - 1e-6


def test_no_early_recovery_on_disappearing_flag_alone():
    """The fault flag clears (RECOVERY_PENDING) but NORMAL is not yet reached: never resubmit early."""
    w = started()
    lidar_fault(w)
    w.lidar = True
    w.sup = 'RECOVERY_PENDING'
    w.run(5.0)
    assert w.sent == [1]


def test_stale_queued_decisions_are_not_evidence():
    w = started()
    lidar_fault(w)
    w.sup_alive = False
    w.lidar = True
    w.run(3.0)
    for k in range(10):                               # a backlog of old NORMAL decisions delivered now
        w.m.on_decision('NORMAL', w.t - 2.0 + 0.05 * k, w.t)
    w.run(0.1)
    assert w.sent == [1] and w.m.counters['stale_decisions'] >= 10


def test_malformed_telemetry_is_ignored():
    w = started()
    w.m.on_decision(None, w.t, w.t)
    w.m.on_decision('NORMAL', None, w.t)
    w.m.on_limiter('', w.t)
    w.m.on_decision('NORMAL', w.t + 5.0, w.t)          # future stamp
    assert w.m.counters['malformed'] == 4


def test_backward_clock_jump_fails_mission_with_cancel():
    w = started()
    w.m.on_clock(w.t - 5.0, w.t)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_CLOCK
    assert w.m.take_pending_cancels() == [('cancel', 1)]


def test_forward_clock_jump_resets_settle():
    w = started()
    lidar_fault(w)
    lidar_restored(w)
    w.run(0.3)
    w.m.on_clock(w.t + 5.0, w.t)                      # sim jumped 5 s in no wall time
    w.t += 0.1
    w.m.step(w.t)
    assert 'NORMAL_NOT_SETTLED' in w.m.readiness(w.t)
    assert w.m.counters['clock_forward'] == 1


def test_nav2_abort_during_critical_fault_then_sensor_recovery_while_interrupted():
    w = started()
    lidar_fault(w, abort_after=1.2)
    assert w.m.state == mm.WAITING
    lidar_restored(w, recovery=1.2)                   # adaptive recovery (shorter hold) also works
    w.run(0.7)
    assert w.sent == [1, 2]


def test_acceptance_timeout_cancels_late_goal_and_counts_attempt():
    w = started()
    lidar_fault(w)
    lidar_restored(w)
    w.run(0.7)
    assert w.sent == [1, 2]
    w.run(5.2)                                         # no acceptance
    assert w.canceled == [2] and w.m.attempts[1].status == 'timeout'
    assert w.m.attempts[1].end_wall - w.m.attempts[1].sent_wall <= 5.0 + 0.11
    if len(w.m.attempts) > 2:                         # a new attempt only after the cooldown since attempt 2
        assert w.m.attempts[2].sent_wall - w.m.attempts[1].sent_wall >= 3.0 - 1e-6


def test_events_for_terminal_attempts_are_ignored():
    w = started()
    w.end(mm.EV_SUCCEEDED)
    w.m.on_goal_event(1, mm.EV_ABORTED, w.t)
    assert w.m.state == mm.SUCCEEDED and w.m.attempts[0].status == 'succeeded'


def test_external_cancel_is_not_overridden():
    w = started()
    w.end(mm.EV_CANCELED)
    assert w.m.state == mm.FAILED and w.m.reason == mm.F_EXTERNAL_CANCEL


def test_start_only_from_idle_and_config_validation():
    w = started()
    assert not w.m.start(w.t)
    with pytest.raises(ValueError):
        mm.MissionConfig(policy='bogus')
    with pytest.raises(ValueError):
        mm.MissionConfig(max_attempts=0)
    with pytest.raises(ValueError):
        mm.MissionConfig(min_resubmit_interval_s=0)
