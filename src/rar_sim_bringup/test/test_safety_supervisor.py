"""Task 11A: safety-supervisor decision engine (pure Python, deterministic synthetic timing; no ROS, no Gazebo).

The fake monitor publishes one report per 0.05 s of wall time (its real rate) and the supervisor evaluates right after
each one, so latencies below are exact multiples of P. Defaults: diag_timeout 0.5 s, unknown_grace 0.25 s,
consistency_grace 1.0 s, recovery 2.0 s / 20 reports / 1.0 s of simulation time.
"""

import pytest

from rar_sim_bringup import safety_supervisor as ss

P = 0.05
CLEAN = dict(clock='RUNNING', lidar='HEALTHY', imu='HEALTHY', odom='HEALTHY', cons='CONSISTENT')


def report(stamp, clock='RUNNING', lidar='HEALTHY', imu='HEALTHY', odom='HEALTHY', cons='CONSISTENT', events=0,
           stalls=0, drop=()):
    st = {'sim_clock': {'state': clock, 'clock_events': str(events), 'stall_count': str(stalls)},
          'lidar': {'state': lidar, 'topic': '/scan'}, 'imu': {'state': imu, 'topic': '/imu'},
          'odom': {'state': odom, 'topic': '/odom'}, 'yaw_rate_consistency': {'state': cons}}
    for k in drop:
        st.pop(k)
    return ss.Report(round(stamp, 6), st)


class Run:
    """Wall time `w` and simulation time `t` (real-time factor `rtf`); `step()` = one monitor period."""

    def __init__(self, cfg=None, rtf=1.0):
        self.sup = ss.SafetySupervisor(cfg)
        self.w, self.t, self.rtf = 0.0, 10.0, rtf
        self.decisions = []

    def step(self, publish=True, advance=True, **kw):
        self.w = round(self.w + P, 9)
        if advance:
            self.t = round(self.t + P * self.rtf, 9)
        if publish:
            args = dict(CLEAN)
            args.update(kw)
            self.sup.receive(report(self.t, **args), self.w)
        d = self.sup.evaluate(self.w)
        self.decisions.append(d)
        return d

    def run(self, n, **kw):
        for _ in range(n):
            d = self.step(**kw)
        return d

    def until(self, state, limit=400, **kw):
        """Steps until the decision state is `state`; returns the wall time elapsed."""
        w0 = self.w
        for _ in range(limit):
            if self.step(**kw).state == state:
                return round(self.w - w0, 9)
        raise AssertionError('never reached %s' % state)

    def states(self):
        return [d.state for d in self.decisions]


def normal_run(**kw):
    r = Run(**kw)
    r.until(ss.NORMAL)
    return r


# ---- initialisation and A: clean input ------------------------------------------------------------------------------

def test_initial_state_is_stop_until_diagnostics_arrive():
    r = Run()
    for _ in range(10):
        d = r.step(publish=False)
        assert d.state == ss.STOP_REQUIRED and d.reasons == [ss.R_AWAITING] and d.stop_required
        assert (d.v_max, d.w_max) == (0.0, 0.0)


def test_A_clean_input_reaches_normal_after_the_recovery_interval_and_stays():
    r = Run()
    t_normal = r.until(ss.NORMAL)
    assert t_normal == pytest.approx(2.05)              # first report starts recovery; 2.0 s of clean evidence
    assert [(x.old, x.new) for x in r.sup.transitions] == [(ss.STOP_REQUIRED, ss.RECOVERY_PENDING),
                                                           (ss.RECOVERY_PENDING, ss.NORMAL)]
    r.run(1200)                                           # 60 s of clean input
    assert len(r.sup.transitions) == 2                    # no false transition
    d = r.decisions[-1]
    assert d.reasons == [ss.R_OK] and (d.v_max, d.w_max) == (0.15, 0.5) and not d.stop_required
    assert d.diag_age_s == 0.0


@pytest.mark.parametrize('rtf', [0.7, 0.2])
def test_slow_simulation_still_recovers_but_needs_simulation_progress(rtf):
    r = Run(rtf=rtf)
    t = r.until(ss.NORMAL)
    # recovery_sim_s = 1.0 s of simulation time: at RTF 0.2 that takes 5 s of wall time
    assert t == pytest.approx(max(2.0, 1.0 / rtf) + P, abs=P + 1e-9)


# ---- B: persistent disagreement -------------------------------------------------------------------------------------

def test_B_persistent_yaw_rate_disagreement_is_degraded_immediately():
    r = normal_run()
    d = r.step(cons='SUSPECT')
    assert d.state == ss.DEGRADED and ss.R_INCONSISTENT in d.reasons and d.triggers == ['yaw_rate_consistency']
    assert (d.v_max, d.w_max) == (0.075, 0.25) and not d.stop_required
    d = r.run(100, cons='SUSPECT')
    assert d.state == ss.DEGRADED and len(r.sup.transitions) == 3


def test_imu_stale_is_degraded_not_stop():
    r = normal_run()
    d = r.step(imu='STALE', cons='UNAVAILABLE')
    assert d.state == ss.DEGRADED and 'IMU_STALE' in d.reasons and not d.stop_required


# ---- C, D, E, F: critical faults ------------------------------------------------------------------------------------

@pytest.mark.parametrize('kw,reason,trigger', [
    (dict(lidar='STALE'), 'LIDAR_STALE', 'lidar'),                  # C: LiDAR dropout
    (dict(lidar='INVALID'), 'LIDAR_INVALID', 'lidar'),
    (dict(odom='INVALID'), 'ODOM_INVALID', 'odom'),                  # D
    (dict(odom='STALE'), 'ODOM_STALE', 'odom'),
    (dict(clock='STALLED'), ss.R_CLOCK_STALLED, 'sim_clock'),        # E
    (dict(clock='NO_CLOCK'), ss.R_CLOCK_NOT_RUNNING, 'sim_clock'),
])
def test_critical_faults_stop_at_the_next_evaluation(kw, reason, trigger):
    r = normal_run()
    d = r.step(**kw)
    assert d.state == ss.STOP_REQUIRED and reason in d.reasons and trigger in d.triggers
    assert d.stop_required and (d.v_max, d.w_max) == (0.0, 0.0)


def test_F_publisher_disappears_stop_after_the_timeout():
    r = normal_run()
    latency = r.until(ss.STOP_REQUIRED, publish=False)
    assert 0.5 < latency <= 0.5 + P + 1e-9                # bound (T, T + P] after the last report
    d = r.decisions[-1]
    assert d.reasons == [ss.R_DIAG_STALE] and d.diag_age_s > 0.5 and d.inputs['lidar'] == 'NOT_FRESH'


def test_E_frozen_clock_not_yet_detected_by_the_monitor_does_not_refresh_freshness():
    """Task 10C: for up to about 0.5 s a frozen clock still reports RUNNING with HEALTHY sensors. Repeated reports
    with the same stamp are duplicates, so the supervisor stops on its own bound even if STALLED never came."""
    r = normal_run()
    latency = r.until(ss.STOP_REQUIRED, advance=False)
    assert 0.5 < latency <= 0.5 + P + 1e-9 and r.decisions[-1].reasons == [ss.R_DIAG_STALE]
    assert r.sup.counters.duplicates >= 10


def test_E_stalled_reports_keep_diagnostics_fresh_but_stop():
    r = normal_run()
    r.step(advance=False, clock='STALLED')
    d = r.run(100, advance=False, clock='STALLED')       # 5 s paused, monitor reports STALLED every period
    assert d.state == ss.STOP_REQUIRED and d.reasons == [ss.R_CLOCK_STALLED] and d.diag_age_s == 0.0


# ---- G: recovery ----------------------------------------------------------------------------------------------------

def test_G_recovery_from_stop_needs_two_seconds_of_clean_new_evidence():
    r = normal_run()
    r.run(20, lidar='STALE')
    d = r.step()
    assert d.state == ss.RECOVERY_PENDING and d.stop_required    # zero envelope after a STOP episode
    delay = r.until(ss.NORMAL) + P
    assert delay == pytest.approx(2.05)
    assert all(x.stop_required for x in r.decisions[-41:-1])


def test_G_recovery_from_degraded_keeps_the_degraded_envelope():
    r = normal_run()
    r.run(20, cons='SUSPECT')
    d = r.step()
    assert d.state == ss.RECOVERY_PENDING and (d.v_max, d.w_max) == (0.075, 0.25) and not d.stop_required
    assert r.until(ss.NORMAL) + P == pytest.approx(2.05)


def test_recovery_after_stop_ends_in_degraded_while_the_imu_side_stays_bad():
    """Review M2: after a STOP episode with a DEGRADED-level condition remaining (consistency SUSPECT), recovery needs
    clean clock, LiDAR and odometry evidence and ends in DEGRADED (zero envelope until then), not stuck at zero."""
    r = normal_run()
    r.run(10, lidar='STALE')
    d = r.step(cons='SUSPECT')
    assert d.state == ss.RECOVERY_PENDING and d.stop_required
    assert r.until(ss.DEGRADED, cons='SUSPECT') + P == pytest.approx(2.05)
    assert all(x.stop_required for x in r.decisions[-41:-1])
    d = r.decisions[-1]
    assert (d.v_max, d.w_max) == (0.075, 0.25)
    assert r.until(ss.NORMAL) == pytest.approx(2.05)    # then the ordinary DEGRADED recovery


def test_dead_imu_at_start_up_gives_degraded_not_permanent_stop():
    r = Run()
    t = r.until(ss.DEGRADED, imu='STALE', cons='UNAVAILABLE')
    assert t == pytest.approx(2.05) and ss.NORMAL not in r.states()


def test_recovery_after_stop_restarts_on_a_critical_transient():
    r = normal_run()
    r.run(10, lidar='STALE')
    for k in range(200):                                  # LiDAR UNKNOWN for one period every 1.5 s
        d = r.step(lidar='UNKNOWN') if k % 30 == 29 else r.step()
        assert d.state == ss.RECOVERY_PENDING and d.stop_required


# ---- H: flicker -----------------------------------------------------------------------------------------------------

def test_H_single_record_unknown_flicker_does_not_escalate_from_normal():
    r = normal_run()
    n0 = len(r.sup.transitions)
    for k in range(200):
        kw = {}
        if k % 10 == 0:
            kw = dict(imu='UNKNOWN', cons='UNAVAILABLE')
        if k % 7 == 3:
            kw['lidar'] = 'UNKNOWN'
        d = r.step(**kw)
        assert d.state == ss.NORMAL
    assert len(r.sup.transitions) == n0
    assert any('LIDAR_UNKNOWN_TRANSIENT' in x.reasons for x in r.decisions)


def test_H_unknown_longer_than_the_grace_escalates():
    r = normal_run()
    lat = r.until(ss.STOP_REQUIRED, lidar='UNKNOWN')
    assert lat == pytest.approx(0.30)                     # 0.25 s grace measured from the first UNKNOWN evaluation
    r2 = normal_run()
    assert r2.until(ss.DEGRADED, imu='UNKNOWN') == pytest.approx(0.30)


def test_H_repeated_short_unknown_runs_escalate_by_duty_cycle():
    """Review M4: 4 UNKNOWN reports then 1 HEALTHY, repeated: each run (0.2 s) is below the 0.25 s grace, but the
    duty cycle (80 %) exceeds 30 % of the last 1 s, so it must not stay NORMAL."""
    r = normal_run()
    for k in range(40):
        d = r.step(lidar='UNKNOWN') if k % 5 != 4 else r.step()
        if d.state == ss.STOP_REQUIRED:
            break
    assert d.state == ss.STOP_REQUIRED and 'LIDAR_UNKNOWN' in d.reasons and r.w - 2.05 < 1.0


def test_H_rapid_alternation_never_returns_to_normal():
    r = normal_run()
    for k in range(400):                                  # SUSPECT and CONSISTENT alternate every period for 20 s
        d = r.step(cons='SUSPECT' if k % 2 == 0 else 'CONSISTENT')
        assert d.state != ss.NORMAL and (d.v_max, d.w_max) == (0.075, 0.25)


def test_H_flicker_during_recovery_restarts_it():
    r = normal_run()
    r.run(10, lidar='STALE')
    for k in range(200):                                  # a one-period IMU flicker every 1.5 s
        d = r.step(imu='UNKNOWN') if k % 30 == 29 else r.step()
        assert d.state != ss.NORMAL                       # 2 s of clean evidence never accumulates


# ---- I: fault during recovery ---------------------------------------------------------------------------------------

def test_I_fault_during_recovery_re_escalates():
    r = normal_run()
    r.run(10, lidar='STALE')
    r.run(20)
    assert r.decisions[-1].state == ss.RECOVERY_PENDING
    d = r.step(odom='INVALID')
    assert d.state == ss.STOP_REQUIRED and d.triggers == ['odom'] and d.recovery_wall_s == 0.0
    r2 = normal_run()
    r2.run(10, cons='SUSPECT')
    r2.run(20)
    assert r2.decisions[-1].state == ss.RECOVERY_PENDING
    assert r2.step(cons='SUSPECT').state == ss.DEGRADED


# ---- J: missing, out-of-order, duplicate, delayed -------------------------------------------------------------------

@pytest.mark.parametrize('drop,state,reason', [
    (('lidar',), ss.STOP_REQUIRED, 'LIDAR_STATUS_MISSING'),
    (('odom',), ss.STOP_REQUIRED, 'ODOM_STATUS_MISSING'),
    (('sim_clock',), ss.STOP_REQUIRED, 'SIM_CLOCK_STATUS_MISSING'),
    (('imu',), ss.DEGRADED, 'IMU_STATUS_MISSING'),
    (('yaw_rate_consistency',), ss.DEGRADED, 'CONSISTENCY_STATUS_MISSING'),
])
def test_J_missing_status_is_never_treated_as_healthy(drop, state, reason):
    r = normal_run()
    d = r.step(drop=drop)
    assert d.state == state and reason in d.reasons


def test_J_out_of_order_old_report_is_ignored():
    r = normal_run()
    r.step(lidar='STALE')
    old = report(r.t - 1.0)                               # an older, all-clean report delivered late
    assert r.sup.receive(old, r.w) == 'out_of_order'
    d = r.sup.evaluate(r.w)
    assert d.state == ss.STOP_REQUIRED and r.sup.latest.statuses['lidar']['state'] == 'STALE'


def test_J_duplicates_do_not_count_as_recovery_evidence():
    r = normal_run()
    r.run(10, lidar='STALE')
    for _ in range(200):                                  # clean content, but always the same stamp: never NORMAL
        d = r.step(advance=False)
        assert d.state != ss.NORMAL
    assert r.sup.counters.duplicates >= 190


def test_J_backlog_processed_late_does_not_look_fresh():
    """Review M1: the monitor stopped; the supervisor process was stalled and handles a backlog of reports that were
    received before the monitor stopped. With reception times (not callback times) they cannot refresh freshness."""
    r = normal_run()
    w_stop, t_stop = r.w, r.t
    r.run(15, publish=False)                              # 0.75 s: monitor gone (supervisor evaluations included)
    for k in range(10):                                   # the backlog: received during the last 0.5 s before the stop
        r.sup.receive(report(t_stop + 0.001 * (k + 1)), w_stop - 0.45 + 0.05 * k)
    d = r.sup.evaluate(r.w)
    assert d.state == ss.STOP_REQUIRED and d.reasons == [ss.R_DIAG_STALE] and d.diag_age_s > 0.5


def test_J_delayed_burst_received_now_restarts_recovery():
    """Reports delayed in delivery and received now are fresh, but recovery still needs 2 s of new evidence."""
    r = normal_run()
    r.run(15, publish=False)
    for k in range(15):
        r.sup.receive(report(r.t + 0.001 * (k + 1)), r.w)
    d = r.sup.evaluate(r.w)
    assert d.state == ss.RECOVERY_PENDING and d.stop_required
    for _ in range(39):
        assert r.step().state != ss.NORMAL


def test_J_clean_content_never_gives_normal_before_the_recovery_interval():
    for kw in (dict(publish=False), dict(advance=False), dict(lidar='STALE'), dict(clock='STALLED')):
        r = Run()
        r.run(100, **kw)
        assert ss.NORMAL not in r.states()


# ---- clock discontinuities and monitor restarts ---------------------------------------------------------------------

def test_clock_discontinuity_forces_stop_and_recovery():
    r = normal_run()
    r.t = 2.0                                             # world reset: stamps jump back, the monitor counts an event
    d = r.step(events=1)
    assert d.state == ss.STOP_REQUIRED and d.reasons[0] == ss.R_CLOCK_DISCONTINUITY
    assert r.until(ss.NORMAL, events=1) == pytest.approx(2.05)


def test_backward_stamp_without_clock_event_is_out_of_order():
    r = normal_run()
    r.t -= 3.0
    d = r.step()
    assert r.sup.counters.out_of_order == 1 and d.state == ss.NORMAL   # ignored; no fresh report since P
    d = r.run(10)
    assert d.state == ss.STOP_REQUIRED and d.reasons == [ss.R_DIAG_STALE]


def test_monitor_restart_detected_by_counters_forces_stop():
    r = normal_run()
    r.run(5, events=2, stalls=1)
    d = r.step(events=0, stalls=0)                        # a new monitor process starts its counters at zero
    assert d.state == ss.STOP_REQUIRED and d.reasons[0] == ss.R_MONITOR_RESTARTED


# ---- determinism and configuration ----------------------------------------------------------------------------------

def test_decisions_are_deterministic():
    def scenario():
        r = Run()
        r.run(60)
        r.run(10, lidar='STALE')
        r.run(10, publish=False)
        r.run(30, cons='SUSPECT')
        r.run(80)
        return [(d.state, tuple(d.reasons), d.v_max) for d in r.decisions]
    assert scenario() == scenario()


def test_config_validation():
    with pytest.raises(ValueError):
        ss.SupervisorConfig(diag_timeout_s=0.0)
    with pytest.raises(ValueError):
        ss.SupervisorConfig(v_degraded=0.2)
    with pytest.raises(ValueError):
        ss.SupervisorConfig(recovery_min_reports=0)
