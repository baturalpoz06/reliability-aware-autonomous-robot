"""Task 10C: clock liveness of the sensor-health and consistency monitors on separately controlled fake clocks.

No ROS, no Gazebo. Simulation time and monotonic wall time are advanced independently by the tests.

Expected detection bound (defined before the tests were written): with evaluation period P and stall bound
T = clock_stall_wall_s, CLOCK_STALLED is first reported at the first evaluation that is more than T after the last
evaluation that saw the clock value change (and at least `clock_stall_min_evals` = 2 evaluations without change),
i.e. at a latency in (T, T + P] after that evaluation, which is at most P after the actual freeze.
Here P = 0.05 s, T = 0.5 s.
"""

import random

import pytest

from rar_sim_bringup import sensor_consistency as sc
from rar_sim_bringup import sensor_health as sh

P, T = 0.05, 0.5
SENSORS = ('lidar', 'imu', 'odom')


class Rig:
    """Fake simulation clock `t` and wall clock `w`; while the simulation runs, every sensor publishes every 0.01 s of
    simulation time (arrival = stamp = simulation time), and the monitor is evaluated once per wall period P."""

    def __init__(self, t0=100.0, **kw):
        self.ms = sh.MonitorSet(sh.default_configs(), clock_stall_wall_s=T, **kw)
        self.t, self.w = t0, 0.0
        self.history = []                      # (wall, sim, stalled, clock_state, {sensor: Status})

    def publish(self, arrival, stamp=None):
        for s in SENSORS:
            self.ms.observe(s, arrival, arrival if stamp is None else stamp)

    def step(self, dt_sim, publish=True, extra_wall=0.0):
        t0 = self.t
        n = max(1, int(round(dt_sim / 0.01)))
        if publish and dt_sim > 0:
            for k in range(1, n + 1):
                self.publish(round(t0 + dt_sim * k / n, 9))
        self.t = round(t0 + dt_sim, 9)
        self.w = round(self.w + P + extra_wall, 9)
        sts, stalled = self.ms.evaluate(self.t, wall_now=self.w)
        st = {s.sensor: s for s in sts}
        self.history.append((self.w, self.t, stalled, self.ms.clock_state, st))
        return st, stalled

    def run(self, steps, dt_sim, publish=True):
        for _ in range(steps):
            st, stalled = self.step(dt_sim, publish)
        return st, stalled

    def ever_stalled(self):
        return any(h[2] for h in self.history)


def healthy(st):
    return all(s.state == sh.HEALTHY for s in st.values())


# ---- normal and slow clocks -----------------------------------------------------------------------------------------

def test_normal_clock_is_running_and_never_stalled():
    r = Rig()
    st, _ = r.run(1200, P)                        # 60 s at real-time factor 1
    assert not r.ever_stalled() and healthy(st) and r.ms.clock_state == sh.CLOCK_RUNNING


@pytest.mark.parametrize('rtf', [0.7, 0.2, 0.02])
def test_slow_simulation_is_not_a_stall(rtf):
    """A real-time factor below 1 only slows the clock; it is not frozen, so it must never be reported STALLED."""
    r = Rig()
    st, _ = r.run(600, P * rtf)                   # 30 s of wall time
    assert not r.ever_stalled() and healthy(st)


def test_bursty_clock_within_the_bound_is_not_a_stall():
    """The clock changes only every 0.45 s of wall time (bursts after a busy period): below T, so not a stall."""
    r = Rig()
    r.run(10, P)
    for _ in range(40):
        r.run(8, 0.0, publish=False)
        r.step(0.45)
    assert not r.ever_stalled()


def test_clock_changing_less_often_than_the_bound_is_reported_stalled():
    """Documented limit: liveness is a wall-time bound on clock CHANGES, so a clock that changes less often than T
    (e.g. a real-time factor far below 0.01, or bursts more than T apart) is reported STALLED."""
    r = Rig()
    r.run(10, P)
    r.run(11, 0.0, publish=False)                 # 0.55 s without change
    assert r.ever_stalled()


# ---- freeze, detection latency, publication -------------------------------------------------------------------------

def test_freeze_detection_latency_is_within_the_predefined_bound():
    r = Rig()
    r.run(40, P)
    w_last_change = r.w
    first = None
    for _ in range(40):                           # 2 s frozen, no messages
        st, stalled = r.step(0.0, publish=False)
        if stalled and first is None:
            first = r.w
        if first is None:                         # before detection the frozen samples still look HEALTHY (<= T)
            assert healthy(st) and r.ms.clock_state == sh.CLOCK_RUNNING
        else:
            assert stalled and r.ms.clock_state == sh.CLOCK_STALLED
            assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_CLOCK_STALLED] for s in st.values())
    latency = first - w_last_change
    assert T < latency <= T + P + 1e-9
    assert latency == pytest.approx(0.55)
    assert len(r.ms.stall_events) == 1 and r.ms.stall_events[0] == (first, r.t)


def test_evaluation_keeps_producing_statuses_while_frozen():
    """The evaluation is driven by the wall clock: every period during a freeze returns a full set of statuses."""
    r = Rig()
    r.run(20, P)
    n0 = len(r.history)
    r.run(100, 0.0, publish=False)                # 5 s frozen
    frozen = r.history[n0:]
    assert len(frozen) == 100 and all(len(h[4]) == 3 for h in frozen)
    assert all(h[1] == frozen[0][1] for h in frozen)   # simulation time did not move


def test_single_late_evaluation_after_a_monitor_stall_is_not_a_clock_stall():
    """The monitor process itself stalls for 0.8 s: its first (late) evaluation still sees the old clock value
    because the queued /clock message is processed after the timer; the next evaluation sees the clock again."""
    r = Rig()
    r.run(20, P)
    st, stalled = r.step(0.0, publish=False, extra_wall=0.75)
    assert not stalled and r.ms.no_advance_evals == 1
    st, stalled = r.step(0.85)                    # the simulation advanced 0.85 s meanwhile
    r.run(20, P)
    assert not r.ever_stalled()


def test_short_pause_below_the_bound_is_not_reported():
    r = Rig()
    r.run(20, P)
    r.run(9, 0.0, publish=False)                  # 0.45 s frozen
    st, _ = r.run(20, P)
    assert not r.ever_stalled() and healthy(st)


# ---- recovery requires fresh observations ---------------------------------------------------------------------------

def test_repeated_old_messages_during_freeze_do_not_count():
    r = Rig()
    r.run(20, P)
    frozen = r.t
    for _ in range(30):                           # 1.5 s frozen; the old messages keep coming (same arrival and stamp)
        r.publish(frozen)
        st, stalled = r.step(0.0, publish=False)
    assert stalled and all(s.reasons == [sh.R_CLOCK_STALLED] for s in st.values())
    assert all(s.ignored_after_stall > 0 for s in st.values())


def test_recovery_needs_new_messages_not_frozen_or_repeated_ones():
    r = Rig()
    r.run(20, P)
    frozen = r.t
    r.run(20, 0.0, publish=False)
    assert r.ms.clock_state == sh.CLOCK_STALLED
    st, stalled = r.step(0.004, publish=False)    # clock runs again, no new message yet
    assert not stalled and r.ms.clock_state == sh.CLOCK_RUNNING
    assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_AWAITING_FRESH] for s in st.values())
    r.publish(r.t, stamp=frozen)                  # a re-sent old message: new arrival, old stamp
    st, _ = r.step(0.001, publish=False)
    assert all(s.reasons == [sh.R_AWAITING_FRESH] for s in st.values())
    r.publish(round(r.t + 0.001, 9))              # one fresh message: not yet enough (min_consecutive_valid = 2)
    st, _ = r.step(0.002, publish=False)
    assert all(s.state == sh.UNKNOWN for s in st.values())
    r.publish(r.t)                                # the second fresh message
    st, _ = r.step(0.0005, publish=False)
    assert healthy(st)


def test_no_messages_during_freeze_and_none_after_becomes_stale():
    r = Rig()
    r.run(20, P)
    r.run(20, 0.0, publish=False)
    st, _ = r.step(0.03, publish=False)
    assert st['imu'].state == sh.UNKNOWN and st['imu'].reasons == [sh.R_AWAITING_FRESH]
    st, _ = r.run(12, P, publish=False)           # 0.6 s of running clock without any message
    assert all(s.state == sh.STALE and s.reasons == [sh.R_TIMEOUT] for s in st.values())


# ---- discontinuities, startup, restart ------------------------------------------------------------------------------

def test_backward_jump_while_stalled_clears_evidence():
    r = Rig()
    r.run(20, P)
    r.run(20, 0.0, publish=False)
    assert r.ms.clock_state == sh.CLOCK_STALLED
    r.t = 5.0                                     # world reset while paused
    st, stalled = r.step(0.0, publish=False)
    assert not stalled and r.ms.clock_events[-1] == (5.0, sh.R_CLOCK_BACK)
    assert all(s.state == sh.UNKNOWN and s.reasons == [sh.R_CLOCK_BACK] for s in st.values())
    st, _ = r.run(2, P)
    assert healthy(st)


def test_forward_jump_on_resume_needs_fresh_messages():
    r = Rig()
    r.run(20, P)
    r.run(20, 0.0, publish=False)
    st, _ = r.step(10.0, publish=False)           # resumes 10 s later (> jump_forward_s)
    assert r.ms.clock_events[-1][1] == sh.R_CLOCK_FWD
    assert all(s.state == sh.UNKNOWN for s in st.values())
    st, _ = r.run(2, P)
    assert healthy(st) and not r.history[-1][2]


def test_startup_before_the_first_clock_message_is_no_clock():
    ms = sh.MonitorSet(sh.default_configs(), clock_stall_wall_s=T)
    for k in range(40):                           # 2 s with use_sim_time and no /clock yet
        sts, stalled = ms.evaluate(0.0, wall_now=k * P)
        assert ms.clock_state == sh.CLOCK_NO_CLOCK and all(s.reasons == [sh.R_NO_CLOCK] for s in sts)
        assert not stalled                        # NO_CLOCK is not a stall (Task 10C review M2)
    assert ms.stall_events == []                  # no clock yet is not a stall episode (found in session t10c_p01)
    sts, stalled = ms.evaluate(3.0, wall_now=2.0)
    assert not stalled and ms.clock_state == sh.CLOCK_RUNNING


def test_monitor_restarted_while_the_simulation_is_paused():
    """A new monitor whose first clock value is already frozen. The first evaluation counts as progress, so, as for any
    freeze, the clock is RUNNING and queued messages at the frozen value can look HEALTHY until the bound has passed
    (review M3: the same <= T window, not a stronger guarantee); after detection: STALLED, never HEALTHY, re-sent old
    messages ignored; recovery on new messages."""
    r = Rig(t0=50.0)
    seen_healthy_before = False
    for k in range(20):
        r.publish(50.0, stamp=round(49.9 + 0.001 * k, 6))   # messages at the frozen clock value
        st, stalled = r.step(0.0, publish=False)
        if r.w <= T + P + 1e-9:
            assert r.ms.clock_state in (sh.CLOCK_RUNNING, sh.CLOCK_STALLED)
            seen_healthy_before |= any(s.state == sh.HEALTHY for s in st.values())
        else:
            assert stalled and r.ms.clock_state == sh.CLOCK_STALLED
            assert not any(s.state == sh.HEALTHY for s in st.values())
    assert seen_healthy_before                    # documents the start-up window (it is not hidden by the test)
    assert all(s.ignored_after_stall > 0 for s in st.values())
    st, _ = r.run(2, P)                           # resumed: two messages per sensor and period
    assert healthy(st)


def test_config_validation():
    with pytest.raises(ValueError):
        sh.MonitorSet(sh.default_configs(), clock_stall_wall_s=0.0)
    with pytest.raises(ValueError):
        sh.MonitorSet(sh.default_configs(), clock_stall_min_evals=0)


# ---- yaw-rate consistency -------------------------------------------------------------------------------------------

def _feed(c, rng, t0, t1):
    """200 Hz IMU and 27.8 Hz odometry of a robot turning at 0.3 rad/s (gyro noise 2e-4)."""
    k = 0
    while True:
        t = round(t0 + k * 0.005, 6)
        if t > t1:
            break
        c.add_imu(t, 0.3 + rng.gauss(0.0, 2e-4))
        if k % 7 == 0:
            c.add_odom(t, 0.3)
        k += 1


def test_consistency_unavailable_while_stalled_and_recovers_only_on_new_residuals():
    rng = random.Random(10)
    c = sc.YawRateConsistency()
    _feed(c, rng, 10.0, 12.0)
    assert c.evaluate(12.0, True, True).state == sc.CONSISTENT
    s = c.evaluate(12.0, True, True, ['INPUT_IMU_UNKNOWN'], clock_stalled=True)
    assert s.state == sc.UNAVAILABLE and s.reasons[0] == sc.R_CLOCK_STALLED and s.residuals_used == 0
    s = c.evaluate(12.0, True, True)               # clock running again: the old evidence is gone
    assert s.state == sc.UNAVAILABLE
    t, first = 12.0, None
    while first is None and t < 14.0:
        _feed(c, rng, t + 0.005, t + 0.05)
        t = round(t + 0.05, 6)
        if c.evaluate(t, True, True).state == sc.CONSISTENT:
            first = t
    assert first is not None and first - 12.0 >= c.cfg.persist_off_s
