"""Task 13: opt-in adaptive supervisor recovery (pure Python, deterministic synthetic timing).

Reports every P = 0.05 s wall (= sim at RTF 1). Sensor `valid` counters advance at the nominal rates (LiDAR 5 Hz,
odometry 27.78 Hz) while a sensor is HEALTHY, unless a test slows them down.
"""

import pytest

from rar_sim_bringup import safety_supervisor as ss

P = 0.05


class Sim:
    def __init__(self, policy='adaptive', **cfg):
        self.sup = ss.SafetySupervisor(ss.SupervisorConfig(recovery_policy=policy, **cfg))
        self.w, self.t = 0.0, 10.0
        self.valid = {'lidar': 0.0, 'odom': 0.0}
        self.rate = {'lidar': 5.0, 'odom': 27.78}
        self.events = 0
        self.decisions = []

    def step(self, lidar='HEALTHY', odom='HEALTHY', imu='HEALTHY', cons='CONSISTENT', clock='RUNNING', rate_scale=1.0,
             publish=True):
        self.w = round(self.w + P, 9)
        self.t = round(self.t + P, 9)
        for n, st in (('lidar', lidar), ('odom', odom)):
            if st == 'HEALTHY':
                self.valid[n] += self.rate[n] * P * rate_scale
        if publish:
            st = {'sim_clock': {'state': clock, 'clock_events': str(self.events), 'stall_count': '0'},
                  'lidar': {'state': lidar, 'valid': str(int(self.valid['lidar']))},
                  'imu': {'state': imu}, 'odom': {'state': odom, 'valid': str(int(self.valid['odom']))},
                  'yaw_rate_consistency': {'state': cons}}
            self.sup.receive(ss.Report(round(self.t, 6), st), self.w)
        d = self.sup.evaluate(self.w)
        self.decisions.append(d)
        return d

    def run(self, seconds, **kw):
        d = None
        for _ in range(int(round(seconds / P))):
            d = self.step(**kw)
        return d

    def until(self, state, limit=2000, **kw):
        w0 = self.w
        for _ in range(limit):
            if self.step(**kw).state == state:
                return round(self.w - w0, 9)
        raise AssertionError('never reached %s' % state)


def settled(policy='adaptive', **cfg):
    s = Sim(policy, **cfg)
    s.until('NORMAL')                      # initial episode (AWAITING diagnostics -> fixed hold)
    s.run(1.0)
    return s


def fault_then_recover(s, sensor='lidar', fault_s=3.0, **kw):
    s.run(fault_s, **{sensor: 'STALE'})
    return s.until('NORMAL', **kw)


def test_fixed_policy_is_v1():
    s = settled('fixed')
    t = fault_then_recover(s)
    assert t == pytest.approx(2.0 + P, abs=1e-6)
    assert s.decisions[-1].recovery_hold_s == 2.0 and s.decisions[-1].recovery_basis == ''


def test_initial_startup_episode_uses_fixed_hold():
    s = Sim()
    s.until('NORMAL')
    trans = [d for d in s.decisions if d.state == 'RECOVERY_PENDING']
    assert trans and trans[-1].recovery_hold_s == 2.0 and trans[-1].recovery_basis.startswith('fixed:')


@pytest.mark.parametrize('fault_s', [1.0, 3.0, 6.0])
def test_isolated_lidar_fault_hold_formula(fault_s):
    s = settled()
    t = fault_then_recover(s, fault_s=fault_s)
    d_ep = fault_s - 0.0                    # STOP from the first STALE report until clean evidence (wall)
    h = min(2.0, max(1.0, 1.0 + 0.2 * d_ep))
    assert t == pytest.approx(h + P, abs=0.051)
    rec = [d for d in s.decisions if d.state == 'RECOVERY_PENDING'][-1]
    assert rec.recovery_basis.startswith('adaptive:D=')
    assert 1.0 <= rec.recovery_hold_s <= 2.0


def test_isolated_odom_fault_shortens_hold():
    s = settled()
    t = fault_then_recover(s, sensor='odom', fault_s=3.0)
    assert t == pytest.approx(1.6 + P, abs=0.051)
    assert t < 2.0


def test_hold_bounds():
    s = settled()
    s.run(0.1, lidar='STALE')               # very short episode
    t = s.until('NORMAL')
    assert t >= 1.0 and t <= 1.0 + 2 * P + 0.03
    s.run(40.0)                             # outside the recurrence window
    t = fault_then_recover(s, fault_s=20.0)
    assert t == pytest.approx(2.0 + P, abs=1e-6)     # never longer than V1


def test_recurring_fault_uses_conservative_hold():
    s = settled()
    fault_then_recover(s, fault_s=1.0)
    s.run(4.0)                              # next fault 4 s later (R3-like): recurring
    t = fault_then_recover(s, fault_s=1.0)
    assert t == pytest.approx(2.0 + P, abs=1e-6)
    rec = [d for d in s.decisions if d.state == 'RECOVERY_PENDING'][-1]
    assert rec.recovery_basis == 'fixed:recurrent'


def test_recurrence_window_expiry_restores_adaptive():
    s = settled()
    fault_then_recover(s, fault_s=1.0)
    s.run(31.0)
    t = fault_then_recover(s, fault_s=1.0)
    assert t < 2.0


def test_low_message_rate_during_recovery_falls_back_to_fixed():
    """Error flag cleared (HEALTHY) but too few new valid messages: no shortening (positive evidence missing)."""
    s = settled()
    s.run(3.0, lidar='STALE')
    t = s.until('NORMAL', rate_scale=0.5)
    assert t == pytest.approx(2.0 + P, abs=1e-6)


def test_missing_valid_counters_fall_back_to_fixed():
    s = settled()
    s.run(3.0, lidar='STALE')
    s.valid = {'lidar': float('nan'), 'odom': float('nan')}

    def step(**kw):
        s.w = round(s.w + P, 9)
        s.t = round(s.t + P, 9)
        st = {'sim_clock': {'state': 'RUNNING', 'clock_events': '0', 'stall_count': '0'},
              'lidar': {'state': 'HEALTHY'}, 'imu': {'state': 'HEALTHY'}, 'odom': {'state': 'HEALTHY'},
              'yaw_rate_consistency': {'state': 'CONSISTENT'}}
        s.sup.receive(ss.Report(round(s.t, 6), st), s.w)
        return s.sup.evaluate(s.w)
    w0 = s.w
    while step().state != 'NORMAL':
        assert s.w - w0 < 5
    assert s.w - w0 == pytest.approx(2.0 + P, abs=1e-6)


def test_inconsistency_keeps_robot_out_of_normal():
    s = settled()
    s.run(3.0, lidar='STALE')
    d = s.run(3.0, cons='SUSPECT')
    assert d.state != 'NORMAL'


def test_clock_discontinuity_episode_uses_fixed_hold():
    s = settled()
    s.events += 1                           # monitor reports a clock discontinuity
    s.step()
    t = s.until('NORMAL')
    rec = [d for d in s.decisions if d.state == 'RECOVERY_PENDING'][-1]
    assert rec.recovery_basis.startswith('fixed:non_sensor_trigger')
    assert t >= 2.0


def test_diagnostics_stale_episode_uses_fixed_hold():
    s = settled()
    s.run(1.0, publish=False)               # monitor silent -> DIAGNOSTICS_STALE
    t = s.until('NORMAL')
    assert t >= 2.0


def test_relapse_during_recovery_restarts_with_longer_episode():
    s = settled()
    s.run(1.0, lidar='STALE')
    s.run(0.5)                              # recovering
    s.run(1.0, lidar='STALE')               # relapse: same episode continues
    t = s.until('NORMAL')
    rec = [d for d in s.decisions if d.state == 'RECOVERY_PENDING'][-1]
    assert rec.recovery_basis.startswith('adaptive:D=')
    d_ep = float(rec.recovery_basis.split('=')[1])
    assert d_ep > 2.4                       # measured from the first STOP of the episode
    assert t == pytest.approx(min(2.0, 1.0 + 0.2 * d_ep) + P, abs=0.051)


def test_escalation_unchanged_by_policy():
    for policy in ('fixed', 'adaptive'):
        s = settled(policy)
        d = s.step(lidar='STALE')
        assert d.state == 'STOP_REQUIRED'


def test_imu_fault_episode_degrades_as_v1():
    s = settled()
    d = s.run(1.0, imu='STALE')
    assert d.state == 'DEGRADED'


def test_config_validation():
    with pytest.raises(ValueError):
        ss.SupervisorConfig(recovery_policy='fast')
    with pytest.raises(ValueError):
        ss.SupervisorConfig(recovery_min_s=3.0)
    with pytest.raises(ValueError):
        ss.SupervisorConfig(recovery_alpha=-1)
    with pytest.raises(ValueError):
        ss.SupervisorConfig(adaptive_rate_fraction=0)


def test_stop_episode_ending_in_degraded_counts_for_recurrence():
    s = settled()
    s.run(1.0, lidar='STALE', imu='STALE')
    d = s.run(2.5, imu='STALE')                       # LiDAR back, IMU still bad -> DEGRADED
    assert d.state == 'DEGRADED'
    s.run(3.0)                                        # IMU recovers -> NORMAL
    s.run(1.0, lidar='STALE')                         # new STOP episode within the recurrence window
    s.until('NORMAL')
    rec = [x for x in s.decisions if x.state == 'RECOVERY_PENDING'][-1]
    assert rec.recovery_basis == 'fixed:recurrent'
