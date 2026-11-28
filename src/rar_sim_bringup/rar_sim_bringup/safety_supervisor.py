"""Task 11A: reliability-aware safety supervisor, decision engine (pure Python, no ROS imports).

SHADOW MODE: the engine only decides. Its speed envelope and `stop_required` flag are outputs for diagnostics; nothing
in this module or its ROS adapter (safety_supervisor_node.py) commands the robot.

Input: the Task 10A/10B/10C monitor's DiagnosticArray, already parsed into a `Report` (statuses `sim_clock`, `lidar`,
`imu`, `odom`, `yaw_rate_consistency` with their key/values), plus the monotonic wall time at which it was received.
Evaluation runs on the caller's monotonic wall clock, never on simulation time: diagnostics stamps are simulation time
and freeze when the simulation pauses.

Operational states
  NORMAL            every input fresh, trustworthy and consistent
  DEGRADED          the robot could continue slowly: IMU not healthy, or the gyro and wheel odometry disagree / cannot
                    be compared (no attribution: SUSPECT does not say which sensor is wrong)
  STOP_REQUIRED     obstacle sensing or odometry not trustworthy, clock not running, diagnostics missing or stale,
                    clock discontinuity or monitor restart, or no diagnostics yet (initial state)
  RECOVERY_PENDING  the triggering condition cleared; waiting until fresh evidence has persisted for `recovery_s` of
                    wall time, `recovery_min_reports` new reports and `recovery_sim_s` of simulation time. After a
                    STOP episode the evidence must be clean for the clock, LiDAR and odometry; it ends in NORMAL once
                    everything has also been clean for `recovery_s`, in DEGRADED if a DEGRADED-level condition is
                    present when the evidence is complete (review M2: a permanently bad IMU must not hold the robot
                    stopped forever), and otherwise (transients only) it keeps waiting. After a DEGRADED episode
                    everything must be clean.
Escalation is immediate (the next evaluation) for STOP and DEGRADED conditions. De-escalation always passes through
RECOVERY_PENDING, which is the hysteresis against oscillation. An UNKNOWN sensor state (start-up, awaiting fresh data,
a one-record flicker) escalates after `unknown_grace_s` of continuous UNKNOWN, or when it was UNKNOWN in at least
`unknown_duty_max` of the evaluations of the last `unknown_window_s` (review M4: repeated short runs); it never
counts as clean.

Task 13 (V2, opt-in `recovery_policy='adaptive'`; the default 'fixed' is the unchanged V1 rule): the hold
  H = clamp(recovery_min_s + recovery_alpha * D, recovery_min_s, recovery_s)
replaces `recovery_s` in both recovery conditions, where D is the wall duration of the STOP episode until critical
evidence became clean. H < recovery_s is used only if the episode involved sensor states alone (LiDAR, odometry and
the derived yaw-rate consistency; no clock, diagnostics or monitor event), the previous STOP episode ended more than
`recurrence_window_s` before this one began, and each critical sensor's valid-message counter advanced since recovery
began by at least max(K_s, adaptive_rate_fraction * f_s * sim time since recovery began) (positive evidence of
restored update frequency). Otherwise the fixed `recovery_s` applies (conservative fallback). The report-count and
sim-time requirements and every escalation rule are unchanged.
"""

from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Tuple

NORMAL, DEGRADED, STOP_REQUIRED, RECOVERY_PENDING = 'NORMAL', 'DEGRADED', 'STOP_REQUIRED', 'RECOVERY_PENDING'
STATES = (NORMAL, DEGRADED, STOP_REQUIRED, RECOVERY_PENDING)
OK, LEVEL_DEGRADED, LEVEL_STOP = 0, 1, 2

CRITICAL = ('lidar', 'odom')          # obstacle sensing (collision monitor, costmaps); odometry (localization, control)
ADVISORY = ('imu',)                   # not used by Nav2 in this stack; needed for the yaw-rate cross-check
INPUTS = ('sim_clock', 'lidar', 'imu', 'odom', 'yaw_rate_consistency')
RECOVERY_POLICIES = ('fixed', 'adaptive')
ADAPTIVE_TRIGGERS = ('lidar', 'odom', 'yaw_rate_consistency')     # sensor-state episodes only

# reason codes (the input name is reported separately in `triggers`)
R_OK = 'OK'
R_AWAITING = 'AWAITING_DIAGNOSTICS'
R_DIAG_STALE = 'DIAGNOSTICS_STALE'
R_CLOCK_STALLED = 'CLOCK_STALLED'
R_CLOCK_NOT_RUNNING = 'CLOCK_NOT_RUNNING'
R_CLOCK_DISCONTINUITY = 'CLOCK_DISCONTINUITY'
R_MONITOR_RESTARTED = 'MONITOR_RESTARTED'
R_MISSING = '%s_STATUS_MISSING'
R_STATE = '%s_%s'                     # e.g. LIDAR_STALE, ODOM_INVALID, IMU_UNKNOWN
R_TRANSIENT = '%s_UNKNOWN_TRANSIENT'  # informational: UNKNOWN shorter than the grace
R_INCONSISTENT = 'YAW_RATE_INCONSISTENT'
R_CONS_UNAVAILABLE = 'CONSISTENCY_UNAVAILABLE'
R_RECOVERING = 'RECOVERY_IN_PROGRESS'


@dataclass
class SupervisorConfig:
    diag_timeout_s: float = 0.5           # no new diagnostics report for longer -> STOP_REQUIRED (10 monitor periods)
    unknown_grace_s: float = 0.25         # continuous UNKNOWN of a sensor tolerated this long (single-record flicker)
    unknown_window_s: float = 1.0         # ... and UNKNOWN in less than `unknown_duty_max` of the evaluations in
    unknown_duty_max: float = 0.3         # this window (review M4); one flicker every >= 4 evaluations passes
    consistency_grace_s: float = 1.0      # continuous UNAVAILABLE consistency tolerated this long (re-arming)
    recovery_s: float = 2.0               # continuously clean, fresh evidence needed to leave RECOVERY_PENDING (wall)
    recovery_min_reports: int = 20        # ... from at least this many new reports (advancing simulation stamps)
    recovery_sim_s: float = 1.0           # ... spanning at least this much simulation time (not a frozen clock)
    v_normal: float = 0.15                # proposed envelopes (m/s, rad/s); NORMAL = the existing smoother limits
    w_normal: float = 0.5
    v_degraded: float = 0.075
    w_degraded: float = 0.25
    recovery_policy: str = 'fixed'        # Task 13: 'fixed' (V1) or 'adaptive' (opt-in, see module docstring)
    recovery_min_s: float = 1.0           # adaptive lower bound (= 20 reports at 20 Hz, 5 LiDAR periods)
    recovery_alpha: float = 0.2           # adaptive hold growth per second of STOP episode
    recurrence_window_s: float = 30.0     # a STOP episode starting this soon after the previous one is recurring
    adaptive_rate_fraction: float = 0.8   # required share of the nominal message rate during recovery
    lidar_min_valid: int = 5              # K_s: at least this many new valid messages (1 s at 5 Hz)
    odom_min_valid: int = 28              # (1 s at 27.8 Hz)
    lidar_rate_hz: float = 5.0            # nominal rates (sensor_health.NOMINAL_RATE_HZ)
    odom_rate_hz: float = 27.78

    def __post_init__(self):
        if not 0 < self.unknown_duty_max <= 1:
            raise ValueError('unknown_duty_max must be in (0, 1]')
        for k in ('diag_timeout_s', 'unknown_grace_s', 'unknown_window_s', 'consistency_grace_s', 'recovery_s',
                  'recovery_sim_s'):
            if not getattr(self, k) > 0:
                raise ValueError('%s must be positive' % k)
        if self.recovery_min_reports < 1:
            raise ValueError('recovery_min_reports must be >= 1')
        if not (0 <= self.v_degraded <= self.v_normal and 0 <= self.w_degraded <= self.w_normal):
            raise ValueError('degraded envelope must lie within the normal envelope')
        if self.recovery_policy not in RECOVERY_POLICIES:
            raise ValueError('recovery_policy must be one of %s' % (RECOVERY_POLICIES,))
        if not 0 < self.recovery_min_s <= self.recovery_s:
            raise ValueError('recovery_min_s must be in (0, recovery_s]')
        if self.recovery_alpha < 0 or self.recurrence_window_s < 0:
            raise ValueError('recovery_alpha and recurrence_window_s must be >= 0')
        if not 0 < self.adaptive_rate_fraction <= 1:
            raise ValueError('adaptive_rate_fraction must be in (0, 1]')
        if self.lidar_min_valid < 1 or self.odom_min_valid < 1 or self.lidar_rate_hz <= 0 or self.odom_rate_hz <= 0:
            raise ValueError('adaptive evidence parameters must be positive')


@dataclass
class Report:
    """One monitor DiagnosticArray: header stamp (simulation time) and statuses by short name -> key/values (including
    'state'). A status that failed the provenance check is simply absent."""
    stamp: float
    statuses: Dict[str, Dict[str, str]]


@dataclass
class Decision:
    state: str
    reasons: List[str]
    triggers: List[str]                   # input names behind the reasons
    wall: float                           # decision time (monotonic)
    diag_age_s: Optional[float]           # wall time since the last new report
    monitor_stamp: Optional[float]        # simulation stamp of the report the decision rests on
    v_max: float
    w_max: float
    stop_required: bool
    demand: int                           # OK / LEVEL_DEGRADED / LEVEL_STOP of the current inputs
    state_since: float
    recovery_wall_s: float
    recovery_reports: int
    recovery_sim_s: float
    inputs: Dict[str, str]                # input -> state seen (or MISSING)
    recovery_hold_s: float = 0.0          # Task 13: hold in force (recovery_s under the fixed policy)
    recovery_basis: str = ''              # Task 13: why that hold (adaptive policy only)


@dataclass
class Transition:
    wall: float
    old: str
    new: str
    reasons: List[str]


@dataclass
class Counters:
    accepted: int = 0
    duplicates: int = 0
    out_of_order: int = 0
    discontinuities: int = 0
    monitor_restarts: int = 0


class SafetySupervisor:
    """Deterministic decision engine. Call `receive(report, wall)` per monitor report and `evaluate(wall)` periodically
    (both with the same monotonic wall clock). Equal inputs give equal outputs."""

    def __init__(self, cfg: Optional[SupervisorConfig] = None):
        self.cfg = cfg or SupervisorConfig()
        self.counters = Counters()
        self.transitions: List[Transition] = []
        self.state = STOP_REQUIRED                     # initial: nothing is known to be safe
        self.state_since: Optional[float] = None
        self.worst = LEVEL_STOP                        # most severe level of the current episode
        self.latest: Optional[Report] = None
        self.last_fresh_wall: Optional[float] = None
        self.pending_event: Optional[str] = None       # discontinuity / restart from receive(), used by evaluate()
        self.unknown_since: Dict[str, float] = {}
        self.unknown_hist: Dict[str, Deque[Tuple[float, bool]]] = {n: deque() for n in CRITICAL + ADVISORY}
        # Task 13 adaptive recovery bookkeeping (unused by the fixed policy)
        self.stop_since: Optional[float] = None        # start of the current STOP episode
        self.episode_triggers: set = set()
        self.episode_recurrent = False
        self.last_stop_end: Optional[float] = None     # wall at which the previous STOP episode reached NORMAL
        self.had_normal = False                        # the start-up episode (before the first NORMAL) is no fault
        self.hold_s = self.cfg.recovery_s
        self.hold_basis = ''
        self._reset_recovery()

    # ---- inputs ----------------------------------------------------------------------------------------------------
    def _reset_recovery(self):
        self.rec_since: Optional[float] = None
        self.rec_reports = 0
        self.rec_stamp0: Optional[float] = None
        self.clean_since: Optional[float] = None       # start of the current run of fully clean evaluations
        self.rec_valid0: Dict[str, Optional[int]] = {}

    @staticmethod
    def _counter(report: Report, key: str) -> Optional[int]:
        try:
            return int(report.statuses['sim_clock'][key])
        except (KeyError, TypeError, ValueError):
            return None

    def receive(self, report: Report, wall: float) -> str:
        """Classify and store one report. Returns 'accepted', 'duplicate', 'out_of_order', 'discontinuity' or
        'restart'. Only accepted, discontinuity and restart reports become the latest evidence."""
        prev = self.latest
        if prev is not None:
            ev, ev0 = self._counter(report, 'clock_events'), self._counter(prev, 'clock_events')
            sc, sc0 = self._counter(report, 'stall_count'), self._counter(prev, 'stall_count')
            restarted = ((ev is not None and ev0 is not None and ev < ev0)
                         or (sc is not None and sc0 is not None and sc < sc0))
            if restarted:
                self.counters.monitor_restarts += 1
                self._take(report, wall, R_MONITOR_RESTARTED)
                return 'restart'
            if ev is not None and ev0 is not None and ev > ev0:
                self.counters.discontinuities += 1
                self._take(report, wall, R_CLOCK_DISCONTINUITY)
                return 'discontinuity'
            if report.stamp < prev.stamp:
                self.counters.out_of_order += 1
                return 'out_of_order'
            clock = report.statuses.get('sim_clock', {}).get('state')
            if report.stamp == prev.stamp and clock == 'RUNNING':
                # same simulation time while the monitor still says RUNNING: a repeated or not-yet-detected frozen
                # report; it does not refresh the diagnostics watchdog (a reported STALLED/NO_CLOCK report does)
                self.counters.duplicates += 1
                self.latest = report
                return 'duplicate'
        self._take(report, wall, None)
        return 'accepted'

    def _take(self, report: Report, wall: float, event: Optional[str]):
        new = self.latest is None or report.stamp > self.latest.stamp
        self.latest = report
        # `wall` is the reception time (the node converts the DDS reception stamp): a backlog delivered late after a
        # stall carries its old reception times and cannot make the diagnostics look fresh (review M1)
        self.last_fresh_wall = wall if self.last_fresh_wall is None else max(self.last_fresh_wall, wall)
        self.counters.accepted += 1
        if event:
            self.pending_event = event
        if new and self.rec_since is not None:
            self.rec_reports += 1                      # recovery evidence: new reports only (advancing stamps)

    # ---- policy ----------------------------------------------------------------------------------------------------
    def _inputs(self, wall: float) -> Tuple[int, List[str], List[str], Dict[str, str], bool, bool]:
        """(demand level, reasons, triggers, input states, clean, critical_clean) for the latest report. `clean` =
        every input in its good state (no transient tolerated); `critical_clean` = clock RUNNING and LiDAR and odometry
        HEALTHY: required for recovery evidence after a STOP episode."""
        cfg = self.cfg
        level, reasons, triggers, seen = OK, [], [], {}
        clean = critical_clean = True

        def flag(lv, reason, inp):
            nonlocal level
            level = max(level, lv)
            reasons.append(reason)
            if inp not in triggers:
                triggers.append(inp)

        st = self.latest.statuses
        clock = st.get('sim_clock')
        seen['sim_clock'] = clock.get('state', 'MISSING') if clock else 'MISSING'
        if clock is None or clock.get('state') != 'RUNNING':
            critical_clean = False
        if clock is None:
            flag(LEVEL_STOP, R_MISSING % 'SIM_CLOCK', 'sim_clock')
        elif clock.get('state') == 'STALLED':
            flag(LEVEL_STOP, R_CLOCK_STALLED, 'sim_clock')
        elif clock.get('state') != 'RUNNING':
            flag(LEVEL_STOP, R_CLOCK_NOT_RUNNING, 'sim_clock')
        for name in CRITICAL + ADVISORY:
            s = st.get(name)
            bad = LEVEL_STOP if name in CRITICAL else LEVEL_DEGRADED
            state = s.get('state', 'MISSING') if s else 'MISSING'
            seen[name] = state
            hist = self.unknown_hist[name]
            hist.append((wall, state == 'UNKNOWN'))
            while hist and hist[0][0] <= wall - cfg.unknown_window_s + 1e-9:
                hist.popleft()
            if state != 'UNKNOWN':
                self.unknown_since.pop(name, None)
            if state == 'HEALTHY':
                continue
            clean = False
            if name in CRITICAL:
                critical_clean = False
            if state == 'UNKNOWN':
                t0 = self.unknown_since.setdefault(name, wall)
                duty = sum(1 for _, u in hist if u) / len(hist)
                duty_bad = len(hist) >= 5 and duty >= cfg.unknown_duty_max - 1e-9   # not on 1-4 samples
                if wall - t0 >= cfg.unknown_grace_s - 1e-9 or duty_bad:
                    flag(bad, R_STATE % (name.upper(), 'UNKNOWN'), name)
                else:
                    reasons.append(R_TRANSIENT % name.upper())
            elif state == 'MISSING':
                flag(bad, R_MISSING % name.upper(), name)
            else:                                            # STALE, INVALID or anything unexpected
                flag(bad, R_STATE % (name.upper(), state), name)
        c = st.get('yaw_rate_consistency')
        cs = c.get('state', 'MISSING') if c else 'MISSING'
        seen['yaw_rate_consistency'] = cs
        if cs != 'UNAVAILABLE':
            self.unknown_since.pop('yaw_rate_consistency', None)
        if cs != 'CONSISTENT':
            clean = False
            if cs == 'SUSPECT':
                flag(LEVEL_DEGRADED, R_INCONSISTENT, 'yaw_rate_consistency')
            elif cs == 'UNAVAILABLE':
                t0 = self.unknown_since.setdefault('yaw_rate_consistency', wall)
                if wall - t0 >= cfg.consistency_grace_s - 1e-9:
                    flag(LEVEL_DEGRADED, R_CONS_UNAVAILABLE, 'yaw_rate_consistency')
            else:
                flag(LEVEL_DEGRADED, R_MISSING % 'CONSISTENCY', 'yaw_rate_consistency')
        return level, reasons, triggers, seen, clean and level == OK, critical_clean and level < LEVEL_STOP

    def evaluate(self, wall: float) -> Decision:
        cfg = self.cfg
        if self.state_since is None:
            self.state_since = wall
        diag_age = None if self.last_fresh_wall is None else wall - self.last_fresh_wall
        seen: Dict[str, str] = {}
        crit = False
        if self.latest is None:
            level, reasons, triggers, clean = LEVEL_STOP, [R_AWAITING], ['diagnostics'], False
        elif diag_age > cfg.diag_timeout_s:
            level, reasons, triggers, clean = LEVEL_STOP, [R_DIAG_STALE], ['diagnostics'], False
            seen = {k: 'NOT_FRESH' for k in INPUTS}
        else:
            level, reasons, triggers, seen, clean, crit = self._inputs(wall)
        if self.pending_event is not None:            # the time base or the monitor changed: start over
            level = LEVEL_STOP
            reasons = [self.pending_event] + reasons
            triggers = ['sim_clock' if self.pending_event == R_CLOCK_DISCONTINUITY else 'diagnostics'] + triggers
            clean = crit = False
            self.pending_event = None

        if level == LEVEL_STOP:                         # Task 13: STOP-episode bookkeeping (adaptive policy)
            if self.stop_since is None or self.worst != LEVEL_STOP:
                self.stop_since = wall                  # a new episode (a relapse during recovery continues one)
                self.episode_triggers = set()
                self.episode_recurrent = (self.last_stop_end is not None and
                                          wall - self.last_stop_end <= cfg.recurrence_window_s)
            self.episode_triggers.update(triggers)
        new_state = self._step(level, clean, crit, wall)
        if new_state != self.state:
            self.transitions.append(Transition(wall, self.state, new_state, list(reasons)))
            self.state, self.state_since = new_state, wall
        if self.state == RECOVERY_PENDING:
            reasons = [R_RECOVERING] + reasons
        elif self.state == NORMAL and not reasons:
            reasons = [R_OK]
        v, w = self._envelope()
        lat = self.latest
        return Decision(self.state, reasons, triggers, wall, diag_age, lat.stamp if lat else None, v, w,
                        v == 0.0 and w == 0.0, level, self.state_since,
                        0.0 if self.rec_since is None else wall - self.rec_since, self.rec_reports,
                        0.0 if self.rec_stamp0 is None or lat is None else lat.stamp - self.rec_stamp0, seen,
                        self.hold_s, self.hold_basis)

    def _step(self, level: int, clean: bool, critical_clean: bool, wall: float) -> str:
        cfg = self.cfg
        state = self.state
        if not clean:
            self.clean_since = None
        elif self.clean_since is None:
            self.clean_since = wall
        if level == LEVEL_STOP:
            self.worst = LEVEL_STOP
            self._reset_recovery()
            return STOP_REQUIRED
        if level == LEVEL_DEGRADED and state in (NORMAL, DEGRADED):
            self.worst = LEVEL_DEGRADED
            self._reset_recovery()
            return DEGRADED
        if level == LEVEL_DEGRADED and state == RECOVERY_PENDING and self.worst == LEVEL_DEGRADED:
            self._reset_recovery()                     # re-escalation during recovery from a DEGRADED episode
            return DEGRADED
        if state == NORMAL:
            return NORMAL                              # level OK (transient flicker included): stay
        # STOP_REQUIRED or DEGRADED whose condition cleared, or RECOVERY_PENDING: accumulate fresh evidence.
        # After a STOP episode the clock, LiDAR and odometry must be clean (DEGRADED-level inputs allowed, they decide
        # the target); after a DEGRADED episode everything must be clean.
        after_stop = self.worst == LEVEL_STOP
        ok = critical_clean if after_stop else clean
        if not ok:
            self._reset_recovery()
            return DEGRADED if state == DEGRADED else RECOVERY_PENDING
        if self.rec_since is None:
            self.rec_since = wall
            self.rec_reports = 0
            self.rec_stamp0 = self.latest.stamp
            self.rec_valid0 = {n: self._valid(n) for n in CRITICAL}
            self.hold_s, self.hold_basis = self._hold(wall, after_stop)
        hold = self._effective_hold()
        done = (wall - self.rec_since >= hold - 1e-9 and self.rec_reports >= cfg.recovery_min_reports
                and self.latest.stamp - self.rec_stamp0 >= cfg.recovery_sim_s - 1e-9)
        if not done:
            return RECOVERY_PENDING
        if clean and wall - self.clean_since >= hold - 1e-9:
            self._reset_recovery()
            if after_stop:
                if self.had_normal:                    # only fault episodes count for recurrence
                    self.last_stop_end = wall
                self.stop_since = None
            self.had_normal = True
            self.worst = OK
            return NORMAL
        if after_stop and level == LEVEL_DEGRADED:     # clock, LiDAR, odometry recovered; a DEGRADED condition remains
            self._reset_recovery()
            if self.had_normal:                        # Task 13: the STOP episode ended; it counts for recurrence
                self.last_stop_end = wall
            self.stop_since = None
            self.worst = LEVEL_DEGRADED
            return DEGRADED
        return RECOVERY_PENDING                        # transients only: keep waiting for clean evidence

    # ---- Task 13 adaptive recovery -----------------------------------------------------------------------------------
    def _valid(self, name: str) -> Optional[int]:
        try:
            return int(self.latest.statuses[name]['valid'])
        except (KeyError, TypeError, ValueError, AttributeError):
            return None

    def _hold(self, wall: float, after_stop: bool) -> Tuple[float, str]:
        """Hold chosen when recovery evidence starts (fixed policy: always recovery_s)."""
        cfg = self.cfg
        if cfg.recovery_policy != 'adaptive':
            return cfg.recovery_s, ''
        if not after_stop or self.stop_since is None:
            return cfg.recovery_s, 'fixed:not_stop_episode'
        if not self.episode_triggers or not self.episode_triggers <= set(ADAPTIVE_TRIGGERS):
            return cfg.recovery_s, 'fixed:non_sensor_trigger(%s)' % ','.join(sorted(self.episode_triggers))
        if self.episode_recurrent:
            return cfg.recovery_s, 'fixed:recurrent'
        d = max(0.0, wall - self.stop_since)
        h = min(cfg.recovery_s, max(cfg.recovery_min_s, cfg.recovery_min_s + cfg.recovery_alpha * d))
        return h, 'adaptive:D=%.3f' % d

    def _evidence_ok(self) -> bool:
        """Positive evidence of restored update frequency on every critical sensor since recovery began."""
        cfg = self.cfg
        dsim = max(0.0, self.latest.stamp - self.rec_stamp0)
        need = {'lidar': max(cfg.lidar_min_valid, cfg.adaptive_rate_fraction * cfg.lidar_rate_hz * dsim),
                'odom': max(cfg.odom_min_valid, cfg.adaptive_rate_fraction * cfg.odom_rate_hz * dsim)}
        for n in CRITICAL:
            v0, v = self.rec_valid0.get(n), self._valid(n)
            if v0 is None or v is None or v - v0 < need[n] - 1e-9:
                return False
        return True

    def _effective_hold(self) -> float:
        if self.hold_s >= self.cfg.recovery_s - 1e-9:
            return self.cfg.recovery_s
        return self.hold_s if self._evidence_ok() else self.cfg.recovery_s

    def _envelope(self) -> Tuple[float, float]:
        cfg = self.cfg
        if self.state == NORMAL:
            return cfg.v_normal, cfg.w_normal
        if self.state == DEGRADED or (self.state == RECOVERY_PENDING and self.worst == LEVEL_DEGRADED):
            return cfg.v_degraded, cfg.w_degraded
        return 0.0, 0.0
