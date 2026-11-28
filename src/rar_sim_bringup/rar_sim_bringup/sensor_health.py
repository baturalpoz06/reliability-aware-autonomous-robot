"""Task 10A: sensor reliability monitoring core (pure Python, no ROS imports, no Gazebo).

Per-sensor health state machine plus sensor-specific structural validators. The ROS node (sensor_health_monitor.py)
only converts messages and times to the plain values used here, so everything below is unit-testable.

States (reported per sensor; transitions are a deterministic function of the observations and of `now`):
  UNKNOWN  insufficient observations: no clock yet, waiting for the first message (within the startup grace), fewer than
           `min_consecutive_valid` valid messages in a row (startup or recovery), or just after a clock discontinuity
  HEALTHY  the latest message arrived within `stale_after_s` and the last `min_consecutive_valid` messages were valid
  STALE    no message for longer than `stale_after_s` (or none at all after the startup grace)
  INVALID  the latest message is fresh but failed a structural check (non-finite critical field, malformed scan,
           non-unit quaternion, timestamp anomaly, ...)

HEALTHY means "recent and structurally valid", not "physically accurate": a biased IMU or drifting odometry that
publishes finite, well-formed values stays HEALTHY. Detecting that needs cross-sensor consistency checks (future work).

Time conventions (all in seconds on ONE clock, the monitor's ROS clock, i.e. simulation time under use_sim_time):
  arrival  when the monitor received the message (freshness is judged on arrival, not on the header stamp)
  stamp    the message header stamp (checked separately: monotonic, not in the future, not zero, bounded lag)
The only other time source is a caller-supplied monotonic wall clock (`wall_now`), used solely to notice that the
simulation clock has stopped advancing (Task 10C clock liveness, see MonitorSet).
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

UNKNOWN, HEALTHY, STALE, INVALID = 'UNKNOWN', 'HEALTHY', 'STALE', 'INVALID'
STATES = (UNKNOWN, HEALTHY, STALE, INVALID)

# Reason codes (state-level; validator problem codes are listed with each validator)
R_OK = 'OK'
R_NO_CLOCK = 'NO_CLOCK'
R_AWAITING_FIRST = 'AWAITING_FIRST_MESSAGE'
R_INSUFFICIENT_VALID = 'INSUFFICIENT_CONSECUTIVE_VALID'
R_NO_DATA = 'NO_DATA_AFTER_STARTUP_GRACE'
R_TIMEOUT = 'TIMEOUT'
R_CLOCK_BACK = 'CLOCK_JUMPED_BACKWARD'
R_CLOCK_FWD = 'CLOCK_JUMPED_FORWARD'
R_CLOCK_STALLED = 'CLOCK_STALLED'
R_AWAITING_FRESH = 'AWAITING_FRESH_DATA_AFTER_CLOCK_STALL'   # Task 10C
# clock liveness states (MonitorSet.clock_state, Task 10C)
CLOCK_NO_CLOCK, CLOCK_RUNNING, CLOCK_STALLED = 'NO_CLOCK', 'RUNNING', 'STALLED'
# timestamp problems (make a message invalid)
P_STAMP_BACKWARD = 'STAMP_NOT_MONOTONIC'
P_STAMP_FUTURE = 'STAMP_IN_FUTURE'
P_STAMP_ZERO = 'STAMP_ZERO'
P_STAMP_LAG = 'STAMP_LAG_EXCEEDED'


@dataclass
class SensorConfig:
    name: str
    stale_after_s: float                  # freshness threshold on arrival age
    startup_grace_s: float = 10.0         # UNKNOWN (not STALE) this long after the clock starts or jumps
    min_consecutive_valid: int = 2        # valid messages in a row needed for HEALTHY (startup and recovery)
    future_stamp_tolerance_s: float = 0.1  # stamp may lead arrival by at most this (clock skew allowance)
    max_stamp_lag_s: Optional[float] = None  # arrival - stamp bound; default = stale_after_s
    zero_stamp_grace_s: float = 1.0       # a zero stamp is only accepted while the clock is below this
    rate_window: int = 20                 # inter-arrival samples for the reported rate

    def __post_init__(self):
        if not (self.stale_after_s > 0 and math.isfinite(self.stale_after_s)):
            raise ValueError('%s: stale_after_s must be a positive finite number' % self.name)
        if self.min_consecutive_valid < 1:
            raise ValueError('%s: min_consecutive_valid must be >= 1' % self.name)
        if self.max_stamp_lag_s is None:
            self.max_stamp_lag_s = self.stale_after_s


@dataclass
class Status:
    sensor: str
    state: str
    reasons: List[str]
    age_s: Optional[float]                # now - last arrival (None before the first message)
    stamp_age_s: Optional[float]          # now - newest valid header stamp
    last_latency_s: Optional[float]       # arrival - stamp of the latest message
    rate_hz: Optional[float]
    received: int
    valid: int
    invalid: int
    consecutive_valid: int
    last_problems: List[str]
    notes: List[str]
    state_since: Optional[float]
    ignored_after_stall: int = 0          # Task 10C: messages not newer than the clock stall (not used as evidence)


@dataclass
class Transition:
    t: float
    sensor: str
    old: str
    new: str
    reasons: List[str]


class SensorMonitor:
    """Health of one sensor stream. Feed `observe()` per message and call `evaluate(now)` periodically."""

    def __init__(self, cfg: SensorConfig, history: int = 1000):
        self.cfg = cfg
        self.history_len = history
        self.transitions: List[Transition] = []
        self.state = UNKNOWN
        self.state_since: Optional[float] = None
        self._reset_counters()
        self.baseline: Optional[float] = None   # clock time from which the startup grace counts
        self.discontinuity: Optional[str] = None

    def _reset_counters(self):
        self.received = self.valid = self.invalid = 0
        self.consecutive_valid = 0
        self.last_arrival: Optional[float] = None
        self.last_stamp_seen: Optional[float] = None     # newest stamp of any accepted (valid) message
        self.last_latency: Optional[float] = None
        self.last_problems: List[str] = []
        self.notes: List[str] = []
        self.last_valid = False
        self.arrivals: List[float] = []
        # Task 10C: after a clock stall only messages that arrive after the frozen clock value AND carry a newer stamp
        # than any message seen before it count; (clock value at the stall, newest valid stamp then) or None
        self.fresh_gate: Optional[Tuple[float, Optional[float]]] = None
        self.ignored_after_stall = 0

    def require_fresh(self, clock_now: float):
        """Task 10C: the clock stalled at `clock_now`. Evidence from before (and during) the stall must not support a
        HEALTHY state afterwards: recovery needs `min_consecutive_valid` new messages (see observe)."""
        self.fresh_gate = (clock_now, self.last_stamp_seen)
        self.consecutive_valid = 0

    def rebaseline(self, now: float, reason: Optional[str] = None, clear: bool = False):
        """Start (or restart after a clock discontinuity) the startup grace at `now`."""
        if clear:
            self._reset_counters()
        elif reason:
            self.consecutive_valid = 0          # evidence from before a discontinuity does not count towards recovery
        self.baseline = now
        self.discontinuity = reason

    def observe(self, arrival: float, stamp: float, problems: Optional[List[str]] = None,
                notes: Optional[List[str]] = None) -> bool:
        """Record one message: its arrival time, header stamp and the validator's problem codes (empty = valid).
        Returns False if the message was ignored because it is not newer than a clock stall (Task 10C)."""
        problems = list(problems or [])
        cfg = self.cfg
        gate = self.fresh_gate
        if gate is not None and (arrival <= gate[0] or (gate[1] is not None and stamp <= gate[1])):
            self.received += 1                  # e.g. repeated or queued old messages while the clock is frozen
            self.ignored_after_stall += 1
            return False
        if self.last_stamp_seen is not None and stamp < self.last_stamp_seen:
            problems.append(P_STAMP_BACKWARD)
        if stamp > arrival + cfg.future_stamp_tolerance_s:
            problems.append(P_STAMP_FUTURE)
        if stamp == 0.0 and arrival >= cfg.zero_stamp_grace_s:
            problems.append(P_STAMP_ZERO)
        elif arrival - stamp > cfg.max_stamp_lag_s:
            problems.append(P_STAMP_LAG)
        self.received += 1
        if self.last_arrival is not None and arrival - self.last_arrival > cfg.stale_after_s:
            self.consecutive_valid = 0          # the stream was interrupted: recovery needs k fresh valid messages
        if self.last_arrival is not None and arrival >= self.last_arrival:
            self.arrivals.append(arrival - self.last_arrival)
            del self.arrivals[:-cfg.rate_window]
        self.last_arrival = arrival
        self.last_latency = arrival - stamp
        self.last_problems = problems
        self.notes = list(notes or [])
        if problems:
            self.invalid += 1
            self.consecutive_valid = 0
            self.last_valid = False
        else:
            self.valid += 1
            self.consecutive_valid += 1
            self.last_valid = True
            self.last_stamp_seen = stamp if self.last_stamp_seen is None else max(self.last_stamp_seen, stamp)
        if gate is not None and self.consecutive_valid >= cfg.min_consecutive_valid:
            self.fresh_gate = None
        return True

    def _classify(self, now: float, clock_stalled: bool = False) -> Tuple[str, List[str]]:
        cfg = self.cfg
        if self.baseline is None:
            return UNKNOWN, [R_NO_CLOCK]
        if self.last_arrival is None or (self.discontinuity and self.last_arrival < self.baseline):
            if now - self.baseline <= cfg.startup_grace_s:
                return UNKNOWN, [self.discontinuity or R_AWAITING_FIRST]
            return STALE, [R_NO_DATA]
        if now - self.last_arrival > cfg.stale_after_s:
            return STALE, [R_TIMEOUT]
        if not self.last_valid:
            return INVALID, list(self.last_problems)
        if clock_stalled:          # ages are frozen, so freshness cannot be established: never report HEALTHY
            return UNKNOWN, [R_CLOCK_STALLED]
        if self.fresh_gate is not None:
            return UNKNOWN, [R_AWAITING_FRESH]
        if self.consecutive_valid < cfg.min_consecutive_valid:
            return UNKNOWN, [R_INSUFFICIENT_VALID]
        return HEALTHY, [R_OK]

    def evaluate(self, now: float, clock_stalled: bool = False) -> Status:
        state, reasons = self._classify(now, clock_stalled)
        if state != self.state or self.state_since is None:
            if state != self.state:
                self.transitions.append(Transition(now, self.cfg.name, self.state, state, reasons))
                del self.transitions[:-self.history_len]
            self.state, self.state_since = state, now
        rate = (len(self.arrivals) / sum(self.arrivals)) if self.arrivals and sum(self.arrivals) > 0 else None
        return Status(self.cfg.name, state, reasons,
                      None if self.last_arrival is None else now - self.last_arrival,
                      None if self.last_stamp_seen is None else now - self.last_stamp_seen,
                      self.last_latency, rate, self.received, self.valid, self.invalid, self.consecutive_valid,
                      list(self.last_problems), list(self.notes), self.state_since, self.ignored_after_stall)


class MonitorSet:
    """Independent monitors for several sensors on one clock, with clock-discontinuity handling.

    - Before the first non-zero clock value every sensor is UNKNOWN (NO_CLOCK); the startup grace starts at that value.
    - Clock jumped backward (e.g. world reset): every sensor's observations are cleared and its grace restarts.
    - Clock jumped forward by more than `jump_forward_s` between two evaluations: observations made before the jump
      no longer count as fresh evidence; each sensor is UNKNOWN until it delivers again, or STALE after the grace.
    - A paused clock (simulation paused, or /clock lost) freezes all ages: nothing becomes STALE while time does not
      advance. Clock liveness is therefore judged on a monotonic wall clock supplied by the caller (`wall_now`): the
      clock is STALLED once its value has not changed for more than `clock_stall_wall_s` of wall time over at least
      `clock_stall_min_evals` consecutive evaluations (Task 10C; one late evaluation after a stall of the monitor
      process itself, which runs before the queued /clock message is processed, is therefore not enough). Only a
      change of the clock value counts, not its rate, so a slow simulation (real-time factor below 1) is not STALLED
      as long as the clock changes within the bound.
      While STALLED, a sensor that would be HEALTHY is reported UNKNOWN (CLOCK_STALLED); STALE and INVALID stay.
      When a stall starts, every sensor needs `min_consecutive_valid` messages newer than the stall (arrival after the
      frozen clock value and a newer stamp) before it can be HEALTHY again (AWAITING_FRESH_DATA_AFTER_CLOCK_STALL);
      older or repeated messages are ignored. Without new messages a sensor becomes STALE once the clock runs again.
      Before the first non-zero clock value the clock state is NO_CLOCK.
    """

    def __init__(self, configs: List[SensorConfig], jump_forward_s: float = 5.0, clock_stall_wall_s: float = 0.5,
                 clock_stall_min_evals: int = 2):
        if not (clock_stall_wall_s > 0 and math.isfinite(clock_stall_wall_s)) or clock_stall_min_evals < 1:
            raise ValueError('clock_stall_wall_s must be positive and finite, clock_stall_min_evals >= 1')
        self.monitors = {c.name: SensorMonitor(c) for c in configs}
        self.jump_forward_s = jump_forward_s
        self.clock_stall_wall_s = clock_stall_wall_s
        self.clock_stall_min_evals = clock_stall_min_evals
        self.last_now: Optional[float] = None
        self.last_progress_wall: Optional[float] = None
        self.last_eval_now: Optional[float] = None   # clock progress is judged between evaluations only
        self.no_advance_evals = 0                    # consecutive evaluations without a change of the clock value
        self.stalled = False
        self.stall_events: List[Tuple[float, float]] = []   # (wall time of detection, frozen clock value)
        self.clock_events: List[Tuple[float, str]] = []

    def _clock(self, now: float):
        if now <= 0.0:
            return False
        if self.last_now is None:
            for m in self.monitors.values():
                m.rebaseline(now)
        elif now < self.last_now:
            self.clock_events.append((now, R_CLOCK_BACK))
            for m in self.monitors.values():
                m.rebaseline(now, R_CLOCK_BACK, clear=True)
        elif now - self.last_now > self.jump_forward_s:
            self.clock_events.append((now, R_CLOCK_FWD))
            for m in self.monitors.values():
                m.rebaseline(now, R_CLOCK_FWD)
        self.last_now = now
        return True

    def observe(self, sensor: str, arrival: float, stamp: float, problems=None, notes=None) -> bool:
        """Returns False if the message was not used (no clock yet, or not newer than a clock stall)."""
        if self._clock(arrival):
            return self.monitors[sensor].observe(arrival, stamp, problems, notes)
        return False

    @property
    def clock_state(self) -> str:
        if self.last_now is None:
            return CLOCK_NO_CLOCK
        return CLOCK_STALLED if self.stalled else CLOCK_RUNNING

    def wall_since_progress(self, wall_now: float) -> Optional[float]:
        return None if self.last_progress_wall is None else wall_now - self.last_progress_wall

    def evaluate(self, now: float, wall_now: Optional[float] = None) -> Tuple[List[Status], bool]:
        # Compared with the previous EVALUATION, not with the last message arrival: arrivals stamped at the current
        # clock value would otherwise make an advancing clock look frozen (found by the node-level stall test).
        # Any change counts as progress (a backward jump is a live clock too; it is handled by _clock).
        advanced = self.last_eval_now is None or now != self.last_eval_now
        self.last_eval_now = now
        self._clock(now)
        if wall_now is not None:
            if advanced or self.last_progress_wall is None:
                self.last_progress_wall = wall_now
                self.no_advance_evals = 0
            else:
                self.no_advance_evals += 1
        # only a clock that has run can stall; before the first clock value the state is NO_CLOCK (not stalled)
        stalled = (wall_now is not None and self.last_now is not None and self.last_progress_wall is not None
                   and wall_now - self.last_progress_wall > self.clock_stall_wall_s
                   and self.no_advance_evals >= self.clock_stall_min_evals)
        if stalled and not self.stalled:
            # nothing from before the stall counts after it
            self.stall_events.append((wall_now, now))
            for m in self.monitors.values():
                m.require_fresh(now)
        self.stalled = stalled
        return [m.evaluate(now, stalled) for m in self.monitors.values()], stalled


# ---------------------------------------------------------------------------------------------------------------------
# Structural validators. They read message-like objects through attributes only (real ROS messages or test doubles)
# and return (problems, notes): problems make the message INVALID, notes are informational.

def _finite(*xs):
    return all(isinstance(x, (int, float)) and math.isfinite(x) for x in xs)


def _quat_problem(q, tol):
    if not _finite(q.x, q.y, q.z, q.w):
        return 'NONFINITE'
    n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    return None if abs(n - 1.0) <= tol else 'NOT_UNIT'


@dataclass
class ScanLimits:
    max_nan_fraction: float = 0.5    # more NaN ranges than this fraction -> SCAN_TOO_MANY_NAN
    count_tolerance: int = 1         # allowed difference between len(ranges) and the angle-derived count


def validate_scan(msg, lim: ScanLimits = ScanLimits()):
    """LaserScan, REP 117 aware: +inf (no return within range_max) and -inf (closer than range_min) are valid values;
    NaN is an erroneous measurement. Problems: FRAME_ID_EMPTY, SCAN_META_NONFINITE, SCAN_ANGLES_INCONSISTENT,
    SCAN_RANGE_LIMITS, SCAN_EMPTY, SCAN_COUNT_MISMATCH, SCAN_INTENSITY_COUNT, SCAN_TOO_MANY_NAN,
    SCAN_NO_USABLE_RANGES."""
    p, notes = [], []
    if not msg.header.frame_id:
        p.append('FRAME_ID_EMPTY')
    if not _finite(msg.angle_min, msg.angle_max, msg.angle_increment, msg.range_min, msg.range_max,
                   msg.time_increment, msg.scan_time):
        p.append('SCAN_META_NONFINITE')
        return p, notes
    span = msg.angle_max - msg.angle_min
    if msg.angle_increment == 0 or (span != 0 and (span > 0) != (msg.angle_increment > 0)):
        p.append('SCAN_ANGLES_INCONSISTENT')
    if msg.range_min < 0 or msg.range_max <= msg.range_min:
        p.append('SCAN_RANGE_LIMITS')
    ranges = msg.ranges
    n = len(ranges)
    if n == 0:
        p.append('SCAN_EMPTY')
        return p, notes
    if msg.angle_increment != 0 and 'SCAN_ANGLES_INCONSISTENT' not in p:
        expected = int(round(span / msg.angle_increment)) + 1
        if abs(n - expected) > lim.count_tolerance:
            p.append('SCAN_COUNT_MISMATCH')
    if len(msg.intensities) not in (0, n):
        p.append('SCAN_INTENSITY_COUNT')
    nan = usable = inf = 0
    lo, hi = msg.range_min, msg.range_max
    for r in ranges:
        if r != r:
            nan += 1
        elif math.isinf(r):
            inf += 1
        elif lo <= r <= hi:
            usable += 1
    if nan > lim.max_nan_fraction * n:
        p.append('SCAN_TOO_MANY_NAN')
    if usable + inf == 0:
        p.append('SCAN_NO_USABLE_RANGES')
    out_of_limits = n - nan - inf - usable
    if out_of_limits:
        notes.append('SCAN_FINITE_OUT_OF_LIMITS=%d' % out_of_limits)
    if inf:
        notes.append('SCAN_INF=%d' % inf)
    return p, notes


@dataclass
class ImuLimits:
    quat_norm_tol: float = 0.01
    max_angular_velocity: float = 35.0      # rad/s (about 2000 deg/s, a common gyro full scale)
    max_linear_acceleration: float = 157.0  # m/s^2 (16 g, a common accelerometer full scale)


def validate_imu(msg, lim: ImuLimits = ImuLimits()):
    """sensor_msgs/Imu (REP 145: covariance[0] == -1 marks a field as not provided, which skips its check).
    Problems: FRAME_ID_EMPTY, IMU_ORIENTATION_NONFINITE, IMU_ORIENTATION_NOT_UNIT, IMU_GYRO_NONFINITE,
    IMU_GYRO_OUT_OF_RANGE, IMU_ACCEL_NONFINITE, IMU_ACCEL_OUT_OF_RANGE, IMU_COVARIANCE_NONFINITE. The magnitude bounds
    are sensor full-scale plausibility limits, not accuracy checks."""
    p, notes = [], []
    if not msg.header.frame_id:
        p.append('FRAME_ID_EMPTY')
    if msg.orientation_covariance[0] != -1:
        qp = _quat_problem(msg.orientation, lim.quat_norm_tol)
        if qp:
            p.append('IMU_ORIENTATION_' + qp)
    else:
        notes.append('IMU_ORIENTATION_NOT_PROVIDED')
    for label, v, cov, bound in (('GYRO', msg.angular_velocity, msg.angular_velocity_covariance,
                                  lim.max_angular_velocity),
                                 ('ACCEL', msg.linear_acceleration, msg.linear_acceleration_covariance,
                                  lim.max_linear_acceleration)):
        if cov[0] == -1:
            notes.append('IMU_%s_NOT_PROVIDED' % label)
            continue
        if not _finite(v.x, v.y, v.z):
            p.append('IMU_%s_NONFINITE' % label)
        elif math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z) > bound:
            p.append('IMU_%s_OUT_OF_RANGE' % label)
    if not all(_finite(c) for cov in (msg.orientation_covariance, msg.angular_velocity_covariance,
                                      msg.linear_acceleration_covariance) for c in cov):
        p.append('IMU_COVARIANCE_NONFINITE')
    return p, notes


@dataclass
class OdomLimits:
    quat_norm_tol: float = 0.01
    max_linear_speed: float = 5.0     # m/s, structural plausibility (TurtleBot3 Waffle limit is 0.26 m/s)
    max_angular_speed: float = 20.0   # rad/s


def validate_odom(msg, lim: OdomLimits = OdomLimits()):
    """nav_msgs/Odometry. Problems: FRAME_ID_EMPTY, ODOM_CHILD_FRAME_EMPTY, ODOM_POSITION_NONFINITE,
    ODOM_ORIENTATION_NONFINITE, ODOM_ORIENTATION_NOT_UNIT, ODOM_TWIST_NONFINITE, ODOM_TWIST_OUT_OF_RANGE,
    ODOM_COVARIANCE_NONFINITE. An all-zero covariance is only a note (known Week 1 property of the DiffDrive plugin)."""
    p, notes = [], []
    if not msg.header.frame_id:
        p.append('FRAME_ID_EMPTY')
    if not msg.child_frame_id:
        p.append('ODOM_CHILD_FRAME_EMPTY')
    pos = msg.pose.pose.position
    if not _finite(pos.x, pos.y, pos.z):
        p.append('ODOM_POSITION_NONFINITE')
    qp = _quat_problem(msg.pose.pose.orientation, lim.quat_norm_tol)
    if qp:
        p.append('ODOM_ORIENTATION_' + qp)
    lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
    if not _finite(lin.x, lin.y, lin.z, ang.x, ang.y, ang.z):
        p.append('ODOM_TWIST_NONFINITE')
    elif (math.sqrt(lin.x ** 2 + lin.y ** 2 + lin.z ** 2) > lim.max_linear_speed
          or math.sqrt(ang.x ** 2 + ang.y ** 2 + ang.z ** 2) > lim.max_angular_speed):
        p.append('ODOM_TWIST_OUT_OF_RANGE')
    covs = list(msg.pose.covariance) + list(msg.twist.covariance)
    if not all(_finite(c) for c in covs):
        p.append('ODOM_COVARIANCE_NONFINITE')
    elif all(c == 0 for c in covs):
        notes.append('ODOM_COVARIANCE_ALL_ZERO')
    return p, notes


VALIDATORS = {'lidar': validate_scan, 'imu': validate_imu, 'odom': validate_odom}

# Initial freshness thresholds, derived from the measured Week 1 rates (docs/SIMULATION_BASELINE.md, sim time):
#   /scan 5 Hz (max observed gap 0.201 s)  -> 0.5 s  = 2.5 nominal periods, 2.5x the max observed gap
#   /odom 27.8 Hz (period 0.036 s)         -> 0.15 s = about 4 nominal periods
#   /imu 200 Hz (max observed gap 0.006 s) -> 0.05 s = 10 nominal periods, 8x the max observed gap
# The IMU margin is wider in periods because the monitor's own callback latency (a Python executor on a loaded
# machine) dominates at 5 ms periods. All three are parameters of the ROS node.
DEFAULT_STALE_AFTER = {'lidar': 0.5, 'imu': 0.05, 'odom': 0.15}
NOMINAL_RATE_HZ = {'lidar': 5.0, 'imu': 200.0, 'odom': 27.78}


def default_configs(**overrides):
    return [SensorConfig(name, overrides.get(name, DEFAULT_STALE_AFTER[name])) for name in ('lidar', 'imu', 'odom')]
