"""Task 10B: yaw-rate consistency between the IMU gyro and wheel odometry (pure Python, no ROS imports).

Residual, per odometry sample k with header stamps t_{k-1} < t_k:

    r_k = mean(imu.angular_velocity.z over stamps in (t_{k-1} - lag, t_k - lag])  -  odom.twist.angular.z(t_k)

Both are rad/s about the body z axis (imu_link and base_footprint have the same orientation in this model; the
Week 1 rotation test measured IMU wz within 2.2e-6 rad/s of ground truth). The IMU is averaged over the odometry
interval so that both sides describe the same time span; `lag_s` can shift the IMU window if the odometry velocity is
delayed (default 0: not compensated).

Sources (traced in docs/SENSOR_CONSISTENCY.md): the IMU rate comes from the simulated rigid-body motion plus Gaussian
noise; the odometry rate comes from DiffDrive's wheel-joint kinematics. Nothing fuses them, so a persistent residual
shows that the body rate and the wheel kinematics DISAGREE. It does not show which one is wrong: an IMU bias, an
odometry offset, wheel slip and a wrong wheel geometry all look alike.

States
  UNAVAILABLE  not enough trustworthy evidence: an input is not HEALTHY in the Task 10A monitor, no residual yet,
               no recent residual, too few IMU samples in the interval, just after a reset (clock discontinuity), or
               the simulation clock is stalled (Task 10C: residual ages cannot grow on a frozen clock, so the time
               basis is not trustworthy; all evidence is discarded)
  CONSISTENT   |r| stayed within `clear_tolerance` for `persist_off_s` (also required after startup and recovery)
  SUSPECT      |r| stayed above `tolerance` for `persist_on_s`; or (optional) the IMU value has been bit-identical for
               `imu_frozen_count` samples, which a noise-modelled gyro never does
Between the two tolerances the accumulators hold (hysteresis); single spikes shorter than `persist_on_s` are ignored.
"""

from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Tuple

CONSISTENT, SUSPECT, UNAVAILABLE = 'CONSISTENT', 'SUSPECT', 'UNAVAILABLE'

R_NO_RESIDUAL = 'NO_RESIDUAL_YET'
R_INSUFFICIENT = 'INSUFFICIENT_CONSISTENT_EVIDENCE'
R_NO_RECENT = 'NO_RECENT_RESIDUAL'
R_RESIDUAL_HIGH = 'RESIDUAL_EXCEEDS_TOLERANCE'
R_RESIDUAL_OK = 'RESIDUAL_WITHIN_TOLERANCE'
R_IMU_FROZEN = 'IMU_VALUE_FROZEN'
R_RESET = 'RESET'
R_STAMP_BACK = 'STAMP_DISCONTINUITY'
R_IMU_SPARSE = 'IMU_SAMPLES_INSUFFICIENT'
R_CLOCK_STALLED = 'CLOCK_STALLED'                 # Task 10C


@dataclass
class ConsistencyConfig:
    tolerance_rad_s: float = 0.05        # SUSPECT threshold on |r|
    clear_tolerance_rad_s: float = 0.03  # CONSISTENT threshold on |r| (hysteresis band in between)
    persist_on_s: float = 0.5            # |r| > tolerance this long (odometry-stamp time) -> SUSPECT
    persist_off_s: float = 0.5           # |r| <= clear_tolerance this long -> CONSISTENT
    lag_s: float = 0.0                   # IMU window shift to compensate an odometry velocity delay
    min_imu_samples: int = 2             # per odometry interval
    max_interval_s: float = 0.2          # longer odometry intervals are not used (gap)
    max_residual_age_s: float = 0.5      # no usable residual for this long -> UNAVAILABLE
    imu_buffer_s: float = 2.0
    imu_frozen_count: int = 40           # 0 disables; 40 samples = 0.2 s at 200 Hz

    def __post_init__(self):
        if not 0 < self.clear_tolerance_rad_s <= self.tolerance_rad_s:
            raise ValueError('need 0 < clear_tolerance <= tolerance')
        if self.persist_on_s <= 0 or self.persist_off_s <= 0:
            raise ValueError('persistence windows must be positive')


@dataclass
class Residual:
    t: float
    r: float
    imu_mean: float
    odom: float
    n_imu: int


@dataclass
class ConsistencyStatus:
    state: str
    reasons: List[str]
    residual: Optional[float]
    imu_mean: Optional[float]
    odom: Optional[float]
    exceed_s: float
    clear_s: float
    residuals_used: int
    residuals_rejected: int
    max_abs_residual: Optional[float]
    state_since: Optional[float]


@dataclass
class Transition:
    t: float
    old: str
    new: str
    reasons: List[str]


@dataclass
class YawRateConsistency:
    cfg: ConsistencyConfig = field(default_factory=ConsistencyConfig)

    def __post_init__(self):
        self.transitions: List[Transition] = []
        self.state = UNAVAILABLE
        self.state_since: Optional[float] = None
        self.reset(None)

    def reset(self, reason: Optional[str] = R_RESET):
        """Forget all evidence (clock discontinuity, input fault). The next decision needs fresh residuals."""
        self.imu: Deque[Tuple[float, float]] = deque()
        self.pending_odom: Deque[Tuple[float, float]] = deque()
        self.last_odom_stamp: Optional[float] = None
        self.last_residual: Optional[Residual] = None
        self.exceed_s = self.clear_s = 0.0
        self.decision: Optional[str] = None          # CONSISTENT / SUSPECT once evidence suffices
        self.decision_reasons: List[str] = []
        self.used = self.rejected = 0
        self.max_abs: Optional[float] = None
        self.frozen_run = 0
        self.last_imu_value: Optional[float] = None
        self.reset_reason = reason
        self.last_reject: Optional[str] = None

    # ---- inputs (valid messages only; invalid ones are the Task 10A monitor's business) --------------------------
    def add_imu(self, stamp: float, wz: float):
        if self.imu and stamp < self.imu[-1][0]:
            self.reset(R_STAMP_BACK)
        self.imu.append((stamp, wz))
        while self.imu and self.imu[0][0] < stamp - self.cfg.imu_buffer_s:
            self.imu.popleft()
        if self.cfg.imu_frozen_count:
            self.frozen_run = self.frozen_run + 1 if wz == self.last_imu_value else 1
            self.last_imu_value = wz
        self._process_pending()

    def add_odom(self, stamp: float, wz: float):
        if self.last_odom_stamp is not None and stamp <= self.last_odom_stamp:
            if stamp < self.last_odom_stamp:
                self.reset(R_STAMP_BACK)
            else:
                return                                   # duplicate stamp: no new interval
        self.pending_odom.append((stamp, wz))
        self._process_pending()

    # ---- residuals ------------------------------------------------------------------------------------------------
    def _process_pending(self):
        """Compute residuals for odometry samples whose IMU window is complete (an IMU sample at or after its end)."""
        while self.pending_odom:
            t, wz = self.pending_odom[0]
            end = t - self.cfg.lag_s
            if not self.imu or self.imu[-1][0] < end:
                return                                   # wait for the IMU stream to cover the interval
            self.pending_odom.popleft()
            prev = self.last_odom_stamp
            self.last_odom_stamp = t
            if prev is None:
                continue                                 # the first sample only opens an interval
            if t - prev > self.cfg.max_interval_s:
                self.rejected += 1
                self.last_reject = 'ODOM_INTERVAL_TOO_LONG'
                continue
            start = prev - self.cfg.lag_s
            window = [w for s, w in self.imu if start < s <= end]
            if len(window) < self.cfg.min_imu_samples:
                self.rejected += 1
                self.last_reject = R_IMU_SPARSE
                continue
            mean = sum(window) / len(window)
            self._decide(Residual(t, mean - wz, mean, wz, len(window)), t - prev)

    def _decide(self, res: Residual, dt: float):
        cfg = self.cfg
        self.last_residual = res
        self.used += 1
        a = abs(res.r)
        self.max_abs = a if self.max_abs is None else max(self.max_abs, a)
        if a > cfg.tolerance_rad_s:
            self.exceed_s += dt
            self.clear_s = 0.0
        elif a <= cfg.clear_tolerance_rad_s:
            self.clear_s += dt
            self.exceed_s = 0.0
        # in the hysteresis band both accumulators hold
        if self.exceed_s >= cfg.persist_on_s - 1e-9:
            self.decision, self.decision_reasons = SUSPECT, [R_RESIDUAL_HIGH]
        elif self.clear_s >= cfg.persist_off_s - 1e-9:
            self.decision, self.decision_reasons = CONSISTENT, [R_RESIDUAL_OK]

    # ---- evaluation -------------------------------------------------------------------------------------------------
    def evaluate(self, now: float, imu_healthy: bool, odom_healthy: bool,
                 input_reasons: Optional[List[str]] = None, clock_stalled: bool = False) -> ConsistencyStatus:
        """`now` is in the same clock as the stamps. Inputs that are not HEALTHY, or a stalled clock (Task 10C), make
        the check UNAVAILABLE and discard the accumulated evidence, so a decision afterwards rests on fresh
        residuals."""
        reasons: List[str]
        if clock_stalled:
            state = UNAVAILABLE
            reasons = [R_CLOCK_STALLED] + list(input_reasons or [])
            self.reset(None)
        elif not (imu_healthy and odom_healthy):
            state = UNAVAILABLE
            reasons = list(input_reasons or []) or ['INPUT_NOT_HEALTHY']
            self.reset(None)
        elif self.cfg.imu_frozen_count and self.frozen_run >= self.cfg.imu_frozen_count:
            state, reasons = SUSPECT, [R_IMU_FROZEN]
        elif self.last_residual is None:
            state = UNAVAILABLE
            reasons = [self.reset_reason or R_NO_RESIDUAL] + ([self.last_reject] if self.last_reject else [])
        elif now - self.last_residual.t > self.cfg.max_residual_age_s:
            state, reasons = UNAVAILABLE, [R_NO_RECENT] + ([self.last_reject] if self.last_reject else [])
        elif self.decision is None:
            state, reasons = UNAVAILABLE, [R_INSUFFICIENT]
        else:
            state, reasons = self.decision, list(self.decision_reasons)
        if state != self.state or self.state_since is None:
            if state != self.state:
                self.transitions.append(Transition(now, self.state, state, reasons))
            self.state, self.state_since = state, now
        lr = self.last_residual
        return ConsistencyStatus(state, reasons, lr and lr.r, lr and lr.imu_mean, lr and lr.odom, self.exceed_s,
                                 self.clear_s, self.used, self.rejected, self.max_abs, self.state_since)
