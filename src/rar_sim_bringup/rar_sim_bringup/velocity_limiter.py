"""Task 11B: reliability-aware velocity limiter, core (pure Python, no ROS imports).

Turns the Task 11A supervisor decision into a velocity bound for each command of the existing chain. It can only reduce
a command: every output is the input multiplied by one common factor in [0, 1] (so the commanded curvature, i.e. the
ratio of linear to angular velocity, is kept, and the sign of each component never changes), or zero.

Envelope by decision (the minimum of the supervisor's proposed envelope and this table, so a malformed or inflated
envelope cannot raise it):
  NORMAL            v_normal / w_normal (the existing velocity-smoother limits)
  DEGRADED          v_degraded / w_degraded
  RECOVERY_PENDING  at most the DEGRADED envelope, zero when the supervisor says stop_required (after a STOP episode)
  STOP_REQUIRED     zero
Zero as well when there is no decision, when it is older than `decision_timeout_s` (judged on BOTH the receipt time here
and the supervisor's own monotonic decision time, which is comparable because both run on one host), when the latest
decision message was malformed, or when the input command is not finite. Duplicate and out-of-order decisions (by the
supervisor's decision time) are ignored and do not refresh the decision age.

Task 11B.1, conservative upward release. A reduction is always immediate. When the envelope RELAXES (any observed cap
rises above the previously observed cap: after STOP, DEGRADED, a stale/malformed decision, a publisher-count fault or a
non-finite command) the limiter enters recovery. In recovery the common factor is additionally bounded so that, per
emitted command, the speed in the direction of the new input grows by at most

    recovery_accel_{v,w} * min(now - t_last_emitted, recovery_credit_s)

over the component of the last EMITTED command that points along the new input (a reversed component contributes
zero, so current speed is never credit for a sign reversal). Defaults equal the Nav2 velocity smoother (20 Hz, max_accel
0.5 m/s^2 and 1.0 rad/s^2), and the credit is at most one smoother period (0.05 s); these are also hard ceilings.
The credit interval is consumed by every emission (including zeros) and the anchor time never moves backwards, so
several callbacks in the same interval, a backwards clock or a gapped command can never earn more than that. After a
command gap longer than `recovery_gap_s` the anchor is zero (the actuator watchdog has stopped the drive). A zero
output (actual zero input, restrictive reevaluation to zero, bad command, permission loss) re-anchors at zero because
it becomes the last emitted command. Recovery ends once the limiter no longer holds a non-zero input back. Without a
relaxation, behaviour is unchanged from Task 11B.

The core assumes every `limit()` result is published, and the node reports each zero it publishes on its own
(`note_zero`). `must_stop(now)` says whether one zero must be sent now (zero envelope while the last emission moved).

Provenance limitation: a decision is accepted by status name and content only; nothing authenticates the publisher.
The node reports how many publishers the decision topic has (`set_publisher_count`); anything but exactly one makes the
limiter output zero (none matched, or two supervisors that would otherwise interleave; review M2).
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

NORMAL, DEGRADED, STOP_REQUIRED, RECOVERY_PENDING = 'NORMAL', 'DEGRADED', 'STOP_REQUIRED', 'RECOVERY_PENDING'

R_OK = 'OK'
R_NO_DECISION = 'NO_DECISION'
R_STALE = 'DECISION_STALE'
R_MALFORMED = 'DECISION_MALFORMED'
R_STOP = 'STOP_REQUIRED'
R_RECOVERY_STOP = 'RECOVERY_PENDING_STOP'
R_NONFINITE = 'INPUT_NONFINITE'
R_PUBLISHERS = 'DECISION_PUBLISHERS_NOT_ONE'
R_RAMP = 'RECOVERY_RAMP'             # output held below the envelope by the upward rate bound
FUTURE_TOLERANCE_S = 0.05            # a decision time this far ahead of our monotonic clock is malformed

# Ceilings of the recovery rate bound: params/nav2_params.yaml velocity_smoother (smoothing_frequency 20 Hz,
# max_accel [0.5, 0.0, 1.0]). A configuration may only be more conservative.
RECOVERY_ACCEL_V_CEILING = 0.5       # m/s^2
RECOVERY_ACCEL_W_CEILING = 1.0       # rad/s^2
RECOVERY_CREDIT_CEILING_S = 0.05     # one smoother period
RAMP_REL_TOL = 1e-9                  # relative float tolerance when deciding that the ramp has caught up


def _pos_finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) and x > 0


@dataclass
class LimiterConfig:
    decision_timeout_s: float = 0.25      # 5 supervisor periods (Task 11A design)
    v_normal: float = 0.15                # = velocity_smoother max_velocity x (params/nav2_params.yaml)
    w_normal: float = 0.5                 # = velocity_smoother max_velocity theta
    v_degraded: float = 0.075             # = Task 11A DEGRADED envelope
    w_degraded: float = 0.25
    recovery_accel_v: float = 0.5         # = velocity_smoother max_accel x (ceiling)
    recovery_accel_w: float = 1.0         # = velocity_smoother max_accel theta (ceiling)
    recovery_credit_s: float = 0.05       # = one 20 Hz smoother period (ceiling)
    recovery_gap_s: float = 0.25          # = actuator watchdog timeout: after a longer gap the anchor is zero

    def __post_init__(self):
        if not (self.decision_timeout_s > 0 and math.isfinite(self.decision_timeout_s)):
            raise ValueError('decision_timeout_s must be positive and finite')
        if not (0 <= self.v_degraded <= self.v_normal and 0 <= self.w_degraded <= self.w_normal):
            raise ValueError('degraded envelope must lie within the normal envelope')
        if not (_pos_finite(self.recovery_accel_v) and self.recovery_accel_v <= RECOVERY_ACCEL_V_CEILING):
            raise ValueError('recovery_accel_v must be in (0, %g]' % RECOVERY_ACCEL_V_CEILING)
        if not (_pos_finite(self.recovery_accel_w) and self.recovery_accel_w <= RECOVERY_ACCEL_W_CEILING):
            raise ValueError('recovery_accel_w must be in (0, %g]' % RECOVERY_ACCEL_W_CEILING)
        if not (_pos_finite(self.recovery_credit_s) and self.recovery_credit_s <= RECOVERY_CREDIT_CEILING_S):
            raise ValueError('recovery_credit_s must be in (0, %g]' % RECOVERY_CREDIT_CEILING_S)
        if not (_pos_finite(self.recovery_gap_s) and self.recovery_gap_s >= self.recovery_credit_s):
            raise ValueError('recovery_gap_s must be finite and at least recovery_credit_s')


@dataclass
class Decision:
    state: str
    v_max: float
    w_max: float
    stop_required: bool
    decision_wall: float                  # the supervisor's time.monotonic() when it decided


def parse_decision(kv) -> Tuple[Optional[Decision], str]:
    """Key/values of a `rar_supervisor: decision` status -> (Decision, 'OK') or (None, problem)."""
    try:
        state = kv['state']
        if state not in (NORMAL, DEGRADED, STOP_REQUIRED, RECOVERY_PENDING):
            return None, 'UNKNOWN_STATE'
        v, w, t = float(kv['v_max_mps']), float(kv['w_max_radps']), float(kv['decision_wall_s'])
        stop = kv['stop_required']
        if stop not in ('true', 'false'):
            return None, 'BAD_STOP_FLAG'
    except (KeyError, TypeError, ValueError):
        return None, 'MISSING_OR_UNPARSABLE_KEY'
    if not all(math.isfinite(x) for x in (v, w, t)) or v < 0 or w < 0:
        return None, 'BAD_NUMBER'
    return Decision(state, v, w, stop == 'true', t), R_OK


CLOCK_STEP_EPS_NS = 1_000_000        # realtime-monotonic offset change between two samples that counts as a step


class ReceptionClock:
    """DDS reception stamp (CLOCK_REALTIME ns: Fast DDS 2.14 Time_t::now() is std::chrono::system_clock) -> a
    time.monotonic() value, without assuming that the realtime-monotonic offset stayed constant since reception.

    On this host systemd-timesyncd steps CLOCK_REALTIME by about +2.9 s every 32 s (Task 11B.1 session b05: +2.89 s
    and +3.01 s; a step between DDS reception and the callback aged a valid decision by 3 s -> false
    DECISION_TIME_IN_FUTURE stop). The offset is sampled at every call (`sample` from the node timer as well) and kept
    as runs of a constant offset. A stamp is converted with each run's offset; a candidate counts only where that
    offset can have been in force (not before the last sample of the previous run, not after the first sample of the
    next run, never after now). The OLDEST consistent candidate is returned, so an age is never underestimated; with
    no consistent candidate the age is unknown and -inf (stale) is returned. Without a step this equals
    `mono_now - max(0, real_now - received)`, except that a stamp more than CLOCK_STEP_EPS_NS in the future is now
    inconsistent (-inf, stale) instead of 'received now'. A missing stamp (0/None) is still 'received now'.

    Residual limit (review m4): only `keep_runs` offset runs are kept. A message still in flight after its run was
    dropped, combined with a later BACKWARD step, could get a candidate younger than the truth; that needs a backward
    step and >= keep_runs steps during one message's flight (minutes at the observed 32 s cadence; only forward steps
    were observed on this host)."""

    def __init__(self, keep_runs: int = 8):
        self.runs = []                       # [first_mono, last_mono, offset_ns], oldest first
        self.floor = -math.inf               # last sample of the newest dropped run
        self.keep_runs = keep_runs
        self.steps = 0                       # offset changes seen (diagnostic)
        self.last_step_ns = 0

    def sample(self, mono_now: float, real_now_ns: int):
        off = real_now_ns - round(mono_now * 1e9)
        run = self.runs[-1] if self.runs else None
        if run is not None and abs(off - run[2]) <= CLOCK_STEP_EPS_NS:
            run[1], run[2] = mono_now, off   # follows NTP slew (<= 500 ppm) between samples
            return
        if run is not None:
            self.steps += 1
            self.last_step_ns = off - run[2]
        self.runs.append([mono_now, mono_now, off])
        if len(self.runs) > self.keep_runs:
            self.floor = self.runs.pop(0)[1]

    def reception(self, received_ns: Optional[int], mono_now: float, real_now_ns: int) -> float:
        self.sample(mono_now, real_now_ns)
        if not received_ns:
            return mono_now
        eps, best = CLOCK_STEP_EPS_NS * 1e-9, None
        for i, (_, _, off) in enumerate(self.runs):
            t = (received_ns - off) * 1e-9
            lo = self.runs[i - 1][1] if i else self.floor
            hi = self.runs[i + 1][0] if i + 1 < len(self.runs) else mono_now
            if lo - eps <= t <= hi + eps:
                best = t if best is None else min(best, t)
        return -math.inf if best is None else min(best, mono_now)


ZERO3 = (0.0, 0.0, 0.0)


def _norm(x):
    return math.sqrt(sum(a * a for a in x))


class VelocityLimiter:
    """Deterministic: `receive(decision, rx_wall)` per decision message, `limit(cmd, now)` per command. All times are
    time.monotonic() values of one host."""

    def __init__(self, cfg: Optional[LimiterConfig] = None):
        self.cfg = cfg or LimiterConfig()
        self.decision: Optional[Decision] = None
        self.rx_wall: Optional[float] = None
        self.malformed: Optional[str] = None
        self.newest_wall: Optional[float] = None       # newest decision time ever accepted (kept across malformed)
        self.publishers: Optional[int] = None          # decision-topic publisher count from the node (None: unknown)
        self.prev_env: Optional[Tuple[float, float]] = None    # last observed cap (v, w)
        self.recovering = False                        # upward rate bound active
        self.prev_lin, self.prev_ang = ZERO3, ZERO3    # last emitted command
        self.prev_t: Optional[float] = None            # latest monotonic emission time (never moves backwards)
        self.counts = {'accepted': 0, 'duplicate': 0, 'out_of_order': 0, 'malformed': 0, 'commands': 0,
                       'limited': 0, 'zeroed': 0, 'nonfinite': 0, 'ramp_limited': 0, 'recoveries': 0,
                       'recovered': 0, 'gap_reanchors': 0, 'stop_zeros': 0}

    # ---- decisions ----------------------------------------------------------------------------------------------

    def receive(self, decision: Optional[Decision], rx_wall: float, problem: str = R_OK,
                now: Optional[float] = None) -> str:
        now = rx_wall if now is None else now
        if self.prev_env is not None:
            self.observe(now)                          # the cap in force just before this message (e.g. stale)
        if decision is None:
            self.counts['malformed'] += 1
            self.malformed = problem
            self.decision = None                      # nothing trustworthy any more
            self.observe(now)
            return 'malformed'
        if decision.decision_wall > rx_wall + FUTURE_TOLERANCE_S:
            self.counts['malformed'] += 1
            self.malformed = 'DECISION_TIME_IN_FUTURE'
            self.decision = None
            self.observe(now)
            return 'malformed'
        if self.newest_wall is not None:               # ordering memory survives a malformed message (review M2)
            if decision.decision_wall == self.newest_wall:
                self.counts['duplicate'] += 1
                return 'duplicate'
            if decision.decision_wall < self.newest_wall:
                self.counts['out_of_order'] += 1
                return 'out_of_order'
        self.decision, self.rx_wall, self.malformed = decision, rx_wall, None
        self.newest_wall = decision.decision_wall
        self.counts['accepted'] += 1
        self.observe(now)
        return 'accepted'

    def set_publisher_count(self, n: int):
        self.publishers = n

    def envelope(self, now: float) -> Tuple[float, float, str]:
        """(v_max, w_max, reason) at monotonic time `now`. Pure: records nothing."""
        cfg, d = self.cfg, self.decision
        if self.publishers is not None and self.publishers != 1:     # none matched, or competing supervisors
            return 0.0, 0.0, R_PUBLISHERS
        if d is None:
            return 0.0, 0.0, (R_MALFORMED if self.malformed else R_NO_DECISION)
        if now - self.rx_wall > cfg.decision_timeout_s or now - d.decision_wall > cfg.decision_timeout_s:
            return 0.0, 0.0, R_STALE
        if d.state == STOP_REQUIRED or d.stop_required:
            return 0.0, 0.0, (R_STOP if d.state == STOP_REQUIRED else R_RECOVERY_STOP)
        if d.state == NORMAL:
            return min(d.v_max, cfg.v_normal), min(d.w_max, cfg.w_normal), R_OK
        return min(d.v_max, cfg.v_degraded), min(d.w_max, cfg.w_degraded), d.state    # DEGRADED, RECOVERY_PENDING

    def _note_cap(self, v: float, w: float):
        pe = self.prev_env
        if pe is not None and (v > pe[0] or w > pe[1]):          # the cap relaxed: bound the upward release
            if not self.recovering:
                self.counts['recoveries'] += 1
            self.recovering = True
        self.prev_env = (v, w)

    def observe(self, now: float) -> Tuple[float, float, str]:
        """envelope(now), recorded as the cap in force (relaxation detection)."""
        v, w, reason = self.envelope(now)
        self._note_cap(v, w)
        return v, w, reason

    # ---- emissions ----------------------------------------------------------------------------------------------

    @property
    def moving(self) -> bool:
        return any(x != 0.0 for x in self.prev_lin + self.prev_ang)

    def _emit(self, lin, ang, now):
        self.prev_lin, self.prev_ang = tuple(lin), tuple(ang)
        self.prev_t = now if self.prev_t is None else max(self.prev_t, now)     # a credited interval stays used

    def must_stop(self, now: float) -> bool:
        """True when the envelope is zero now and the last emitted command moved: publish ONE zero, then note_zero."""
        v, w, _ = self.observe(now)
        return v == 0.0 and w == 0.0 and self.moving

    def note_zero(self, now: float):
        """The node published a zero command (decision callback or timer) at `now`."""
        self.counts['stop_zeros'] += 1
        self._emit(ZERO3, ZERO3, now)

    def _ramp_factor(self, lin, ang, v, w, now) -> float:
        cfg = self.cfg
        if self.prev_t is None or now - self.prev_t > cfg.recovery_gap_s:
            self.counts['gap_reanchors'] += 1
            plin, pang, credit = ZERO3, ZERO3, cfg.recovery_credit_s
        else:
            plin, pang = self.prev_lin, self.prev_ang
            credit = min(max(0.0, now - self.prev_t), cfg.recovery_credit_s)
        k = math.inf
        if v > 0:
            base = max(0.0, sum(p * x for p, x in zip(plin, lin)) / v)     # last speed along the new direction
            k = min(k, (base + cfg.recovery_accel_v * credit) / v)
        if w > 0:
            base = max(0.0, sum(p * x for p, x in zip(pang, ang)) / w)
            k = min(k, (base + cfg.recovery_accel_w * credit) / w)
        return k

    def limit(self, lin: Tuple[float, float, float], ang: Tuple[float, float, float], now: float):
        """Command (linear xyz, angular xyz) -> (linear, angular, factor, reason). factor in [0, 1]. The result is
        assumed to be published at `now`."""
        self.counts['commands'] += 1
        if not all(math.isfinite(x) for x in tuple(lin) + tuple(ang)):
            self.counts['nonfinite'] += 1
            self.counts['zeroed'] += 1
            self._note_cap(0.0, 0.0)                   # a bad command is a zero cap: the next one ramps from zero
            self._emit(ZERO3, ZERO3, now)
            return ZERO3, ZERO3, 0.0, R_NONFINITE
        v_max, w_max, reason = self.observe(now)
        v, w = _norm(lin), _norm(ang)
        factor = 1.0
        if v > 0:
            factor = min(factor, v_max / v)
        if w > 0:
            factor = min(factor, w_max / w)
        factor = max(0.0, min(1.0, factor))
        if factor > 0.0 and self.recovering:
            k = self._ramp_factor(lin, ang, v, w, now)
            if k < factor * (1.0 - RAMP_REL_TOL):
                factor, reason = max(0.0, k), R_RAMP
                self.counts['ramp_limited'] += 1
            elif v > 0 or w > 0:                       # no longer holding a non-zero input back
                self.recovering = False
                self.counts['recovered'] += 1
        if factor == 0.0:
            self.counts['zeroed'] += 1
            self._emit(ZERO3, ZERO3, now)
            return ZERO3, ZERO3, 0.0, reason
        if factor < 1.0:
            self.counts['limited'] += 1
        out_lin, out_ang = tuple(x * factor for x in lin), tuple(x * factor for x in ang)
        self._emit(out_lin, out_ang, now)
        return out_lin, out_ang, factor, reason
