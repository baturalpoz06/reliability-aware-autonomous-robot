"""Task 12A: arm-independent stop/halt classification for the comparative benchmark (pure Python, no ROS imports).

Replaces, for the benchmark only, the clean-span rule of the Task 11B.1 r3 scorer
(results/task11b_1_r3/tools/enforcement_analysis_r3.py, frozen; its verdicts stay as recorded). That rule reopened the
"clean" span 1 s after the first NORMAL decision following a kill; with a component killed for good (b09, supervisor),
an in-flight NORMAL decision reopened it 1.04 s after the kill and 17 intended fail-closed limiter zeros were counted
as unexpected.

Rules here (docs/BENCHMARK_DESIGN.md section 5):
  * Expected-response windows come from the INJECTION SCHEDULE only (FaultEvent onset/cleared), never from the
    proposed arm's own decisions, so both arms get identical windows. A fault or component loss that is never cleared
    (cleared=None, "permanent") keeps its window open to the end of the scored window.
  * A window is [onset, cleared + recovery_allowance_s). severity 'stop' (critical loss: LiDAR/odom/clock/diagnostics,
    reliability-node loss) expects a stop; 'degrade' (IMU fault, yaw-rate disagreement) expects slower motion only.
  * A halt is a demand sample (Nav2 /cmd_vel_smoothed nonzero, common to both arms) whose final ROS command (/cmd_vel,
    Collision Monitor output) is zero or absent for longer than output_max_age_s. Its cause is 'enforcement' when the
    limiter output (proposed arm only) is zero or absent, else 'collision_monitor' when the Collision Monitor was
    active, else 'other'. Consecutive halted samples of one cause form an episode (gaps < merge_gap_s are merged).
  * Episode class, by its start time: inside a 'stop' window -> intended_stop; inside only a 'degrade' window and
    caused by enforcement -> over_response; outside every window and caused by enforcement -> false_stop; Collision
    Monitor -> cm_stop; anything else -> unattributed_halt. An intended stop that lasts beyond the end of its window
    reports the excess as overrun_s (a slow recovery), not as a new false stop.
  * Task 12C.2: demand samples before the first downstream sample of the scored window (no /cmd_vel and, in the
    proposed arm, no limiter output yet) are 'startup_wait', reported separately; there is no time-based grace.
  * Missing observations are never counted as healthy: gaps in the demand stream longer than max_obs_gap_s (and, in
    the proposed arm, gaps of the limiter stream while demand is present) are unobserved time. If less than
    min_observed_fraction of the healthy exposure is observed, the false-stop outcome is NOT EVALUABLE (not zero).

All times of one record must share one time base (record.time_base); the benchmark scores the recorder's monotonic
wall clock (uncalibrated guest time) and reports simulation-time spans separately.
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

ARMS = ('baseline', 'proposed')
SEVERITIES = ('stop', 'degrade')
CLASSES = ('intended_stop', 'over_response', 'false_stop', 'cm_stop', 'unattributed_halt', 'startup_wait')

# Preregistered values (docs/BENCHMARK_DESIGN.md section 5.3). demand_* match the r3 scorer's analysis choices.
DEFAULTS = dict(
    cm_window_aware=False,      # Task 13 tooling fix 3 (opt-in): a CM halt starting inside a stop window is intended
    demand_v=0.01,                 # m/s: demand sample counts as "Nav2 wants to move" above this ...
    demand_w=0.02,                 # rad/s: ... or above this
    zero_eps=1e-6,                 # |v|, |w| at or below = zero command
    align_tol_s=0.01,              # a downstream sample up to this much after the demand sample still pairs with it
    output_max_age_s=0.25,         # no downstream sample for longer = command absent (= watchdog timeout)
    merge_gap_s=0.30,              # halted samples of one cause closer than this form one episode
    recovery_allowance_s=5.0,      # after clearance: supervisor 2.0 s recovery + freshness + ramp + margin
    max_obs_gap_s=0.50,            # a stream gap longer than this is unobserved time
    min_observed_fraction=0.90,    # below this observed share of healthy exposure: false stops NOT EVALUABLE
)

Twist = Tuple[float, float, float]          # (t, v, w)


@dataclass(frozen=True)
class FaultEvent:
    target: str                    # 'lidar', 'imu', 'odom', 'monitor', 'supervisor', 'limiter', ...
    severity: str                  # 'stop' or 'degrade'
    onset: float
    cleared: Optional[float] = None    # None = permanent within the run

    def __post_init__(self):
        if self.severity not in SEVERITIES:
            raise ValueError('severity must be one of %s, got %r' % (SEVERITIES, self.severity))
        if not math.isfinite(self.onset):
            raise ValueError('onset must be finite')
        if self.cleared is not None and not (math.isfinite(self.cleared) and self.cleared >= self.onset):
            raise ValueError('cleared must be finite and >= onset (or None for a permanent fault)')


@dataclass
class RunRecord:
    arm: str
    t_start: float                 # scored window, e.g. first goal accepted
    t_end: float                   # ... to last goal result / timeout
    demand: Sequence[Twist]        # /cmd_vel_smoothed (both arms)
    output: Sequence[Twist]        # /cmd_vel (Collision Monitor output, both arms)
    limited: Optional[Sequence[Twist]] = None     # /cmd_vel_limited, proposed arm only
    faults: Sequence[FaultEvent] = ()
    cm_active: Sequence[Tuple[float, float]] = ()  # Collision Monitor action intervals (non-DO_NOTHING)
    time_base: str = 'wall_monotonic'

    def __post_init__(self):
        if self.arm not in ARMS:
            raise ValueError('arm must be one of %s' % (ARMS,))
        if (self.arm == 'proposed') != (self.limited is not None):
            raise ValueError('limited stream required for the proposed arm and forbidden for the baseline')
        if not self.t_end > self.t_start:
            raise ValueError('t_end must be after t_start')


@dataclass
class Episode:
    cause: str
    start: float
    end: float
    samples: int
    cls: str = ''
    overrun_s: float = 0.0

    @property
    def duration_s(self):
        return self.end - self.start


@dataclass
class Score:
    arm: str
    time_base: str
    windows: List[Tuple[float, float, str, str]] = field(default_factory=list)
    episodes: List[Episode] = field(default_factory=list)
    healthy_s: float = 0.0
    healthy_observed_s: float = 0.0
    unobserved: List[Tuple[float, float]] = field(default_factory=list)
    evaluable: bool = True
    reason: str = ''

    def count(self, cls):
        return sum(1 for e in self.episodes if e.cls == cls)

    def duration(self, cls):
        return sum(e.duration_s for e in self.episodes if e.cls == cls)

    def summary(self):
        obs = self.healthy_observed_s
        out = {'arm': self.arm, 'time_base': self.time_base, 'evaluable': self.evaluable, 'reason': self.reason,
               'healthy_s': round(self.healthy_s, 6), 'healthy_observed_s': round(obs, 6),
               'windows': [[round(a, 6), round(b, 6), t, s] for a, b, t, s in self.windows]}
        for c in CLASSES:
            out['%s_count' % c] = self.count(c)
            out['%s_duration_s' % c] = round(self.duration(c), 6)
        out['intended_overrun_s'] = round(sum(e.overrun_s for e in self.episodes), 6)
        healthy_halts = sum(self.count(c) for c in ('false_stop', 'cm_stop', 'unattributed_halt'))
        if self.evaluable and obs > 0:
            out['false_stops_per_min'] = round(self.count('false_stop') / (obs / 60.0), 6)
            out['healthy_halts_per_min'] = round(healthy_halts / (obs / 60.0), 6)
        else:
            out['false_stops_per_min'] = out['healthy_halts_per_min'] = None
        out['false_stop_structural_zero'] = self.arm == 'baseline'
        return out


# ----------------------------------------------------------------------------- helpers
def _zero(v, w, p):
    return abs(v) <= p['zero_eps'] and abs(w) <= p['zero_eps']


def _demand(v, w, p):
    return abs(v) > p['demand_v'] or abs(w) > p['demand_w']


def _latest(stream, t, j):
    """Advance index j over the time-sorted stream to the last sample with time <= t; returns (j, sample or None)."""
    while j + 1 < len(stream) and stream[j + 1][0] <= t:
        j += 1
    return j, (stream[j] if 0 <= j < len(stream) and stream[j][0] <= t else None)


def _gaps(times, t0, t1, max_gap):
    """Intervals of [t0, t1) not covered by samples closer than max_gap (start and end edges included)."""
    out, prev = [], t0
    for t in times:
        if t < t0:
            continue
        if t > t1:
            break
        if t - prev > max_gap:
            out.append((prev, t))
        prev = t
    if t1 - prev > max_gap:
        out.append((prev, t1))
    return out


def _length(spans, t0, t1):
    return sum(max(0.0, min(b, t1) - max(a, t0)) for a, b in spans)


def _merge(spans):
    out = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1]:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def _subtract(spans, cover):
    """Parts of spans outside every cover interval."""
    out = list(spans)
    for a, b in cover:
        nxt = []
        for x, y in out:
            if b <= x or a >= y:
                nxt.append((x, y))
                continue
            if a > x:
                nxt.append((x, a))
            if b < y:
                nxt.append((b, y))
        out = nxt
    return out


def _subtract_len(t0, t1, cover):
    return (t1 - t0) - _length(_merge(cover), t0, t1)


def expected_windows(faults, t_end, allowance):
    """[(start, end, target, severity)] from the injection schedule alone; permanent faults stay open to t_end."""
    out = []
    for f in faults:
        end = t_end if f.cleared is None else min(t_end, f.cleared + allowance)
        out.append((f.onset, max(f.onset, end), f.target, f.severity))
    return sorted(out)


# ----------------------------------------------------------------------------- scorer
def score(rec: RunRecord, params=None) -> Score:
    p = dict(DEFAULTS, **(params or {}))
    t0, t1 = rec.t_start, rec.t_end
    demand = sorted(rec.demand)
    output = sorted(rec.output)
    limited = sorted(rec.limited) if rec.limited is not None else None
    S = Score(arm=rec.arm, time_base=rec.time_base)
    S.windows = expected_windows(rec.faults, t1, p['recovery_allowance_s'])
    win = [(a, b) for a, b, _, _ in S.windows]

    unobs = _gaps([d[0] for d in demand], t0, t1, p['max_obs_gap_s'])
    if limited is not None:
        lim_gaps = _gaps([r[0] for r in limited], t0, t1, p['max_obs_gap_s'])
        # a limiter-stream gap is unobserved only where demand is present (no output is expected without demand),
        # and only outside expected windows (a killed limiter publishing nothing is the expected response there)
        for a, b in _subtract(lim_gaps, win):
            if b - a > p['max_obs_gap_s'] and any(a <= d[0] < b and _demand(d[1], d[2], p) for d in demand):
                unobs.append((a, b))
    S.unobserved = _merge(unobs)
    S.healthy_s = _subtract_len(t0, t1, win)
    S.healthy_observed_s = _subtract_len(t0, t1, win + S.unobserved)

    # per-sample halt detection on the demand timeline
    halted, jo, jl = [], -1, -1
    for t, v, w in demand:
        if t < t0 or t > t1 or not _demand(v, w, p):
            continue
        jo, o = _latest(output, t + p['align_tol_s'], jo)
        out_stop = o is None or t - o[0] > p['output_max_age_s'] or _zero(o[1], o[2], p)
        if not out_stop:
            continue
        li = None
        if limited is not None:
            jl, li = _latest(limited, t + p['align_tol_s'], jl)
        # Task 12C.2: waiting for the first command is not an interruption. Only while no /cmd_vel sample has been seen
        # in the scored window and (proposed arm) the limiter has not been observed outputting zero; an observed zero
        # command, an observed limiter zero or a command that stops arriving after it was seen remains a halt (no time
        # grace).
        if (o is None or o[0] < t0) and (limited is None or li is None or li[0] < t0 or not _zero(li[1], li[2], p)):
            halted.append((t, 'startup_wait'))
            continue
        cause = 'other'
        if limited is not None:
            if li is None or t - li[0] > p['output_max_age_s'] or _zero(li[1], li[2], p):
                cause = 'enforcement'
        if cause == 'other' and any(a <= t <= b for a, b in rec.cm_active):
            cause = 'collision_monitor'
        halted.append((t, cause))

    eps = []
    for t, cause in halted:
        if eps and eps[-1].cause == cause and t - eps[-1].end < p['merge_gap_s']:
            eps[-1].end, eps[-1].samples = t, eps[-1].samples + 1
        else:
            eps.append(Episode(cause=cause, start=t, end=t, samples=1))

    for e in eps:
        stop_w = [(a, b) for a, b, _, s in S.windows if s == 'stop' and a <= e.start < b]
        deg_w = [(a, b) for a, b, _, s in S.windows if s == 'degrade' and a <= e.start < b]
        if e.cause == 'startup_wait':
            e.cls = 'startup_wait'
        elif e.cause == 'collision_monitor' and not (p['cm_window_aware'] and stop_w):
            e.cls = 'cm_stop'
        elif stop_w:
            e.cls = 'intended_stop'
            e.overrun_s = max(0.0, e.end - max(b for _, b in stop_w))
        elif e.cause == 'enforcement':
            e.cls = 'over_response' if deg_w else 'false_stop'
        else:
            e.cls = 'unattributed_halt'
    S.episodes = eps

    if not demand:
        S.evaluable, S.reason = False, 'no demand samples in the scored window'
    elif S.healthy_s > 0 and S.healthy_observed_s < p['min_observed_fraction'] * S.healthy_s:
        S.evaluable = False
        S.reason = 'observed %.3f of %.3f s healthy exposure (< %.2f)' % (
            S.healthy_observed_s, S.healthy_s, p['min_observed_fraction'])
    elif S.healthy_s <= 0:
        S.evaluable, S.reason = False, 'no healthy exposure (expected windows cover the scored window)'
    return S
