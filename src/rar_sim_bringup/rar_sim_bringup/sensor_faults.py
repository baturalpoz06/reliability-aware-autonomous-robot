"""Task 10A: deterministic sensor fault injection and offline replay (pure Python, no ROS imports).

A FaultSchedule is a list of time windows on the injector's clock (simulation seconds). For each incoming message the
schedule decides: pass it through, drop it, corrupt it, or shift its header stamp. Random dropout uses a seeded
generator, so the same message sequence gives the same decisions.

Fault kinds
  drop          drop every message in [start, end)                         -> dropout, expected STALE
  drop_random   drop each message with `probability` (seeded)               -> intermittent dropout
  corrupt       replace critical fields with NaN (see `corrupt`)            -> expected INVALID
  stamp_offset  add `offset_s` to the header stamp (negative = old stamps)  -> timestamp anomaly, expected INVALID
  bias          add `value` (rad/s) to the yaw rate (imu: angular_velocity.z, odom: twist.angular.z); a short window
                is a spike                              -> Task 10B semantic fault, health stays HEALTHY
  stuck         repeat the first in-window message's data with current stamps -> fresh but frozen (Task 10B)

The online injector (sensor_fault_injector.py) republishes onto an isolated topic under /rar_fault/; it never
replaces a live topic consumed by Nav2. `replay()` drives a SensorMonitor with a synthetic stream offline.
"""

import copy
import json
import math
import random
from dataclasses import dataclass
from typing import Callable, List, Optional

from rar_sim_bringup import sensor_health as sh

KINDS = ('drop', 'drop_random', 'corrupt', 'stamp_offset', 'bias', 'stuck')
FAULT_TOPIC_PREFIX = '/rar_fault/'


@dataclass
class FaultWindow:
    kind: str
    start_s: float
    end_s: float
    probability: float = 1.0
    offset_s: float = 0.0
    value: float = 0.0            # bias: rad/s added to the yaw rate

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError('unknown fault kind %r (expected one of %s)' % (self.kind, ', '.join(KINDS)))
        if not (math.isfinite(self.start_s) and math.isfinite(self.end_s) and self.end_s > self.start_s):
            raise ValueError('fault window needs finite start < end, got %r..%r' % (self.start_s, self.end_s))
        if not 0.0 <= self.probability <= 1.0:
            raise ValueError('probability must be in [0, 1]')


class FaultSchedule:
    def __init__(self, windows: List[FaultWindow], seed: int = 0):
        self.windows = sorted(windows, key=lambda w: w.start_s)
        self.seed = seed
        self._rng = random.Random(seed)

    @classmethod
    def from_json(cls, text: str, seed: int = 0):
        """'[{"kind": "drop", "start_s": 20, "end_s": 23}, ...]' (empty string or '[]' = no faults)."""
        items = json.loads(text) if text and text.strip() else []
        return cls([FaultWindow(**it) for it in items], seed)

    def window_at(self, t: float) -> Optional[FaultWindow]:
        for w in self.windows:
            if w.start_s <= t < w.end_s:
                return w
        return None

    def decide(self, t: float):
        """('pass'|'drop'|'corrupt'|'stamp', window). Deterministic for a given seed and message sequence."""
        w = self.window_at(t)
        if w is None:
            return 'pass', None
        if w.kind == 'drop':
            return 'drop', w
        if w.kind == 'drop_random':
            return ('drop' if self._rng.random() < w.probability else 'pass'), w
        if w.kind == 'corrupt':
            return 'corrupt', w
        if w.kind in ('bias', 'stuck'):
            return w.kind, w
        return 'stamp', w


def corrupt(msg, sensor: str):
    """Deep copy of `msg` with its critical data replaced by NaN:
    lidar: every range; imu: linear acceleration x; odom: pose position x."""
    m = copy.deepcopy(msg)
    nan = float('nan')
    if sensor == 'lidar':
        m.ranges = [nan] * len(m.ranges)
    elif sensor == 'imu':
        m.linear_acceleration.x = nan
    elif sensor == 'odom':
        m.pose.pose.position.x = nan
    else:
        raise ValueError('unknown sensor %r' % sensor)
    return m


def add_yaw_rate(msg, sensor: str, value: float):
    """Deep copy with `value` rad/s added to the yaw rate (imu angular_velocity.z, odom twist.twist.angular.z)."""
    m = copy.deepcopy(msg)
    if sensor == 'imu':
        m.angular_velocity.z += value
    elif sensor == 'odom':
        m.twist.twist.angular.z += value
    else:
        raise ValueError('bias is defined for imu and odom only, not %r' % sensor)
    return m


def hold_data(msg, held):
    """Deep copy of the held message's data carrying `msg`'s current header (fresh stamp, frozen content)."""
    m = copy.deepcopy(held)
    m.header = copy.deepcopy(msg.header)
    return m


class FaultApplier:
    """Applies one decision to one message, keeping the per-window state needed by `stuck`."""

    def __init__(self, sensor: str):
        self.sensor = sensor
        self._held = {}

    def apply(self, action: str, w: Optional[FaultWindow], msg):
        """Returns the message to publish, or None for a drop."""
        if action == 'drop':
            return None
        if action == 'corrupt':
            return corrupt(msg, self.sensor)
        if action == 'stamp':
            return shift_stamp(msg, w.offset_s)
        if action == 'bias':
            return add_yaw_rate(msg, self.sensor, w.value)
        if action == 'stuck':
            key = id(w)
            if key not in self._held:
                self._held[key] = copy.deepcopy(msg)
            return hold_data(msg, self._held[key])
        return msg


def shift_stamp(msg, offset_s: float):
    """Deep copy of `msg` with header.stamp moved by `offset_s` (clamped at zero)."""
    m = copy.deepcopy(msg)
    ns = max(0, m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec + int(round(offset_s * 1e9)))
    m.header.stamp.sec, m.header.stamp.nanosec = ns // 1_000_000_000, ns % 1_000_000_000
    return m


def stamp_seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def check_fault_topic(topic: str):
    """The injector may only publish under /rar_fault/ so it can never shadow a live sensor topic."""
    if not topic.startswith(FAULT_TOPIC_PREFIX) or topic.rstrip('/') == FAULT_TOPIC_PREFIX.rstrip('/'):
        raise ValueError('fault output topic must be below %s, got %r' % (FAULT_TOPIC_PREFIX, topic))
    return topic


# ---------------------------------------------------------------------------------------------------------------------
# Offline replay

def replay(sensor: str, make_msg: Callable[[float], object], rate_hz: float, duration_s: float,
           schedule: FaultSchedule, cfg: sh.SensorConfig, eval_period_s: float = 0.01, t0: float = 1.0,
           latency_s: float = 0.0, validator=None):
    """Synthetic stream through the fault schedule and a SensorMonitor.

    make_msg(stamp_s) returns a valid message stamped at stamp_s. Messages are produced every 1/rate_hz from t0 and
    arrive `latency_s` later; the monitor is evaluated every `eval_period_s`. Returns (monitor, events) where events
    lists (t, 'msg'|'drop'|'corrupt'|'stamp') for every produced message."""
    validator = validator or sh.VALIDATORS[sensor]
    mon = sh.SensorMonitor(cfg)
    mon.rebaseline(t0)
    period = 1.0 / rate_hz
    n_msgs = int(math.floor(duration_s * rate_hz + 1e-9))
    msg_times = [t0 + k * period for k in range(n_msgs)]
    n_eval = int(math.floor(duration_s / eval_period_s + 1e-9))
    eval_times = [t0 + k * eval_period_s for k in range(1, n_eval + 1)]
    events, i = [], 0
    applier = FaultApplier(sensor)
    for te in eval_times:
        while i < len(msg_times) and msg_times[i] + latency_s <= te + 1e-12:
            tm = msg_times[i]
            action, w = schedule.decide(tm)
            events.append((tm, action if action != 'pass' else 'msg'))
            msg = applier.apply(action, w, make_msg(tm))
            if msg is not None:
                problems, notes = validator(msg)
                mon.observe(tm + latency_s, stamp_seconds(msg.header.stamp), problems, notes)
            i += 1
        mon.evaluate(te)
    return mon, events


def first_transition(mon: sh.SensorMonitor, to_state: str, after: float):
    return next((tr for tr in mon.transitions if tr.new == to_state and tr.t >= after), None)
