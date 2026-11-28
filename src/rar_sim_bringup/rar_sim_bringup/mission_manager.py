"""Task 13 (V2): fault-aware mission manager, decision engine (pure Python, no ROS imports).

The engine keeps a navigation *mission* (a target pose) separate from Nav2 `navigate_to_pose` *goals* (attempts). It
decides when to send or cancel goals. It never produces a velocity command: stopping stays with the safety supervisor,
velocity limiter, Collision Monitor and actuator watchdog (docs/V2_FAULT_TOLERANT_NAVIGATION.md).

Time bases: `wall` is the caller's monotonic clock (the same system-wide CLOCK_MONOTONIC the supervisor and limiter
stamp their diagnostics with); `sim` is simulation time, used for the mission deadline and TF freshness.

Policies
  fault_aware  resubmit only after a safety-related abort and only on positive, fresh readiness evidence
  generic      resubmit after any abort once the cooldown has passed (retry control; no fault awareness)
  none         never resubmit (single attempt; V1-equivalent mission behaviour)

Usage: feed observations (`on_decision`, `on_limiter`, `on_tf`, `on_server`, `on_goal_event`, `on_clock`), call
`start`, `cancel`, `estop` on operator input, and call `step(wall)` periodically; it returns actions
[('send', attempt_id)] or [('cancel', attempt_id)] that the adapter executes, and records every transition.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

IDLE, SUBMITTING, ACTIVE, WAITING, CANCELING = 'IDLE', 'SUBMITTING', 'ACTIVE', 'WAITING', 'CANCELING'
SUCCEEDED, FAILED, CANCELED, ESTOPPED = 'SUCCEEDED', 'FAILED', 'CANCELED', 'ESTOPPED'
TERMINAL = (SUCCEEDED, FAILED, CANCELED, ESTOPPED)
POLICIES = ('fault_aware', 'generic', 'none')
ATTRIBUTIONS = ('causal', 'window')     # Task 14: 'causal' (default); 'window' = the Task 13 rule (reference arm)
# Nav2 FollowPath error codes (nav2_msgs/action/FollowPath) that a safety hold can cause: the robot was prevented from
# moving, so the progress checker or the controller patience expired. TF errors are judged by the immediate rule only;
# planner (2xx) and other controller codes are never attributed to an earlier fault.
PROGRESS_CODES = (104, 105, 107)        # PATIENCE_EXCEEDED, FAILED_TO_MAKE_PROGRESS, CONTROLLER_TIMED_OUT
TF_CODES = (102, 202)                   # FollowPath / ComputePathToPose TF_ERROR (sensor or odometry TF loss)

# goal events from the adapter
EV_ACCEPTED, EV_REJECTED, EV_SUCCEEDED, EV_ABORTED, EV_CANCELED = 'accepted', 'rejected', 'succeeded', 'aborted', \
    'canceled'

# failure / wait reasons
F_DEADLINE = 'DEADLINE'
F_BUDGET = 'RETRY_BUDGET_EXHAUSTED'
F_PERMANENT = 'PERMANENT_FAULT'
F_UNRELATED = 'NAV_ABORT_UNRELATED'
F_SINGLE = 'NAV_ABORTED_NO_RETRY'
F_CLOCK = 'CLOCK_DISCONTINUITY'
F_CANCEL_TIMEOUT = 'CANCEL_UNCONFIRMED'
F_EXTERNAL_CANCEL = 'GOAL_CANCELED_EXTERNALLY'
F_ACCEPT_TIMEOUT = 'GOAL_NOT_ACCEPTED'

NOT_READY = ('SUPERVISOR_STALE', 'SUPERVISOR_NOT_NORMAL', 'NORMAL_NOT_SETTLED', 'LIMITER_STALE', 'LIMITER_NOT_OK',
             'TF_STALE', 'AMCL_NOT_RESUMED', 'SERVER_NOT_READY', 'GOAL_ACTIVE_ON_SERVER', 'COOLDOWN', 'CLOCK_UNKNOWN')



@dataclass
class MissionConfig:
    policy: str = 'fault_aware'
    max_attempts: int = 4                  # goals per mission, first included (3 resubmissions)
    min_resubmit_interval_s: float = 3.0   # wall; between consecutive submissions (restart-loop guard)
    deadline_sim_s: float = 110.0          # mission deadline from the mission start (simulation time)
    deadline_wall_s: float = 220.0         # backstop if simulation time stops advancing
    accept_timeout_s: float = 5.0          # wall; an unanswered submission counts as a failed attempt
    cancel_timeout_s: float = 5.0          # wall; bound on waiting for a cancel confirmation
    max_decision_age_s: float = 0.5        # wall; supervisor decision freshness (decision_wall_s vs now)
    max_limiter_age_s: float = 0.5         # wall; limiter status freshness
    ready_settle_s: float = 0.5            # wall; supervisor continuously NORMAL before a resubmission
    attribution_window_s: float = 3.0      # wall; supervisor left NORMAL within this window before an abort
    max_interruption_s: float = 10.0       # wall; fault-aware wait for readiness before PERMANENT_FAULT
    tf_max_age_s: float = 0.5              # sim; latest map->base_footprint transform vs the clock
    clock_jump_s: float = 1.0              # sim advance beyond wall advance that counts as a forward jump
    attribution: str = 'causal'            # Task 14
    # delayed window = Nav2 movement_time_allowance (10 s) + one recovery behaviour time_allowance (10 s), both from
    # the shipped Nav2 configuration: the longest a safety-caused progress failure can take to become a goal abort
    progress_allowance_s: float = 10.0
    recovery_allowance_s: float = 10.0

    def __post_init__(self):
        if self.policy not in POLICIES:
            raise ValueError('policy must be one of %s' % (POLICIES,))
        if self.attribution not in ATTRIBUTIONS:
            raise ValueError('attribution must be one of %s' % (ATTRIBUTIONS,))
        if self.progress_allowance_s <= 0 or self.recovery_allowance_s < 0:
            raise ValueError('progress/recovery allowances must be positive')
        if self.max_attempts < 1:
            raise ValueError('max_attempts must be >= 1')
        for k in ('min_resubmit_interval_s', 'deadline_sim_s', 'deadline_wall_s', 'accept_timeout_s',
                  'cancel_timeout_s', 'max_decision_age_s', 'max_limiter_age_s', 'max_interruption_s',
                  'tf_max_age_s', 'clock_jump_s'):
            if not getattr(self, k) > 0:
                raise ValueError('%s must be positive' % k)
        for k in ('ready_settle_s', 'attribution_window_s'):
            if getattr(self, k) < 0:
                raise ValueError('%s must be >= 0' % k)


@dataclass
class Attempt:
    id: int
    sent_wall: float
    sent_sim: Optional[float]
    status: str = 'pending'                # pending | accepted | succeeded | aborted | canceled | rejected | timeout
    accepted_wall: Optional[float] = None
    end_wall: Optional[float] = None
    end_sim: Optional[float] = None
    abort_class: Optional[str] = None      # safety | unrelated | (generic) any
    abort_reason: Optional[str] = None     # Task 14: immediate | delayed_progress | supervisor_unobservable | ...
    error_code: Optional[int] = None       # Task 14: NavigateToPose result error_code / error_msg
    error_msg: Optional[str] = None
    safety_interruptions: int = 0          # Task 14: fresh non-NORMAL episodes while this goal was open
    last_non_normal: Optional[float] = None


@dataclass
class Transition:
    wall: float
    sim: Optional[float]
    old: str
    new: str
    reason: str


@dataclass
class Observations:
    decision_state: Optional[str] = None
    decision_wall: Optional[float] = None      # supervisor's own monotonic decision time
    decision_rx: Optional[float] = None
    normal_since: Optional[float] = None       # wall at which the fresh decision stream became NORMAL
    last_non_normal: Optional[float] = None    # wall of the latest fresh non-NORMAL decision
    limiter_reason: Optional[str] = None
    limiter_wall: Optional[float] = None
    tf_ok: bool = False
    tf_stamp: Optional[float] = None           # sim stamp of the latest map->base_footprint
    map_odom_stamp: Optional[float] = None     # sim stamp of the latest map->odom (AMCL)
    server_ready: bool = False
    active_goals: Optional[int] = None         # non-terminal goals in navigate_to_pose/_action/status (None: none seen)
    sim: Optional[float] = None
    sim_wall: Optional[float] = None


@dataclass
class MissionManager:
    cfg: MissionConfig = field(default_factory=MissionConfig)

    def __post_init__(self):
        self.state = IDLE
        self.reason = ''
        self.obs = Observations()
        self.attempts: List[Attempt] = []
        self.transitions: List[Transition] = []
        self.start_wall: Optional[float] = None
        self.start_sim: Optional[float] = None
        self.interrupt_wall: Optional[float] = None     # start of the current interruption (no active goal)
        self.interrupt_map_odom: Optional[float] = None  # AMCL stamp when the interruption began
        self.cancel_wall: Optional[float] = None
        self.after_cancel: Optional[str] = None
        self.wait_reasons: List[str] = []
        self.pending_cancel: List[Tuple[str, int]] = []
        self.counters: Dict[str, int] = {'malformed': 0, 'stale_decisions': 0, 'clock_backward': 0,
                                         'clock_forward': 0, 'duplicate_blocks': 0}

    # ---- observations ----------------------------------------------------------------------------------------------
    def on_decision(self, state: Optional[str], decision_wall: Optional[float], rx_wall: float) -> bool:
        """One supervisor decision. Malformed (no state or stamp) or stale/queued decisions are not evidence.
        Returns True when the decision was accepted as fresh evidence."""
        o = self.obs
        if not state or decision_wall is None:
            self.counters['malformed'] += 1
            return False
        if decision_wall > rx_wall + 0.1:            # stamped in the future of its reception: not trustworthy
            self.counters['malformed'] += 1
            return False
        if rx_wall - decision_wall > self.cfg.max_decision_age_s or \
                (o.decision_wall is not None and decision_wall < o.decision_wall):
            self.counters['stale_decisions'] += 1
            return False
        cur = self._current()
        if cur is not None and cur.status in ('pending', 'accepted') and state != 'NORMAL':
            if o.decision_state == 'NORMAL' or cur.last_non_normal is None:
                cur.safety_interruptions += 1          # per-goal safety history (Task 14)
            cur.last_non_normal = decision_wall
        if state == 'NORMAL':
            if o.decision_state != 'NORMAL' or o.normal_since is None:
                o.normal_since = decision_wall
        else:
            o.normal_since = None
            o.last_non_normal = decision_wall
        o.decision_state, o.decision_wall, o.decision_rx = state, decision_wall, rx_wall
        return True

    def on_limiter(self, reason: Optional[str], status_wall: Optional[float]):
        if not reason or status_wall is None:
            self.counters['malformed'] += 1
            return
        if self.obs.limiter_wall is not None and status_wall < self.obs.limiter_wall:
            return
        self.obs.limiter_reason, self.obs.limiter_wall = reason, status_wall

    def on_tf(self, ok: bool, stamp: Optional[float], map_odom_stamp: Optional[float]):
        self.obs.tf_ok, self.obs.tf_stamp = bool(ok), stamp
        if map_odom_stamp is not None:
            self.obs.map_odom_stamp = map_odom_stamp

    def on_server(self, ready: bool, active_goals: Optional[int]):
        self.obs.server_ready, self.obs.active_goals = bool(ready), active_goals

    def on_clock(self, sim: float, wall: float):
        """Simulation time with the wall time it was observed. A backward jump fails an active mission (I7)."""
        o = self.obs
        if o.sim is not None:
            if sim < o.sim - 1e-9:
                self.counters['clock_backward'] += 1
                o.sim, o.sim_wall = sim, wall
                if self.state not in TERMINAL and self.state != IDLE:
                    self._fail_with_cancel(wall, F_CLOCK)
                return
            if (sim - o.sim) - (wall - o.sim_wall) > self.cfg.clock_jump_s:
                self.counters['clock_forward'] += 1
                o.normal_since = None              # re-settle: no resubmission straight after a jump
        if self.start_wall is not None and self.start_sim is None:
            self.start_sim = sim - max(0.0, wall - self.start_wall)   # mission started before the first sample
        o.sim, o.sim_wall = sim, wall

    def on_goal_event(self, attempt_id: int, event: str, wall: float, error_code: Optional[int] = None,
                      error_msg: Optional[str] = None):
        a = self._attempt(attempt_id)
        if a is None or a.status not in ('pending', 'accepted'):
            return                                  # unknown or already terminal: ignore (never revive an attempt)
        sim = self.obs.sim
        if event == EV_ACCEPTED:
            if a.status == 'pending':
                a.status, a.accepted_wall = 'accepted', wall
                if self.state == SUBMITTING:
                    self._to(ACTIVE, wall, 'goal %d accepted' % a.id)
            return
        a.status, a.end_wall, a.end_sim = {EV_REJECTED: 'rejected', EV_SUCCEEDED: 'succeeded',
                                           EV_ABORTED: 'aborted', EV_CANCELED: 'canceled'}[event], wall, sim
        a.error_code, a.error_msg = error_code, error_msg
        if self.state == CANCELING:
            self._finish_cancel(wall)
            return
        if self.state in TERMINAL or self.state == IDLE:
            return
        if event == EV_SUCCEEDED:
            self._to(SUCCEEDED, wall, 'goal %d succeeded' % a.id)
            return
        if event == EV_CANCELED:                    # canceled by someone else: never override that intent
            self._to(FAILED, wall, F_EXTERNAL_CANCEL)
            return
        if event == EV_ABORTED:
            a.abort_class, a.abort_reason = self._classify_abort(wall, a)
            if self.cfg.policy == 'fault_aware' and a.abort_class == 'unrelated':
                self._to(FAILED, wall, F_UNRELATED)      # detail in the attempt record (abort_reason, error code)
                return
        self._begin_wait(wall, 'goal %d %s%s' % (a.id, a.status, '' if not a.abort_class else
                                                  ' (%s: %s)' % (a.abort_class, a.abort_reason)))

    # ---- operator input --------------------------------------------------------------------------------------------
    def start(self, wall: float) -> bool:
        if self.state != IDLE:
            return False
        self.start_wall, self.start_sim = wall, self.obs.sim
        self._to(WAITING, wall, 'mission started')
        self.interrupt_wall = None                   # the first submission is not an interruption
        return True

    def cancel(self, wall: float):
        self._operator_stop(wall, CANCELED, 'operator cancel')

    def estop(self, wall: float):
        self._operator_stop(wall, ESTOPPED, 'emergency stop')

    # ---- decision step ---------------------------------------------------------------------------------------------
    def step(self, wall: float) -> List[Tuple[str, int]]:
        acts = self._step(wall)
        return acts + self.take_pending_cancels()

    def _step(self, wall: float) -> List[Tuple[str, int]]:
        actions: List[Tuple[str, int]] = []
        st = self.state
        if st in TERMINAL or st == IDLE:
            return actions
        cur = self._current()
        if st == CANCELING:
            if cur is not None and cur.status in ('pending', 'accepted'):
                if wall - self.cancel_wall > self.cfg.cancel_timeout_s:
                    self._finish_cancel(wall, unconfirmed=True)
            else:
                self._finish_cancel(wall)
            return actions
        if self._deadline_passed(wall):
            self._fail_with_cancel(wall, F_DEADLINE)
            return actions
        if st == SUBMITTING and cur is not None and cur.status == 'pending' and \
                wall - cur.sent_wall > self.cfg.accept_timeout_s:
            cur.status, cur.end_wall, cur.end_sim = 'timeout', wall, self.obs.sim
            actions.append(('cancel', cur.id))        # a late acceptance must not leave a stray goal
            self._begin_wait(wall, 'goal %d acceptance timeout' % cur.id)
            st = self.state
        if self.state != WAITING:
            return actions
        if len(self.attempts) >= self.cfg.max_attempts:
            self._to(FAILED, wall, F_BUDGET)
            return actions
        if self.cfg.policy == 'fault_aware' and self.interrupt_wall is not None and \
                wall - self.interrupt_wall > self.cfg.max_interruption_s:
            self._to(FAILED, wall, F_PERMANENT)
            return actions
        reasons = self.readiness(wall)
        self.wait_reasons = reasons
        if reasons:
            if 'GOAL_ACTIVE_ON_SERVER' in reasons:
                self.counters['duplicate_blocks'] += 1
            return actions
        a = Attempt(len(self.attempts) + 1, wall, self.obs.sim)
        self.attempts.append(a)
        self._to(SUBMITTING, wall, 'submit goal %d' % a.id)
        actions.append(('send', a.id))
        return actions

    def readiness(self, wall: float) -> List[str]:
        """Reasons that block a submission now (empty = ready). The first submission needs the same evidence."""
        cfg, o = self.cfg, self.obs
        r = []
        if not o.server_ready:
            r.append('SERVER_NOT_READY')
        # the action status topic is transient-local and only published on goal changes: never having received it
        # means no goal has existed (None counts as 0); our own open attempt always blocks
        if (o.active_goals or 0) > 0 or self._current_open():
            r.append('GOAL_ACTIVE_ON_SERVER')
        last = self.attempts[-1].sent_wall if self.attempts else None
        if last is not None and wall - last < cfg.min_resubmit_interval_s - 1e-9:
            r.append('COOLDOWN')
        if cfg.policy == 'generic' or cfg.policy == 'none':
            return r
        if o.decision_wall is None or wall - o.decision_wall > cfg.max_decision_age_s:
            r.append('SUPERVISOR_STALE')
        elif o.decision_state != 'NORMAL':
            r.append('SUPERVISOR_NOT_NORMAL')
        elif o.normal_since is None or wall - o.normal_since < cfg.ready_settle_s - 1e-9:
            r.append('NORMAL_NOT_SETTLED')
        if o.limiter_wall is None or wall - o.limiter_wall > cfg.max_limiter_age_s:
            r.append('LIMITER_STALE')
        elif o.limiter_reason != 'OK':               # revoked, stale decision or still enforcing: contradictory
            r.append('LIMITER_NOT_OK')
        if o.sim is None:
            r.append('CLOCK_UNKNOWN')
        elif not o.tf_ok or o.tf_stamp is None or o.sim - o.tf_stamp > cfg.tf_max_age_s:
            r.append('TF_STALE')
        if self.interrupt_wall is not None and self.interrupt_map_odom is not None and \
                (o.map_odom_stamp is None or o.map_odom_stamp <= self.interrupt_map_odom):
            r.append('AMCL_NOT_RESUMED')
        return r

    # ---- internals -------------------------------------------------------------------------------------------------
    def _classify_abort(self, wall: float, a: Attempt) -> Tuple[str, str]:
        """(class, reason). Immediate rule (both attributions): supervisor unobservable, not NORMAL, or left NORMAL
        within attribution_window_s. Task 14 causal rule: a delayed abort is safety-related only if Nav2 reports a
        progress-type FollowPath error AND this same goal was held by the supervisor no longer than
        progress_allowance_s + recovery_allowance_s before the abort."""
        cfg, o = self.cfg, self.obs
        if o.decision_wall is None or wall - o.decision_wall > cfg.max_decision_age_s:
            # Task 14 (causal): unobservability is absence of evidence. A known code that a sensor fault cannot cause
            # (not TF-, not progress-type), with no safety interruption during this goal, stays unrelated; otherwise
            # the abort is treated as safety-related (resubmission still needs full fresh readiness evidence).
            if cfg.attribution == 'causal' and a.error_code is not None and a.safety_interruptions == 0 and \
                    a.error_code not in TF_CODES + PROGRESS_CODES:
                return 'unrelated', 'unrelated:supervisor_unobservable_code_%d_no_safety_hold_in_goal' % a.error_code
            return 'safety', 'supervisor_unobservable'
        if o.decision_state != 'NORMAL':
            return 'safety', 'immediate:supervisor_not_normal'
        if o.last_non_normal is not None and wall - o.last_non_normal <= cfg.attribution_window_s:
            return 'safety', 'immediate:within_%.1fs' % cfg.attribution_window_s
        if cfg.attribution == 'causal':
            if a.error_code in PROGRESS_CODES and a.last_non_normal is not None and \
                    wall - a.last_non_normal <= cfg.progress_allowance_s + cfg.recovery_allowance_s:
                return 'safety', 'delayed:progress_code_%d_after_safety_hold_%.1fs' % (
                    a.error_code, wall - a.last_non_normal)
            return 'unrelated', 'unrelated:code_%s%s' % (
                a.error_code, '' if a.last_non_normal is not None else '_no_safety_hold_in_goal')
        return 'unrelated', 'unrelated:window'

    def _begin_wait(self, wall: float, why: str):
        if self.cfg.policy == 'none':                # single attempt: any non-success ends the mission
            self._to(FAILED, wall, F_SINGLE if 'aborted' in why else F_ACCEPT_TIMEOUT)
            return
        self._to(WAITING, wall, why)
        if self.interrupt_wall is None:
            self.interrupt_wall = wall
            self.interrupt_map_odom = self.obs.map_odom_stamp

    def _deadline_passed(self, wall: float) -> bool:
        """Sim deadline on the latest sim sample extrapolated at wall rate (Task 14: samples may stop, e.g. when the
        supervisor dies; at RTF <= 1 the extrapolation is conservative), plus the wall backstop."""
        cfg, o = self.cfg, self.obs
        if self.start_wall is not None and wall - self.start_wall > cfg.deadline_wall_s:
            return True
        if self.start_sim is None or o.sim is None:
            return False
        sim_est = o.sim + max(0.0, wall - o.sim_wall)
        return sim_est - self.start_sim > cfg.deadline_sim_s

    def _operator_stop(self, wall: float, final: str, why: str):
        if self.state in TERMINAL:
            return
        if self.state == IDLE:
            self._to(final, wall, why)
            return
        if self.state == CANCELING:
            if final == ESTOPPED:
                self.after_cancel = ESTOPPED         # e-stop overrides a pending operator cancel
            return
        self.after_cancel = final
        if self._current_open():
            self.pending_cancel.append(('cancel', self._current().id))
            self.cancel_wall = wall
            self._to(CANCELING, wall, why)
        else:
            self._to(final, wall, why)

    def _fail_with_cancel(self, wall: float, reason: str):
        cur = self._current()
        if cur is not None and cur.status in ('pending', 'accepted'):
            self.pending_cancel.append(('cancel', cur.id))
        self._to(FAILED, wall, reason)

    def _finish_cancel(self, wall: float, unconfirmed: bool = False):
        final = self.after_cancel or CANCELED
        self._to(final, wall, F_CANCEL_TIMEOUT if unconfirmed else 'cancel confirmed')

    def _attempt(self, i: int) -> Optional[Attempt]:
        return self.attempts[i - 1] if 1 <= i <= len(self.attempts) else None

    def _current(self) -> Optional[Attempt]:
        return self.attempts[-1] if self.attempts else None

    def _current_open(self) -> bool:
        c = self._current()
        return c is not None and c.status in ('pending', 'accepted')

    def _to(self, new: str, wall: float, reason: str):
        if new == ACTIVE:
            self.interrupt_wall = None               # the mission is moving again: the interruption is over
            self.interrupt_map_odom = None
        self.transitions.append(Transition(wall, self.obs.sim, self.state, new, reason))
        self.state = new
        if new in TERMINAL:
            self.reason = reason

    def take_pending_cancels(self) -> List[Tuple[str, int]]:
        """Cancels requested outside step() (clock discontinuity in on_clock)."""
        acts, self.pending_cancel = self.pending_cancel, []
        return acts

    def summary(self) -> Dict:
        return {'state': self.state, 'reason': self.reason, 'policy': self.cfg.policy,
                'attempts': len(self.attempts), 'resubmissions': max(0, len(self.attempts) - 1),
                'wait_reasons': list(self.wait_reasons), 'counters': dict(self.counters)}
