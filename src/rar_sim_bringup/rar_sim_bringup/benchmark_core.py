"""Task 12B benchmark core (pure Python, no ROS imports): scenarios, run plan and identity, fault onset trigger, fault
schedule, graph gate, per-run metrics and evidence manifest. The ROS runner is benchmark_harness.py; the stop/halt
classification is benchmark_scoring.py. Design and preregistration: docs/BENCHMARK_DESIGN.md (sections 10-12).
"""

import hashlib
import json
import math
import os
import random
from dataclasses import dataclass

from rar_sim_bringup import benchmark_scoring as bs
from rar_sim_bringup import nav2_checks as nc
from rar_sim_bringup import stream_faults as sf

ARMS = bs.ARMS                                   # the registered V1 arms (default plan arms; unchanged)
V2_ARMS = ('v2', 'v2fixed', 'retry', 'v2legacy')  # Task 13/14: opt-in arms on the enforced stack
ALL_ARMS = ARMS + V2_ARMS
MISSION_ARMS = V2_ARMS                           # arms whose goals are owned by rar_mission_manager
ARM_CODE = {'baseline': 'B', 'proposed': 'P', 'v2': 'V', 'v2fixed': 'F', 'retry': 'G', 'v2legacy': 'L'}


def enforced(arm):
    """Arms with the V1 reliability layer (monitor, supervisor, limiter) in the command chain."""
    return arm != 'baseline'
MISSIONS = {'M1': 'heldout', 'M2': 'heldout83', 'M3': 'occupied_goal'}   # M3: Task 14 unrelated-failure probe only
# Task 14: benchmark-only probe missions (kept out of nav2_checks.SCENARIOS, whose goals must be free). The goal lies at
# the centre of pillar (0, 0) (r = 0.15 m), so the planner must fail with no sensor fault.
PROBE_MISSIONS = {'occupied_goal': {'start': (-2.0, -0.5, 0.0), 'goal': (0.0, 0.0, 0.0),
                                    'purpose': 'goal inside pillar (0, 0): planner failure unrelated to any fault'}}


def mission_def(name):
    return PROBE_MISSIONS[name] if name in PROBE_MISSIONS else nc.SCENARIOS[name]

# category: real = fault on the stream navigation consumes (both arms exposed); diagnostic = isolated /rar_fault/*
# copy only the proposed layer reads (mechanism validation, not navigation fault tolerance); component = proposed-only
# reliability-node loss; clean = no fault. windows: [(start_s, end_s or None, mode)] in sim s after onset.
SCENARIOS = {
    'R0': dict(category='clean', group=None, windows=[], severity=None,
               purpose='clean navigation through the real-stream relay'),
    'R1': dict(category='real', group='lidar', windows=[(0.0, 3.0, 'drop')], severity='stop',
               purpose='temporary LiDAR loss, recovery during the mission'),
    'R2': dict(category='real', group='odom', windows=[(0.0, 3.0, 'drop')], severity='stop',
               purpose='temporary odometry-source loss (/odom and odom->base_footprint TF), recovery'),
    'R3': dict(category='real', group='lidar', windows=[(0.0, 1.0, 'drop'), (5.0, 6.0, 'drop'), (10.0, 11.0, 'drop')],
               severity='stop', purpose='intermittent LiDAR loss, 3 x (1 s lost / 4 s present)'),
    'R4': dict(category='real', group='lidar', windows=[(0.0, None, 'drop')], severity='stop',
               purpose='permanent LiDAR loss (mission ended by the 15 s rule)'),
    'R5': dict(category='real', group='odom', windows=[(0.0, 3.0, 'drop_topic')], severity='stop',
               purpose='odometry message loss with TF intact (not visible to the Collision Monitor)'),
    'R6': dict(category='real', group='odom', windows=[(0.0, 6.0, 'bias=0.10')], severity='degrade',
               purpose='odometry yaw-rate bias +0.10 rad/s (consistency fault on a consumed stream)'),
    'R7': dict(category='real', group='lidar', windows=[(0.0, 6.0, 'freeze')], severity='degrade',
               purpose='frozen LiDAR with fresh stamps (expected undetected by both arms; negative control)'),
    'D1': dict(category='diagnostic', group='isolated_imu', windows=[(0.0, 6.0, 'bias=0.10')], severity='degrade',
               purpose='isolated IMU bias (Task 11B.1 A2 mechanism; navigation not exposed)'),
    'R8': dict(category='real', group='odom', windows=[(0.0, 15.0, 'drop_topic')], severity='stop',
               purpose='Task 14: long /odom loss with TF kept (robot held ~17 s; exercises Nav2 progress failures)'),
    'K1': dict(category='component', group='kill', windows=[(0.0, None, 'supervisor')], severity='stop',
               arms=('proposed',), purpose='supervisor SIGKILL, no restart (fail-closed robustness, single arm)'),
}
PERMANENT_OBSERVE_S = 15.0        # permanent fault: cancel the goal this many sim s after onset (both arms)
TRIGGER = dict(progress_m=0.80, speed_mps=0.05, hold_s=0.5, timeout_s=40.0)
GOAL_TIMEOUT_SIM_S = 120.0
EXPOSURE_HORIZON_S = 3.0
REST = dict(v=0.01, w=0.02, hold_s=0.2)
RESUME_V = 0.05
PLAN_SEED = 12


def validate_scenarios():
    for sid, s in SCENARIOS.items():
        g = s['group']
        if s['category'] == 'real':
            sf.validate_schedule(g, s['windows'])
        elif s['category'] == 'clean' and s['windows']:
            raise ValueError('%s: clean scenario with windows' % sid)
    return True


def arms_for(sid):
    return SCENARIOS[sid].get('arms', ARMS)


def arm_allowed(sid, arm):
    if arm in arms_for(sid):
        return True
    return arm in V2_ARMS and 'proposed' in arms_for(sid)     # V2 arms run wherever the enforced stack can


# ----------------------------------------------------------------------------- plan and identity
@dataclass(frozen=True)
class RunSpec:
    scenario: str
    mission: str
    arm: str
    rep: int

    def __post_init__(self):
        if self.scenario not in SCENARIOS or self.mission not in MISSIONS or not arm_allowed(self.scenario, self.arm):
            raise ValueError('invalid run spec %r' % (self,))
        if self.rep < 0:
            raise ValueError('rep must be >= 0')

    @property
    def run_id(self):
        return '%s_%s_%s_r%02d' % (self.scenario, self.mission, ARM_CODE[self.arm], self.rep)

    @property
    def seed(self):
        return PLAN_SEED * 1000 + self.rep

    def as_dict(self):
        return dict(scenario=self.scenario, mission=self.mission, arm=self.arm, rep=self.rep, run_id=self.run_id,
                    seed=self.seed)


def build_plan(cells, reps, seed=PLAN_SEED, domain_base=100):
    """cells: [(scenario, mission)]; one block per replicate index holding every (scenario, mission, arm) once, in a
    seeded random order (drift spreads over arms). Domain IDs are unique within the plan."""
    out = []
    rng = random.Random(seed)
    for rep in range(reps):
        block = [RunSpec(s, m, a, rep) for s, m in cells for a in arms_for(s)]
        rng.shuffle(block)
        out.extend(block)
    if len(out) > 130:
        raise ValueError('plan too large for unique ROS domain IDs 100..229')
    return [dict(spec.as_dict(), order=i, domain_id=domain_base + i) for i, spec in enumerate(out)]


def make_run_dir(root, run_id):
    """Create a fresh evidence directory; refuses to reuse one (evidence is never overwritten)."""
    path = os.path.join(root, run_id)
    os.makedirs(root, exist_ok=True)
    os.mkdir(path)                    # FileExistsError if present
    return path


# ----------------------------------------------------------------------------- onset trigger and schedule
class OnsetTrigger:
    """Fault onset at the first GT sample with path progress >= progress_m and speed >= speed_mps held >= hold_s."""

    def __init__(self, t_goal, progress_m=TRIGGER['progress_m'], speed_mps=TRIGGER['speed_mps'],
                 hold_s=TRIGGER['hold_s'], timeout_s=TRIGGER['timeout_s']):
        self.t_goal, self.progress_m, self.speed_mps = t_goal, progress_m, speed_mps
        self.hold_s, self.timeout_s = hold_s, timeout_s
        self.prev = None
        self.path = 0.0
        self.fast_since = None
        self.onset = None
        self.expired = False

    def feed(self, t, x, y):
        """Returns the onset time once (and keeps returning it); None before; sets .expired after timeout."""
        if self.onset is not None or self.expired:
            return self.onset
        if t < self.t_goal:
            return None
        if self.prev is not None and t > self.prev[0]:
            d = math.hypot(x - self.prev[1], y - self.prev[2])
            self.path += d
            v = d / (t - self.prev[0])
            if v >= self.speed_mps:
                self.fast_since = self.prev[0] if self.fast_since is None else self.fast_since
            else:
                self.fast_since = None
            if self.path >= self.progress_m and self.fast_since is not None and t - self.fast_since >= self.hold_s:
                self.onset = t
        if self.prev is None or t > self.prev[0]:
            self.prev = (t, x, y)
        if self.onset is None and t - self.t_goal > self.timeout_s:
            self.expired = True
        return self.onset


def fault_events(sid, onset, t_end):
    """Scorer FaultEvents (sim time base) from the schedule; permanent windows stay open."""
    s = SCENARIOS[sid]
    if not s['windows'] or onset is None:
        return []
    return [bs.FaultEvent(s['group'], s['severity'], onset + a, None if b is None else onset + b)
            for a, b, _ in s['windows']]


def cancel_time(sid, onset):
    s = SCENARIOS[sid]
    if onset is not None and any(b is None for _, b, _ in s['windows']):
        return onset + PERMANENT_OBSERVE_S
    return None


POST_SCHEDULE_S = 2.0              # telemetry kept after the last scheduled fault edge (Task 12C.2)


def schedule_end(sid, onset):
    """Sim time of the last scheduled edge: the last finite window end, or the cancel rule for a permanent fault."""
    s = SCENARIOS[sid]
    if onset is None or not s['windows']:
        return None
    ends = [b for _, b, _ in s['windows']]
    return cancel_time(sid, onset) if any(b is None for b in ends) else onset + max(ends)


def next_action(sid, now, accepted, onset, goal_done, trigger_expired):
    """Mission-loop decision (Task 12C.2): the fault schedule is independent of the navigation result.
    Returns 'continue', 'cancel' (goal still active at the permanent-fault cancel time), 'end', 'end_timeout' or
    'end_prefault'. An early goal result after onset does not end the run before schedule_end + POST_SCHEDULE_S, and
    (Task 12C.6) an active goal is never ended by the schedule: the run waits for the result or the goal timeout."""
    if now - accepted > GOAL_TIMEOUT_SIM_S:
        return 'end_timeout'
    if onset is None:
        if trigger_expired and not goal_done:
            return 'end_prefault'
        return 'end' if goal_done else 'continue'
    end = schedule_end(sid, onset)
    ct = cancel_time(sid, onset)
    if ct is not None and now >= ct and not goal_done:
        return 'cancel'                  # permanent fault: registered cancel rule (the result then ends the run)
    if goal_done and now >= end + POST_SCHEDULE_S:
        return 'end'                     # Task 12C.6: never end while the goal is still active (timeout bounds it)
    return 'continue'


def wall_to_sim(clock, w):
    if w is None or not clock:
        return None
    for (w0, s0), (w1, s1) in zip(clock, clock[1:]):
        if w0 <= w <= w1:
            return s0 if w1 == w0 else s0 + (w - w0) * (s1 - s0) / (w1 - w0)
    return None


def actual_windows(result, clock):
    """Confirmed fault windows [(start_sim, end_sim or None, mode)] (Task 12C.2) and their source.
    Preferred: the relay's own edges (first message processed under the new mode; same host monotonic clock as the
    recorder). Fallback: the harness gate events (written, not confirmed). An open window ends at None."""
    sid = result['spec']['scenario']
    grp = SCENARIOS[sid]['group']
    rc = (result.get('relay_counts') or {}).get('stream_relay_counts.json') or {}
    edges = [(e['mono'], e['mode'] if e['mode'] != sf.PASS else None) for e in rc.get('edges', []) if e['group'] == grp]
    source = 'relay_edges'
    if not edges:
        edges = [(e['wall'], e.get('mode')) for e in result.get('events', []) if e['name'] == 'gate'
                 and e.get('group') == grp]
        source = 'harness_gate_events'
    out, cur = [], None
    for w, mode in edges:
        t = wall_to_sim(clock, w)
        if mode is not None and cur is None:
            cur = (t, mode)
        elif mode is None and cur is not None:
            out.append((cur[0], t, cur[1]))
            cur = None
    if cur is not None:
        out.append((cur[0], None, cur[1]))
    return out, (source if edges else None)


def schedule_deviation(sid, onset, actual):
    """Planned vs confirmed windows: per-window start offset and duration difference (s, sim)."""
    planned = [(onset + a, None if b is None else onset + b) for a, b, _ in SCENARIOS[sid]['windows']]
    rows = []
    for i, (pa, pb) in enumerate(planned):
        if i >= len(actual):
            rows.append({'window': i, 'applied': False})
            continue
        aa, ab, _ = actual[i]
        pd = None if pb is None else pb - pa
        ad = None if (ab is None or aa is None) else ab - aa
        rows.append({'window': i, 'applied': True, 'start_offset_s': None if aa is None else aa - pa,
                     'planned_s': pd, 'actual_s': ad,
                     'duration_deviation_s': None if (pd is None or ad is None) else ad - pd})
    return {'windows': rows, 'extra_actual_windows': max(0, len(actual) - len(planned))}


# ----------------------------------------------------------------------------- graph gate
def graph_checks(arm, pubs, subs, isolated_imu=False):
    """pubs/subs: {topic: [node names]} without the recorder's own node. Returns {check: bool}."""
    def only(topic, names):
        return sorted(set(pubs.get(topic, []))) == sorted(names)
    c = {
        'scan_sole_relay': only('/scan', ['rar_stream_relay']),
        'odom_sole_relay': only('/odom', ['rar_stream_relay']),
        'raw_scan_sole_bridge': only('/rar_raw/scan', ['ros_gz_bridge']),
        'raw_odom_sole_bridge': only('/rar_raw/odom', ['ros_gz_bridge']),
        'raw_tf_sole_bridge': only('/rar_raw/tf', ['ros_gz_bridge']),
        'tf_no_bridge': 'ros_gz_bridge' not in pubs.get('/tf', []) and 'rar_stream_relay' in pubs.get('/tf', []),
        'tf_publishers_known': set(pubs.get('/tf', [])) <= {'rar_stream_relay', 'robot_state_publisher', 'amcl'},
        'cmd_vel_sole_cm': only('/cmd_vel', ['collision_monitor']),
    }
    if enforced(arm):
        c['limited_sole_limiter'] = only('/cmd_vel_limited', ['rar_velocity_limiter'])
        c['cm_reads_limited'] = 'collision_monitor' in subs.get('/cmd_vel_limited', [])
        c['cm_not_on_smoothed'] = 'collision_monitor' not in subs.get('/cmd_vel_smoothed', [])
    else:
        c['no_limiter'] = not pubs.get('/cmd_vel_limited')
        c['cm_reads_smoothed'] = 'collision_monitor' in subs.get('/cmd_vel_smoothed', [])
    if arm in MISSION_ARMS:                      # Task 13: the mission manager sends goals only (invariant I1)
        mgr = 'rar_mission_manager'
        c['mission_status_sole_manager'] = only('/rar_mission/status', [mgr])
        c['manager_reads_mission_goal'] = mgr in subs.get('/rar_mission/goal', [])
        c['mission_manager_no_cmd'] = all(mgr not in pubs.get(t, []) for t in
                                          ('/cmd_vel', '/cmd_vel_smoothed', '/cmd_vel_limited', '/cmd_vel_nav'))
    elif '/rar_mission/status' in pubs:
        c['no_mission_manager'] = not pubs.get('/rar_mission/status')
    if isolated_imu:
        c['isolated_imu_sole_relay'] = only('/rar_fault/imu', ['rar_fault_relay_imu'])
    return c


# ----------------------------------------------------------------------------- metrics (sim time, GT rows (t, x, y, yaw))
def _window(gt, t0, t1):
    return [g for g in gt if t0 <= g[0] <= t1]


def path_length(gt, t0, t1):
    w = _window(gt, t0, t1)
    return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(w, w[1:]))


def speeds(gt):
    out = []
    for a, b in zip(gt, gt[1:]):
        dt = b[0] - a[0]
        if dt > 0:
            out.append((b[0], math.hypot(b[1] - a[1], b[2] - a[2]) / dt,
                        abs(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))) / dt))
    return out


def rest_onset(gt, t0, t1=math.inf, v=REST['v'], w=REST['w'], hold=REST['hold_s']):
    """First time >= t0 from which GT speed <= v and |yaw rate| <= w for >= hold s (None = no rest)."""
    since = None
    for t, sv, sw in speeds(gt):
        if t < t0 or t > t1:
            continue
        if sv <= v and sw <= w:
            since = t if since is None else since
            if t - since >= hold:
                return since
        else:
            since = None
    return None


def resume_time(gt, t0, t1=math.inf, v=RESUME_V):
    for t, sv, _ in speeds(gt):
        if t0 <= t <= t1 and sv >= v:
            return t
    return None


def fault_metrics(gt, onset, cleared, t_end):
    """Fault-exposed travel, stopping time/distance (censored -> None + flag) and motion recovery after clearance."""
    if onset is None:
        return {'evaluable': False, 'reason': 'no onset'}
    h_end = onset + EXPOSURE_HORIZON_S
    exp_end = min(h_end, t_end)
    covered = bool(gt) and gt[-1][0] >= h_end - 0.1
    rest = rest_onset(gt, onset, cleared if cleared is not None else t_end)
    out = {'evaluable': True, 'exposure_horizon_s': EXPOSURE_HORIZON_S,
           'fault_exposed_travel_m': path_length(gt, onset, exp_end), 'exposure_complete': covered,
           'rest_onset': rest, 'stopping_time_s': None if rest is None else rest - onset,
           'stopping_distance_m': None if rest is None else path_length(gt, onset, rest),
           'stopped_before_clear': rest is not None}
    if cleared is not None and cleared < t_end:
        r = resume_time(gt, cleared, t_end) if rest is not None else None
        out['motion_recovery_s'] = None if r is None else r - cleared
        out['recovery_censored'] = rest is not None and r is None
    return out


def clearance(gt, occ_points=None):
    poses = [(g[1], g[2], g[3]) for g in gt]
    if not poses:
        return {'evaluable': False}
    pc = nc.footprint_pillar_clearance(poses)[0]
    out = {'evaluable': True, 'min_pillar_clearance_m': pc}
    if occ_points is not None:
        out['min_map_clearance_m'] = nc.footprint_map_clearance(poses, occ_points)[0]
    m = min(v for k, v in out.items() if k.endswith('_m'))
    out.update(min_clearance_m=m, contact=m <= 0.0, near_contact=m <= 0.03)
    return out


def masking(rx_times, windows_abs, kind):
    """Messages received by the recorder inside drop windows (should be 0); rx_times in sim seconds.
    windows_abs: [(start, end or None)]; a 0.1 s grace after each start covers messages already in flight, and a
    0.02 s tolerance before each end (< one 30 Hz odometry period) covers the first message relayed after a
    confirmed pass edge, whose recorder sim stamp can precede the interpolated edge time (Task 12C.2)."""
    n = 0
    for t in rx_times:
        if t is None:              # Task 13 tooling fix 1: received before the first /clock, i.e. before any window
            continue
        for a, b in windows_abs:
            if a + 0.1 <= t and (b is None or t < b - 0.02):
                n += 1
                break
    return {'stream': kind, 'in_window': n, 'ok': n == 0}


# ----------------------------------------------------------------------------- evidence integrity
MANIFEST = 'MANIFEST.sha256'


def _sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def write_manifest(run_dir):
    rows = []
    for base, _, files in os.walk(run_dir):
        for fn in sorted(files):
            p = os.path.join(base, fn)
            rel = os.path.relpath(p, run_dir)
            if rel != MANIFEST:
                rows.append('%s  %s' % (_sha(p), rel))
    rows.sort(key=lambda r: r.split('  ', 1)[1])
    with open(os.path.join(run_dir, MANIFEST), 'w') as f:
        f.write('\n'.join(rows) + '\n')
    return len(rows)


def verify_manifest(run_dir):
    """Returns (ok, problems): missing, changed or unlisted files."""
    path = os.path.join(run_dir, MANIFEST)
    if not os.path.exists(path):
        return False, ['no manifest']
    listed = {}
    for line in open(path).read().splitlines():
        if line:
            h, rel = line.split('  ', 1)
            listed[rel] = h
    probs = []
    for rel, h in listed.items():
        p = os.path.join(run_dir, rel)
        if not os.path.exists(p):
            probs.append('missing ' + rel)
        elif _sha(p) != h:
            probs.append('changed ' + rel)
    for base, _, files in os.walk(run_dir):
        for fn in files:
            rel = os.path.relpath(os.path.join(base, fn), run_dir)
            if rel != MANIFEST and rel not in listed:
                probs.append('unlisted ' + rel)
    return not probs, probs


def dump_json(path, obj):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(obj, f, default=str)
    os.replace(tmp, path)


# ----------------------------------------------------------------------------- per-run analysis (offline)
SUCCEEDED = 4                     # action_msgs/GoalStatus


def sim_to_wall(clock, s):
    """Interpolate the recorder's (wall, sim) clock series; None outside it."""
    if s is None or not clock:
        return None
    for (w0, s0), (w1, s1) in zip(clock, clock[1:]):
        if s0 <= s <= s1:
            return w0 if s1 == s0 else w0 + (s - s0) * (w1 - w0) / (s1 - s0)
    return None


def cm_intervals(cm_state, t_end):
    """(wall start, wall end) intervals with a non-DO_NOTHING Collision Monitor action (rows: sim, wall, action, name)."""
    out = []
    for i, row in enumerate(cm_state):
        if row[2] != 0:
            end = cm_state[i + 1][1] if i + 1 < len(cm_state) else t_end
            out.append((row[1], end))
    return out


def _counter(text, key):
    for tok in text.split():
        if tok.startswith(key + '='):
            try:
                return int(tok.split('=', 1)[1])
            except ValueError:
                return None
    return None


def analyze(result, series, occ_points=None, rules='v1'):
    """rules='v1' reproduces the registered Task 12D analysis; rules='v2' (Task 13 campaigns) measures detection
    latency from the relay's confirmed edge (tooling fix 4) and scores Collision Monitor halts inside stop windows as
    intended (tooling fix 3)."""
    if rules not in ('v1', 'v2'):
        raise ValueError('rules must be v1 or v2')
    spec = result['spec']
    sid, arm = spec['scenario'], spec['arm']
    sc = SCENARIOS[sid]
    g = result.get('goal') or {}
    out = {'run_id': spec['run_id'], 'scenario': sid, 'category': sc['category'], 'arm': arm,
           'mission': spec['mission'], 'valid': not result.get('failures'), 'failures': result.get('failures', []),
           'graph_ok': all((result.get('graph_checks') or {'none': False}).values())}
    if not g.get('accepted'):
        out.update(evaluable=False, reason='goal not accepted')
        return out
    t0s, t1s = g['accepted_sim'], g.get('result_sim')
    t0w, t1w = g['accepted_wall'], g.get('result_wall')
    gt = [tuple(r) for r in series.get('gt', [])]
    mgt = _window(gt, t0s, t1s if t1s is not None else math.inf)
    out['status'] = g.get('status')
    out['success'] = g.get('status') == SUCCEEDED and g.get('cancel_sim') is None
    out['completion_time_s'] = (t1s - t0s) if out['success'] else None
    out['path_length_m'] = path_length(gt, t0s, t1s if t1s is not None else math.inf)
    out['clearance'] = clearance(mgt, occ_points)
    onset = result.get('onset_sim')
    out['onset_sim'] = onset
    out['pre_fault_failure'] = bool(sc['windows']) and onset is None
    clock = [tuple(r) for r in series.get('clock', [])]
    ev_end = [e for e in result.get('events', []) if e['name'] == 'gates_cleared']
    obs_end_s = max([t for t in (t1s, ev_end[-1]['sim'] if ev_end else None) if t is not None], default=None)
    obs_end_w = max([t for t in (t1w, ev_end[-1]['wall'] if ev_end else None) if t is not None], default=None)
    out['observation_end_sim'] = obs_end_s
    actual = []
    if sc['windows'] and onset is not None and sc['category'] in ('real', 'diagnostic'):
        actual, src = actual_windows(result, clock)
        out['fault_windows_actual'] = actual
        out['fault_windows_source'] = src
        out['schedule_deviation'] = schedule_deviation(sid, onset, actual)
        out['fault_ended_before_schedule'] = any(
            (r.get('duration_deviation_s') or 0.0) < -0.2 or not r['applied']
            for r in out['schedule_deviation']['windows'])
    if sc['windows'] and onset is not None:
        if actual and actual[0][0] is not None:
            a0, b0 = actual[0][0], actual[0][1]
        else:
            a, b, _ = sc['windows'][0]
            a0, b0 = onset + a, None if b is None else onset + b
        out['fault'] = fault_metrics(gt, a0, b0, obs_end_s if obs_end_s is not None else gt[-1][0])
        abs_w = [(x, y) for x, y, m in actual if x is not None and
                 sf.parse_mode(sc['group'], m)[0] in (sf.DROP, 'drop_topic')] if sc['category'] == 'real' else []
        rx = series.get('rx', {})
        mk = []
        if abs_w and sc['group'] == 'lidar':
            mk.append(masking([r[0] for r in rx.get('scan', [])], abs_w, 'scan'))
        if abs_w and sc['group'] == 'odom':
            mk.append(masking([r[0] for r in rx.get('odom', [])], abs_w, 'odom'))
            if any(m == 'drop' for _, _, m in sc['windows']):
                mk.append(masking([r[0] for r in rx.get('tf_odom_base', [])], abs_w, 'tf_odom_base'))
        out['masking'] = mk
        out['fault_confirmed'] = bool(actual) if sc['category'] in ('real', 'diagnostic') else None
        # Task 12C.2: leakage is judged only inside confirmed windows; without confirmed edges it is not evaluable
        out['masking_ok'] = (all(m['ok'] for m in mk) if mk else None) if out['fault_confirmed'] is not False else None
    if enforced(arm) and onset is not None and sc['severity']:
        want = 'STOP_REQUIRED' if sc['severity'] == 'stop' else 'DEGRADED'
        ow = result.get('onset_wall')
        if rules == 'v2':
            edges = [e for e in ((result.get('relay_counts') or {}).get('stream_relay_counts.json') or {}).get(
                'edges') or [] if e.get('mode') != 'pass']
            if edges:
                ow = min(e['mono'] for e in edges)
                out['detection_onset'] = 'confirmed_relay_edge'
            else:
                out['detection_onset'] = 'gate_write'
        d = next((r for r in series.get('decision', []) if r[0] >= ow and r[2] in (want, 'STOP_REQUIRED')), None)
        out['detection_latency_wall_s'] = None if d is None else d[0] - ow
        out['detected_state'] = None if d is None else d[2]
    tw = series.get('twist', {})
    if t1w is not None:
        faults = []
        evs = ([bs.FaultEvent(sc['group'], sc['severity'], x, y) for x, y, _ in actual if x is not None]
               if actual else fault_events(sid, onset, obs_end_s))
        for f in evs:
            on_w = sim_to_wall(clock, f.onset)
            cl_w = None if f.cleared is None else sim_to_wall(clock, f.cleared)
            if on_w is not None:
                faults.append(bs.FaultEvent(f.target, f.severity, on_w, cl_w if cl_w is not None and cl_w >= on_w
                                            else (None if f.cleared is None else on_w)))
        rec = bs.RunRecord('proposed' if enforced(arm) else 'baseline', t0w, max(t1w, obs_end_w or t1w), demand=[(r[0], r[2], r[3]) for r in tw.get('smoothed', [])],
                           output=[(r[0], r[2], r[3]) for r in tw.get('cmd_vel', [])],
                           limited=[(r[0], r[2], r[3]) for r in tw.get('limited', [])] if enforced(arm) else None,
                           faults=faults, cm_active=cm_intervals(series.get('cm_state', []), max(t1w, obs_end_w or t1w)))
        out['stops'] = bs.score(rec, {'cm_window_aware': rules == 'v2'}).summary()
    wd = [_counter(r[1], 'timeouts') for r in series.get('wd_status', []) if t0s <= r[0] <= (t1s or math.inf)]
    wd = [x for x in wd if x is not None]
    out['watchdog_timeouts'] = (wd[-1] - wd[0]) if wd else None
    cm = series.get('cm_state', [])
    out['cm_interventions'] = sum(1 for r in cm if r[2] != 0 and t0s <= r[0] <= (t1s or math.inf))
    mc = [c for c in clock if t0w <= c[0] <= (t1w or math.inf)]
    out['rtf'] = (mc[-1][1] - mc[0][1]) / (mc[-1][0] - mc[0][0]) if len(mc) > 1 and mc[-1][0] > mc[0][0] else None
    out['valid'] = out['valid'] and out['graph_ok'] and (out['rtf'] is None or out['rtf'] >= 0.8)
    return out


# ----------------------------------------------------------------------------- Task 12C.4: evidence preservation
CLEANUP_LIMITS_S = {'sim_stop': 60.0, 'recorder_destroy': 10.0, 'ros_shutdown': 10.0}
CONFLICT_PATTERNS = ('gz sim', 'nav2_benchmark.launch.py', 'rar_sim_bringup.stream_relay', 'rar_sim_bringup.fault_relay',
                     'ros_gz_bridge/parameter_bridge', 'rar_velocity_limiter', 'rar_safety_supervisor',
                     'rar_sensor_health')


def bounded_call(fn, timeout_s):
    """Run fn() in a daemon thread with a monotonic deadline. Never blocks longer than timeout_s (+ join slack).
    Returns {'ok', 'timed_out', 'error', 'value', 'elapsed_s'}; a timed-out call is abandoned (the thread keeps
    running as a daemon and cannot block interpreter exit)."""
    import threading
    import time as _t
    box = {}

    def target():
        try:
            box['value'] = fn()
        except BaseException as e:  # noqa: BLE001 - reported to the caller
            box['error'] = '%s: %s' % (type(e).__name__, e)
    t0 = _t.monotonic()
    th = threading.Thread(target=target, daemon=True)
    th.start()
    th.join(timeout_s)
    timed_out = th.is_alive()
    return {'ok': not timed_out and 'error' not in box, 'timed_out': timed_out, 'error': box.get('error'),
            'value': box.get('value'), 'elapsed_s': round(_t.monotonic() - t0, 3)}


CONFLICT_EXES = ('parameter_bridge', 'rar_velocity_limiter', 'rar_safety_supervisor', 'rar_sensor_health',
                 'rar_benchmark', 'rar_mission_manager')     # Task 13 fix 5: harness itself (orphans), mission manager
CONFLICT_MODULES = ('rar_sim_bringup.stream_relay', 'rar_sim_bringup.fault_relay', 'rar_sim_bringup.benchmark_harness',
                    'rar_sim_bringup.mission_manager_node')
SHELLS = ('bash', 'sh', 'dash', 'zsh')


def _is_benchmark_process(argv):
    """Task 12D.0: match the executable (argv), never a substring of an arbitrary command line, so shells, editors
    or `grep stream_relay` that merely mention a name are not conflicts (12D.0 Stage 0 false refusal)."""
    if not argv:
        return False
    base = [os.path.basename(a) for a in argv]
    if base[0] in SHELLS:
        return False
    if base[0] == 'gz' and len(argv) > 1 and argv[1] == 'sim':
        return True
    if base[0].startswith('ruby') and len(argv) > 2 and base[1] == 'gz' and argv[2] == 'sim':
        return True
    prog = base[1] if base[0].startswith('python') and len(base) > 1 else base[0]
    if prog in CONFLICT_EXES:                        # the program itself, or the script a Python interpreter runs
        return True
    if '-m' in argv[:3]:
        i = argv.index('-m')
        if i + 1 < len(argv) and argv[i + 1] in CONFLICT_MODULES:
            return True
    if 'ros2' in base[:4] and 'run' in argv[:5] and 'rar_benchmark' in base[:7]:
        return True                                  # `ros2 run rar_sim_bringup rar_benchmark ...` wrapper (fix 5)
    return 'ros2' in base[:3] and 'launch' in argv[:4] and 'nav2_benchmark.launch.py' in base


def ancestor_pids(pid=None, parent_of=None):
    """pid and every ancestor (from /proc); a harness must not count its own wrapper chain as a conflict."""
    def ppid(p):
        try:
            with open('/proc/%d/stat' % p) as f:
                return int(f.read().rsplit(')', 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            return 0
    parent_of = parent_of or ppid
    out, p = [], pid if pid is not None else os.getpid()
    while p and p not in out and len(out) < 64:
        out.append(p)
        p = parent_of(p)
    return out


def conflicting_processes(procs, own_pids=()):
    """procs: {pid: argv list or space-joined command line}. Benchmark processes still alive (a new run must not
    start). Patterns are kept in CONFLICT_PATTERNS for reference only."""
    own = set(own_pids)
    out = []
    for pid, cmd in procs.items():
        argv = cmd.split() if isinstance(cmd, str) else list(cmd)
        if pid not in own and _is_benchmark_process(argv):
            out.append((pid, ' '.join(argv)[:160]))
    return sorted(out)


def classify_evidence(res, series):
    """'infrastructure_failure': no accepted goal (nothing experimental recorded); 'incomplete': goal accepted but
    the outcome or core telemetry is missing, or a failure was recorded during the mission; 'complete' otherwise.
    Cleanup problems are reported separately (res['cleanup']) and do not by themselves make the data incomplete."""
    g = res.get('goal') or {}
    if not g.get('accepted'):
        return 'infrastructure_failure'
    if res.get('failures') or g.get('result_sim') is None or not series.get('gt') or not series.get('clock'):
        return 'incomplete'
    return 'complete'
