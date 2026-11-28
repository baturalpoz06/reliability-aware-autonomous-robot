"""Task 11B.1 evidence script: the SHIPPED enabled wrapper (nav2_enforced.launch.py start_reliability_nodes:=true).

Revision r2 (readiness, 26 November 2026) of the frozen targeted harness (SHA-256 50c97e51...c378ac8, a04/b05). Only:
  * Session A relays: the relay body is rar_sim_bringup.fault_relay (validated reliability/durability copied, history
    KEEP_LAST 10 instead of the undiscoverable UNKNOWN that crashed both a04 relays at create_publisher).
  * Session B legs: each goal is chosen by rar_sim_bringup.fault_legs from the fresh measured rest pose among the
    preregistered poses (farthest one, at least --min-leg-m long, else no goal and no fault); motion qualifies only
    with progress toward that goal, which replaces the alternate-direction proxy (b05: 0.25 m return leg).
  * Session B refuses any --goal/--start other than the preregistered poses; limiter status recording adds
    revoke_problem, realtime_steps, last_realtime_step_s and the limiter counters (b05 false stop attribution).
  Limit: with ~0.25 m travelled per fault leg, a third case of a three-target sequence finds no leg >= 0.60 m (about
  0.5 m to both poses) and is refused with a recorded reason; one- and two-target sequences are unaffected.
Revision r3 (26 November 2026, Task 11B.1 A1/A5 closure) of r2 (SHA-256 d23c55bc...c4c88a, a06/b07). Only:
  * A1 window rule `a1_window_ready` (> A1_PRE_FAULT_SIM = 2.0 sim s after drive start, the rule the rotation phase
    already used): the forward odometry fault now also waits for it (a06 injected 0.67 s after drive start, before
    the scorer's unchanged 1.0 s settle had elapsed, so A1 forward tracking was not evaluable).
  * --a-mode normal_cm (Session A only): same launch, relays, graph/identity/pre-motion gates and rest proofs, but no
    fault injection: NORMAL rotation and NORMAL forward segments ('rotation_normal', 'forward_normal'), each ended once
    the window rule holds, then the unchanged Collision Monitor approach. For the targeted A1/A5 session.
Revision r4 (Task 11B.2) of r3: records the supervisor's `reception_unknown` counter; nothing else changed.
All other gates, thresholds, signals and recordings are unchanged. The usage lines below are historical.

One session per invocation, one launch, no retries. Run it directly from a sourced workspace:

  python3 src/rar_sim_bringup/rar_sim_bringup/enforcement_validation.py --session B --run-id t11b1_b01 --domain 224 \
      --prereg results/task11b_1/PREREGISTRATION.md [--prereg-sha256 <hex>] [--kill monitor] [--restart]
  python3 src/rar_sim_bringup/rar_sim_bringup/enforcement_validation.py --session B --run-id t11b1_b02 --domain 226 \
      --prereg results/task11b_1/PREREGISTRATION.md --kill-sequence monitor supervisor limiter
  python3 src/rar_sim_bringup/rar_sim_bringup/enforcement_validation.py --session A --run-id t11b1_a01 --domain 225 \
      --prereg results/task11b_1/PREREGISTRATION.md

Pre-motion gate (both sessions): after the graph and identity checks, motion is only allowed once, within a bounded
readiness window, recent watchdog status and actuator (/cmd_vel_guarded) data exist and a fresh limiter diagnostic shows
decision_publishers=1 and enforcement=active. The snapshots are recorded in result.json 'premotion_gate'.

Session B: exact enabled wrapper, live defaults. After the graph, identity and readiness gates, a short NavigateToPose goal
is sent; once ground truth shows real movement AND the guarded actuator is nonzero AND fresh ground truth has been seen
for >= --prefault-gt-s sim seconds after the goal was accepted, ONE launch-generated process (--kill
monitor|supervisor|limiter|none) is SIGKILLed (pidfd of the verified owned process when available, otherwise identity is
rechecked immediately before the pid-only signal; never a process group), the reaction is observed for --observe-s wall
seconds, the goal is cancelled. --restart starts that process fresh (own log), waits for a fresh NORMAL decision and
confirms motion with a second goal back to the start pose.

--kill-sequence T1 [T2 [T3]] (B only, unique targets, max three, exclusive with --kill) runs several fault cases in the
SAME launch. A follow-on case starts only when the previous fault window ended, fresh ground truth shows rest and a zero
guarded command, the old goal's cancel/result is confirmed, exactly one owned restart of the previous target is proven
(distinct log, fresh NORMAL decision and limiter, graph checks) and a fresh accepted goal of an eligible leg (r2) shows
current motion toward it. Otherwise evidence is preserved and the remaining faults are skipped (no signal). The last case is only
restarted when --restart is given. Every goal/fault event carries label/target; result.json 'cases' and 'derived_cases'
hold the per-case windows ('<goal>_fault' labels). The actual /cmd_vel subscriber node name(s) seen in the graph are
recorded in result.json 'cmd_vel_subscribers'.

Session A: the same wrapper with monitored_imu_topic:=/rar_fault/imu monitored_odom_topic:=/rar_fault/odom passed to the
monitor AND supervisor. Two harness-owned relay processes (this script with --relay) copy /imu -> /rar_fault/imu and
/odom -> /rar_fault/odom with the source publisher's QoS; a gate file makes them drop (or, IMU only, bias) messages.
They never publish on a live topic. Faults: IMU during pure rotation (DEGRADED/recovery), odometry during forward motion
(STOP), then a Collision Monitor approach to the pillar. Commands go to /cmd_vel_nav only while Nav2 has no goal (A never
sends one, and refuses to publish if anything else published there in the last 3 s). Nothing is published on /cmd_vel,
/cmd_vel_smoothed, /cmd_vel_limited or /cmd_vel_guarded.

Output: <out-root>/<run-id>/ (fresh directory, never reused): result.json (summary, hashes, events, graph, identity,
checks), series.json (all recorded series), events.jsonl (flushed per event), launch.log, relay_*.log, restart_*.log.

Staged measurement names (events, wall = time.monotonic(), sim = /clock, epoch = time.time()):
  launch_started, sensors_ready, nav2_active, action_server_ready, supervisor_normal, graph_pre_motion,
  identity_pre_motion, premotion_gate, [A] nav_idle_confirmed, rotation_verified, imu_fault_on/off, odom_fault_on/off,
  cm_drive_*, [B] goalN_goal_sent, goalN_goal_accepted, goalN_movement_verified, goalN_prefault_ok, kill_pre_check,
  kill_sent, process_gone, node_left_graph, goalN_fault_window_end, goalN_goal_cancel_sent, goalN_goal_result, rest_proof,
  restart_started, restart_identity, restart_normal, sequence_skipped, goal(N+1)_*, graph_end.
Derived (result.json 'derived_kill'): kill -> first non-NORMAL decision, first zero /cmd_vel_limited, first zero /cmd_vel,
first ground-truth rest. Raw actuator (gz /cmd_vel_guarded), CM and watchdog records are in series.json.
Simulation only; no safety claim.
"""

import argparse
import glob
import hashlib
import json
import math
import os
import re
import signal
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
# The package directory must not shadow stdlib/third-party modules for this directly run script.
sys.path[:] = [p for p in sys.path if os.path.realpath(p or '.') != HERE]

TWIST = 'geometry_msgs/msg/Twist'
CHAIN = ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_limited', '/cmd_vel')
PROTECTED = ('/cmd_vel', '/cmd_vel_smoothed', '/cmd_vel_limited', '/cmd_vel_guarded')
NODES = {'monitor': ('sensor_health_monitor', 'rar_sensor_health'),
         'supervisor': ('rar_safety_supervisor', 'rar_safety_supervisor'),
         'limiter': ('rar_velocity_limiter', 'rar_velocity_limiter')}
RESTART_PARAMS = {'monitor': ['use_sim_time:=true'], 'supervisor': ['mode:=shadow', 'expected_prefix:=sensor_health'],
                  'limiter': []}
RELAYS = {'imu': ('/imu', '/rar_fault/imu'), 'odom': ('/odom', '/rar_fault/odom')}
LIVE_TOPICS = {'lidar': '/scan', 'imu': '/imu', 'odom': '/odom'}
DEFAULT_START = (-2.0, -0.5, 0.0)  # Shipped nav2_headless.launch.py default.
A1_PRE_FAULT_SIM = 2.0             # sim s after drive start before a fault/segment end: 1.0 s settle + 1.0 s window
PREREG_B_GOAL = (-1.0, -0.5, 0.0)  # results/task11b_1/PREREGISTRATION.md: Session B initial target (r2: leg candidate)
DIAG_KEYS = ('state', 'reasons', 'triggers', 'envelope_reason', 'v_max_mps', 'w_max_radps', 'decision_state',
             'decision_wall_s', 'stop_required', 'clock_stalled', 'enforcement', 'demand_level', 'recovery_reports',
             'diag_age_s', 'inputs', 'monitor_stamp_s', 'provenance_rejects', 'ignored_arrays',
             'decision_publishers', 'recovering', 'last_reason', 'last_factor', 'wall_s', 'topic',
             # r2: attributable limiter revocations (b05 false stop) and counters the limiter already publishes
             'revoke_problem', 'realtime_steps', 'last_realtime_step_s', 'malformed', 'accepted', 'duplicate',
             'out_of_order', 'zero_on_decision', 'zero_on_transition', 'stale_commands',
             'reception_unknown')                    # r4: supervisor reports with an inconsistent reception time
CLK = os.sysconf('SC_CLK_TCK')
PAGE = os.sysconf('SC_PAGE_SIZE')


# ----------------------------------------------------------------------------------------------- process helpers
def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 16), b''):
            h.update(chunk)
    return h.hexdigest()


def proc_stat(pid):
    with open('/proc/%d/stat' % pid) as f:
        s = f.read()
    rest = s.rsplit(')', 1)[1].split()
    return {'state': rest[0], 'ppid': int(rest[1]), 'pgid': int(rest[2]), 'utime': int(rest[11]),
            'stime': int(rest[12]), 'start': int(rest[19]), 'rss': int(rest[21])}


def scan_procs():
    out = {}
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                out[int(d)] = proc_stat(int(d))
            except (OSError, IndexError, ValueError):
                pass
    return out


def descendants(root, scan=None):
    scan = scan if scan is not None else scan_procs()
    kids = {}
    for pid, st in scan.items():
        kids.setdefault(st['ppid'], []).append(pid)
    out, todo = [], [root]
    while todo:
        for c in kids.get(todo.pop(), []):
            out.append(c)
            todo.append(c)
    return out


def cmdline(pid):
    try:
        with open('/proc/%d/cmdline' % pid, 'rb') as f:
            return [x.decode(errors='replace') for x in f.read().split(b'\0') if x]
    except OSError:
        return []


def env_subset(pid):
    try:
        with open('/proc/%d/environ' % pid, 'rb') as f:
            kv = dict(x.decode(errors='replace').split('=', 1) for x in f.read().split(b'\0') if b'=' in x)
        return {k: kv.get(k) for k in ('ROS_DOMAIN_ID', 'GZ_PARTITION')}
    except OSError:
        return None


def identity(pid, scan=None):
    st = (scan or {}).get(pid) or proc_stat(pid)
    try:
        exe = os.readlink('/proc/%d/exe' % pid)
    except OSError:
        exe = None
    return {'pid': pid, 'ppid': st['ppid'], 'pgid': st['pgid'], 'start_ticks': st['start'], 'exe': exe,
            'cmdline': cmdline(pid), 'env': env_subset(pid)}


def matches_node(pid, node, exe_name):
    """A python script process for `exe_name` carrying the launch remap __node:=<node> (not `ros2 run`/launch itself)."""
    cmd = cmdline(pid)
    if '__node:=%s' % node not in cmd or len(cmd) < 2:
        return False
    return any(os.path.basename(c) == exe_name for c in cmd[:2])


def find_owned(root, name, env_expect, me):
    node, exe = NODES[name]
    scan = scan_procs()
    mine = set(descendants(root, scan))
    owned = [identity(p, scan) for p in sorted(mine) if matches_node(p, node, exe)]
    foreign = []
    for p in scan:
        if p in mine or p in (root, me):
            continue
        cmd = cmdline(p)
        if ('__node:=%s' % node in cmd or any(os.path.basename(c) == exe for c in cmd[:2])) and \
                '--ros-args' in cmd:
            e = env_subset(p)
            foreign.append({'pid': p, 'cmdline': cmd[:6], 'env': e, 'same_env': e == env_expect})
    return owned, foreign


def usage(root):
    scan = scan_procs()
    pids = [root] + descendants(root, scan)
    rss = cpu = 0
    for p in pids:
        st = scan.get(p)
        if st:
            rss += st['rss'] * PAGE
            cpu += st['utime'] + st['stime']
    mem = None
    try:
        for ln in open('/proc/meminfo'):
            if ln.startswith('MemAvailable'):
                mem = int(ln.split()[1]) / 1024.0
    except OSError:
        pass
    return {'procs': len(pids), 'rss_mib': round(rss / 2 ** 20, 1), 'cpu_s': round(cpu / CLK, 2),
            'mem_available_mib': mem, 'load1': os.getloadavg()[0]}


def ang(d):
    return math.atan2(math.sin(d), math.cos(d))


def a1_window_ready(now_sim, start_sim):
    """True once the scorer's A1 steady window (drive start + 1.0 s settle, then >= 1.0 s) exists before an end/fault."""
    return now_sim - start_sim > A1_PRE_FAULT_SIM


# ----------------------------------------------------------------------------------------------------- relay mode
def relay_main(a):
    """Harness-owned relay (r2): rar_sim_bringup.fault_relay, source topic -> /rar_fault/<x> only, gate-file faults."""
    from rar_sim_bringup import fault_relay
    if fault_relay.RELAYS != RELAYS:
        sys.exit('relay topic map differs from the harness map')
    return fault_relay.run(a.relay, a.gate_file, a.count_file, a.relay_wait_s)


# ----------------------------------------------------------------------------------------------------- arguments
def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                 allow_abbrev=False)
    ap.add_argument('--session', choices=['A', 'B'])
    ap.add_argument('--run-id')
    ap.add_argument('--domain', type=int)
    ap.add_argument('--prereg', help='preregistration artifact (its SHA-256 is recorded)')
    ap.add_argument('--prereg-sha256', help='expected SHA-256 of the preregistration (verified when given)')
    ap.add_argument('--out-root', default='results/task11b_1')
    ap.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--goal', nargs=3, type=float, default=[-1.0, -0.5, 0.0], metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--kill', choices=['monitor', 'supervisor', 'limiter', 'none'], default=None,
                    help='single fault target (default monitor)')
    ap.add_argument('--kill-sequence', nargs='+', choices=['monitor', 'supervisor', 'limiter'], default=None,
                    help='Session B: ordered, unique fault targets (max 3) in one launch; exclusive with --kill')
    ap.add_argument('--restart', action='store_true')
    ap.add_argument('--total-wall-s', type=float, default=700.0)
    ap.add_argument('--sensor-ready-s', type=float, default=90.0)
    ap.add_argument('--nav2-ready-s', type=float, default=120.0)
    ap.add_argument('--supervisor-normal-s', type=float, default=60.0)
    ap.add_argument('--premotion-s', type=float, default=30.0, help='wall seconds for the pre-motion readiness gate')
    ap.add_argument('--premotion-recent-s', type=float, default=10.0,
                    help='max sim age of the latest watchdog/actuator record at the pre-motion gate')
    ap.add_argument('--prefault-gt-s', type=float, default=0.25,
                    help='sim seconds of fresh ground truth after the active goal before any signal (B)')
    ap.add_argument('--goal-timeout-s', type=float, default=90.0)
    ap.add_argument('--observe-s', type=float, default=8.0, help='wall seconds observed after the kill')
    ap.add_argument('--restart-wait-s', type=float, default=40.0)
    ap.add_argument('--move-min-m', type=float, default=0.20, help='GT displacement that verifies movement (B)')
    ap.add_argument('--move-min-speed', type=float, default=0.05)
    ap.add_argument('--min-leg-m', type=float, default=None,
                    help='B: minimum straight-line leg from the fresh rest pose (default/minimum fault_legs.MIN_LEG_M)')
    ap.add_argument('--move-min-yaw', type=float, default=0.30, help='GT yaw rate verifying rotation (A)')
    ap.add_argument('--imu-fault', choices=['bias', 'drop'], default='bias')
    ap.add_argument('--imu-bias', type=float, default=0.1)
    ap.add_argument('--imu-fault-s', type=float, default=4.0)
    ap.add_argument('--odom-fault-s', type=float, default=1.5)
    ap.add_argument('--recovery-window-s', type=float, default=8.0)
    ap.add_argument('--approach-guard-m', type=float, default=0.45)
    ap.add_argument('--cm-hard-guard-m', type=float, default=0.03)
    ap.add_argument('--cm-max-sim-s', type=float, default=25.0)
    ap.add_argument('--rot-max-sim-s', type=float, default=40.0)
    ap.add_argument('--a-mode', choices=['full', 'normal_cm'], default='full',
                    help='Session A: full (faults) or normal_cm (r3 targeted A1/A5, no fault injection)')
    ap.add_argument('--relay', choices=['imu', 'odom'], help=argparse.SUPPRESS)
    ap.add_argument('--gate-file', help=argparse.SUPPRESS)
    ap.add_argument('--count-file', help=argparse.SUPPRESS)
    ap.add_argument('--relay-wait-s', type=float, default=150.0, help=argparse.SUPPRESS)
    return ap.parse_args()


# ---------------------------------------------------------------------------------------------------------- main
def main():
    a = parse()
    if a.relay:
        return relay_main(a)
    if not (a.session and a.run_id and a.domain is not None and a.prereg):
        sys.exit('--session, --run-id, --domain and --prereg are required')
    if not 0 <= a.domain <= 232:
        sys.exit('invalid domain id')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}', a.run_id):
        sys.exit('invalid run id')
    if a.kill_sequence:
        if a.kill is not None:
            sys.exit('--kill-sequence and --kill are exclusive')
        if a.session != 'B':
            sys.exit('--kill-sequence is a Session B option')
        if len(a.kill_sequence) > 3 or len(set(a.kill_sequence)) != len(a.kill_sequence):
            sys.exit('--kill-sequence needs 1-3 unique targets')
    if a.kill is None:
        a.kill = 'monitor'
    if a.session != 'A' and a.a_mode != 'full':
        sys.exit('--a-mode is a Session A option')
    if a.session == 'A' and (a.restart or a.kill != 'monitor'):
        sys.exit('--kill/--restart are Session B options')
    if a.restart and a.kill == 'none' and not a.kill_sequence:
        sys.exit('--restart needs a --kill target')
    if a.session == 'B' and (tuple(a.goal) != PREREG_B_GOAL or (a.start and tuple(a.start) != DEFAULT_START)):
        sys.exit('Session B legs use only the preregistered poses: --goal %r, start %r' % (PREREG_B_GOAL, DEFAULT_START))
    from rar_sim_bringup.fault_legs import MIN_LEG_M
    if a.min_leg_m is None:
        a.min_leg_m = MIN_LEG_M
    if not (math.isfinite(a.min_leg_m) and a.min_leg_m >= MIN_LEG_M):
        sys.exit('--min-leg-m may only be at least %.2f m (stricter)' % MIN_LEG_M)
    if not os.path.isfile(a.prereg):
        sys.exit('preregistration artifact not found')
    prereg_sha = sha256_file(a.prereg)
    if a.prereg_sha256 and a.prereg_sha256.lower() != prereg_sha:
        sys.exit('preregistration SHA-256 mismatch: %s' % prereg_sha)
    out_root = os.path.abspath(a.out_root)
    os.makedirs(out_root, exist_ok=True)
    out = os.path.join(out_root, a.run_id)
    os.mkdir(out)                                              # fails if the run id was used: immutable run ids
    if not os.path.realpath(out).startswith(os.path.realpath(out_root) + os.sep):
        sys.exit('run directory escapes the output root')

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from rar_sim_bringup import fault_legs as fl
    from rar_sim_bringup import nav2_checks as nc
    from rar_sim_bringup import nav2_experiment as ne
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import Recorder, _wait_ready, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    from ament_index_python.packages import get_package_share_directory
    import rar_sim_bringup

    A = a.session == 'A'
    start = tuple(a.start) if a.start else ((-2.0, 0.0, 0.0) if A else DEFAULT_START)
    env = sim_env(a.domain, 'rar_t11b1_%s_%d' % (a.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    env_expect = {'ROS_DOMAIN_ID': env['ROS_DOMAIN_ID'], 'GZ_PARTITION': env['GZ_PARTITION']}
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    p_out = lambda name: os.path.join(out, name)               # noqa: E731
    launch_file = os.path.join(get_package_share_directory('rar_sim_bringup'), 'launch', 'nav2_enforced.launch.py')
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_enforced.launch.py', 'start_reliability_nodes:=true']
    if tuple(float(v) for v in start) != DEFAULT_START:
        cmd += ['x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2]]
    if A:
        cmd += ['monitored_imu_topic:=/rar_fault/imu', 'monitored_odom_topic:=/rar_fault/odom']
    mono0 = time.monotonic()
    res = {'run_id': a.run_id, 'session': a.session, 'domain_id': a.domain, 'launch_cmd': cmd, 'argv': sys.argv,
           'cwd': os.getcwd(), 'args': vars(a), 'start_pose': start, 'out_dir': out,
           'prereg': {'path': os.path.abspath(a.prereg), 'sha256': prereg_sha, 'expected_sha256': a.prereg_sha256},
           'source': {'harness': os.path.abspath(__file__), 'harness_sha256': sha256_file(__file__),
                      'installed_launch': launch_file, 'installed_launch_sha256': sha256_file(launch_file),
                      'package_file': getattr(rar_sim_bringup, '__file__', None), 'python': sys.version,
                      'identity': source_identity()},
           'started_epoch': time.time(), 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'events': [],
           'failures': [], 'graph': {}, 'graph_checks': {}, 'identity': {}, 'stops': {}, 'resources': [],
           'cmd_vel_subscribers': {}, 'cases': [], 'preexisting_gz_servers': leftover_sim_processes()}
    rec = {'nav': [], 'smoothed': [], 'limited': [], 'cmd_vel': [], 'decision': [], 'limiter': [], 'monitor': [],
           'nav_feedback': []}
    monitor_first = {}
    evf = open(p_out('events.jsonl'), 'w')
    deadline_total = mono0 + a.total_wall_s
    sim = SimSession(cmd, env, p_out('launch.log'))
    owned, relays = [], {}
    r = p = node = None
    last_sample = [0.0]
    gate_file = {k: p_out('gate_%s' % k) for k in RELAYS}
    count_file = {k: p_out('relay_%s_counts.json' % k) for k in RELAYS}
    nav_pub_box = [None]
    ac_box = [None]
    kill_ctx = {}

    def event(name, **kw):
        ev = dict(name=name, wall=round(time.monotonic(), 5), epoch=round(time.time(), 3),
                  sim=round(r.clock, 4) if r is not None and r.clock is not None else None, **kw)
        res['events'].append(ev)
        evf.write(json.dumps(ev, default=str) + '\n')
        evf.flush()
        return ev

    def fail(msg):
        res['failures'].append(msg)
        event('failure', message=msg)

    def sample():
        u = usage(sim.proc.pid)
        u.update(wall=round(time.monotonic(), 3), sim=r.clock if r is not None else None)
        prev = res['resources'][-1] if res['resources'] else None
        if prev and u['sim'] is not None and prev['sim'] is not None and u['wall'] > prev['wall']:
            u['rtf'] = round((u['sim'] - prev['sim']) / (u['wall'] - prev['wall']), 3)
        res['resources'].append(u)

    def tick():
        now = time.monotonic()
        if now > deadline_total:
            raise RuntimeError('total wall deadline exceeded')
        if now - last_sample[0] >= 2.0:
            last_sample[0] = now
            sample()
        if kill_ctx.get('watch') and now - kill_ctx.get('last_watch', 0) > 0.2:
            kill_ctx['last_watch'] = now
            if kill_ctx['node'] not in node.get_node_names():
                kill_ctx['watch'] = False
                event('node_left_graph', target=kill_ctx['name'], label=kill_ctx.get('label'))

    def spin_wall(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            tick()

    def spin_until(cond, wall_s):
        end = time.monotonic() + wall_s
        while time.monotonic() < end:
            if cond():
                return True
            rclpy.spin_once(node, timeout_sec=0.01)
            tick()
        return cond()

    def decision_state():
        return rec['decision'][-1][3]['state'] if rec['decision'] else None

    def gt_last():
        return r.gt[-1] if r.gt else None

    def gt_motion(dt=0.5):
        g = r.gt
        n = len(g)
        if n < 2:
            return None
        last, i = g[n - 1], n - 2
        while i > 0 and last[0] - g[i][0] < dt:
            i -= 1
        span = last[0] - g[i][0]
        if span < 0.5 * dt:
            return None
        return (math.hypot(last[1] - g[i][1], last[2] - g[i][2]) / span, ang(last[3] - g[i][3]) / span)

    def clearance():
        g = gt_last()
        return nc.footprint_pillar_clearance([tuple(g[1:4])])[0] if g else None

    def nav_pub():
        if nav_pub_box[0] is None:
            nav_pub_box[0] = node.create_publisher(Twist, '/cmd_vel_nav', 10)
            event('nav_publisher_created', topic=nav_pub_box[0].topic_name)
            if nav_pub_box[0].topic_name != '/cmd_vel_nav':
                raise RuntimeError('unexpected publisher topic')
            spin_until(lambda: nav_pub_box[0].get_subscription_count() >= 1, 10.0)
        return nav_pub_box[0]

    def twist_cb(key):
        return lambda m: rec[key].append((round(time.monotonic(), 5), round(r.clock or 0.0, 4), m.linear.x,
                                          m.angular.z))

    def diag_cb(key, name):
        def cb(arr):
            for s in arr.status:
                if name is not None and s.name != name:
                    continue
                kv = {x.key: x.value for x in s.values}
                row = (round(time.monotonic(), 5), round(r.clock or 0.0, 4), s.name,
                       {k: kv.get(k) for k in DIAG_KEYS})
                if key == 'monitor':
                    monitor_first.setdefault(s.name, dict(kv))
                    last = kill_ctx.setdefault('mon_last', {})
                    sig = (row[3]['state'], row[3]['reasons'])
                    if last.get(s.name) == sig:
                        continue
                    last[s.name] = sig
                rec[key].append(row)
        return cb

    def graph(tag, hard, *, quiet=False):
        own = node.get_name()
        g = {}
        topics = CHAIN + ('/cmd_vel_guarded', '/diagnostics', '/rar_supervisor/diagnostics',
                          '/rar_limiter/diagnostics', '/imu', '/odom', '/scan', '/rar_fault/imu', '/rar_fault/odom')
        for t in topics:
            pubs = node.get_publishers_info_by_topic(t)
            subs = node.get_subscriptions_info_by_topic(t)
            g[t] = {'pub_endpoints_raw': len(pubs), 'pubs': sorted(x.node_name for x in pubs if x.node_name != own),
                    'subs': sorted(x.node_name for x in subs if x.node_name != own),
                    'probe_publishes': any(x.node_name == own for x in pubs),
                    'types': sorted({x.topic_type for x in pubs} | {x.topic_type for x in subs})}
        names = node.get_node_names()
        g['_nodes'] = sorted(names)
        res['graph'][tag] = g
        res['cmd_vel_subscribers'][tag] = list(g['/cmd_vel']['subs'])     # exact bridge subscriber name(s)
        lim, sup, mon = NODES['limiter'][0], NODES['supervisor'][0], NODES['monitor'][0]
        c = {'nav_sub_is_smoother': g['/cmd_vel_nav']['subs'] == ['velocity_smoother'],
             'smoothed_one_pub_smoother': g['/cmd_vel_smoothed']['pubs'] == ['velocity_smoother'],
             'smoothed_sub_only_limiter': g['/cmd_vel_smoothed']['subs'] == [lim],
             'limited_one_pub_limiter': g['/cmd_vel_limited']['pubs'] == [lim],
             'limited_sub_only_cm': g['/cmd_vel_limited']['subs'] == ['collision_monitor'],
             'cmd_vel_one_pub_cm': g['/cmd_vel']['pubs'] == ['collision_monitor'],
             'cmd_vel_one_sub_bridge': len(g['/cmd_vel']['subs']) == 1,
             'chain_types_twist': all(g[t]['types'] == [TWIST] for t in CHAIN),
             'supervisor_diag_sole_pub': g['/rar_supervisor/diagnostics']['pubs'] == [sup],
             'limiter_diag_sole_pub': g['/rar_limiter/diagnostics']['pubs'] == [lim],
             'monitor_diag_one_pub': (g['/diagnostics']['pubs'].count(mon) == 1
                                      and (set(g['/diagnostics']['pubs']) - {mon}) <= {
                                          'lifecycle_manager_localization', 'lifecycle_manager_navigation'}),
             'probe_no_protected_pub': not any(g[t]['probe_publishes'] for t in PROTECTED if t in g),
             'expected_nodes_once': all(names.count(n) == 1 for n in (lim, sup, mon, 'collision_monitor',
                                                                      'velocity_smoother', 'controller_server'))}
        if A:
            c['relay_sole_pubs'] = (g['/rar_fault/imu']['pubs'] == ['rar_fault_relay_imu'] and
                                    g['/rar_fault/odom']['pubs'] == ['rar_fault_relay_odom'])
            c['live_topics_not_relayed'] = not any(n.startswith('rar_fault_relay') for t in ('/imu', '/odom', '/scan')
                                                   for n in g[t]['pubs'])
            c['relay_nodes_once'] = all(names.count(n) == 1 for n in ('rar_fault_relay_imu', 'rar_fault_relay_odom'))
        res['graph_checks'][tag] = c
        if not quiet:
            event('graph_' + tag, ok=all(c.values()), failed=[k for k, v in c.items() if not v],
                  cmd_vel_subscribers=g['/cmd_vel']['subs'])
        if hard and not all(c.values()):
            raise RuntimeError('graph check failed (%s): %s' % (tag, [k for k, v in c.items() if not v]))
        return c

    def identify(tag, hard):
        found, bad = {}, []
        for name in NODES:
            own, foreign = find_owned(sim.proc.pid, name, env_expect, os.getpid())
            found[name] = {'owned': own, 'foreign': foreign}
            if len(own) != 1:
                bad.append('%s owned matches=%d' % (name, len(own)))
            elif own[0]['env'] != env_expect or 'python' not in os.path.basename(own[0]['exe'] or ''):
                bad.append('%s env/exe mismatch %s %s' % (name, own[0]['env'], own[0]['exe']))
            if any(f['same_env'] for f in foreign):
                bad.append('%s foreign process in the same domain/partition' % name)
        res['identity'][tag] = found
        event('identity_' + tag, ok=not bad, problems=bad,
              pids={k: [o['pid'] for o in v['owned']] for k, v in found.items()})
        if hard and bad:
            raise RuntimeError('process identity check failed: %s' % bad)
        return found

    def num(x):
        try:
            return float(x)
        except (TypeError, ValueError):
            return None

    def premotion_gate():
        """Bounded readiness: recent watchdog + actuator data and a fresh limiter diag (1 decision publisher, active)."""
        gate = res['premotion_gate'] = {'valid': False, 'snapshots': []}
        end, last_snap = time.monotonic() + a.premotion_s, 0.0
        previous_sim, last_progress = None, -math.inf
        while True:
            now, sim_now = time.monotonic(), r.clock
            if sim_now is not None and previous_sim is not None and sim_now > previous_sim:
                last_progress = now
            previous_sim = sim_now
            wd = list(p.wd_status)[-1:]
            act = list(p.act_copy())[-1:]
            lm = rec['limiter'][-1] if rec['limiter'] else None
            wd_text = wd[-1][1] if wd else ''
            fields = dict(item.split('=', 1) for item in wd_text.split() if '=' in item)
            reason = act[-1][3] if act else None
            guarded_zero = bool(act) and act[-1][1:3] == (0.0, 0.0)
            # A deliberately idle watchdog can be ACTIVE on zero input, or STALE while holding zero.
            watchdog_ok = (fields.get('invalid') == '0' and num(fields.get('timeout')) == 0.25
                           and ((fields.get('state') == 'ACTIVE' and reason == 'input')
                                or (fields.get('state') == 'STALE' and reason in ('initial', 'repeat', 'timeout'))))
            snap = {'wall': round(now, 3), 'sim': sim_now,
                    'clock_progress': sim_now is not None and now - last_progress <= 0.5,
                    'watchdog_recent': (bool(wd) and sim_now is not None
                                        and -0.10 <= sim_now - wd[-1][0] <= a.premotion_recent_s),
                    'actuator_recent': (bool(act) and sim_now is not None
                                        and -0.10 <= sim_now - act[-1][0] <= a.premotion_recent_s),
                    'guarded_zero': guarded_zero, 'watchdog_ok': watchdog_ok,
                    'limiter_fresh': lm is not None and now - lm[0] <= 0.25,
                    'limiter_normal': (lm is not None and lm[3].get('decision_state') == 'NORMAL'
                                       and (num(lm[3].get('v_max_mps')) or 0) > 0
                                       and (num(lm[3].get('w_max_radps')) or 0) > 0),
                    'decision_publishers': lm[3].get('decision_publishers') if lm else None,
                    'enforcement': lm[3].get('enforcement') if lm else None,
                    'watchdog_last': wd[-1][1] if wd else None}
            snap['single_decision_publisher'] = num(snap['decision_publishers']) == 1.0
            snap['enforcement_active'] = str(snap['enforcement']).strip().lower() == 'active'
            ok = all(snap[k] for k in ('clock_progress', 'watchdog_recent', 'actuator_recent', 'guarded_zero',
                                       'watchdog_ok', 'limiter_fresh', 'limiter_normal',
                                       'single_decision_publisher', 'enforcement_active'))
            if ok or now - last_snap >= 1.0:
                last_snap = now
                if len(gate['snapshots']) < 60:
                    gate['snapshots'].append(snap)
            if ok:
                gate['valid'] = True
                event('premotion_gate', ok=True, snapshot=snap)
                return
            if now > end:
                event('premotion_gate', ok=False, snapshot=snap)
                raise RuntimeError('pre-motion gate not satisfied: %s' % snap)
            rclpy.spin_once(node, timeout_sec=0.05)
            tick()

    def prefault_ok(t_acc):
        """Guarded actuator nonzero and fresh GT for >= prefault_gt_s sim seconds after the goal became active."""
        now_sim = r.clock or 0.0
        first = last = None
        for g in reversed(r.gt):
            if g[0] < t_acc:
                break
            first = g[0]
            if last is None:
                last = g[0]
        gt_ok = first is not None and last - first >= a.prefault_gt_s and now_sim - last <= 0.5
        acts = list(p.act_copy())[-1:]
        act_ok = bool(acts) and acts[-1][0] >= max(t_acc, now_sim - 1.0) and \
            (abs(acts[-1][1]) > 1e-3 or abs(acts[-1][2]) > 1e-3)
        return gt_ok and act_ok, {'gt_span_sim_s': round(last - first, 4) if first is not None else None,
                                  'gt_age_sim_s': round(now_sim - last, 4) if last is not None else None,
                                  'gt_ok': gt_ok, 'actuator_nonzero_fresh': act_ok,
                                  'actuator_last': acts[-1][:3] if acts else None}

    def set_gate(which, mode):
        with open(gate_file[which], 'w') as f:
            f.write(mode)
        event('%s_fault_on' % which, mode=mode)

    def clear_gate(which):
        try:
            os.remove(gate_file[which])
        except FileNotFoundError:
            pass
        event('%s_fault_off' % which)

    def drive(v, w, max_sim_s, label, until=None, hooks=(), wall_s=90.0):
        """20 Hz (sim time) command on /cmd_vel_nav; hooks are one-shot [cond, fn, done]; returns the end reason."""
        tw = Twist()
        tw.linear.x, tw.angular.z = v, w
        pub = nav_pub()
        hooks = [[c, f, False] for c, f in hooks]
        t0, w0, last, reason = r.clock, time.monotonic(), -1.0, 'sim_limit'
        event('drive_start', label=label, v=v, w=w, max_sim_s=max_sim_s)
        while True:
            if r.clock - t0 >= max_sim_s:
                break
            if time.monotonic() - w0 > wall_s:
                reason = 'wall_limit'
                break
            for h in hooks:
                if not h[2] and h[0]():
                    h[2] = True
                    h[1]()
            if until is not None and until():
                reason = 'until'
                break
            if r.clock - last >= 0.05:
                pub.publish(tw)
                last = r.clock
            rclpy.spin_once(node, timeout_sec=0.005)
            tick()
        event('drive_end', label=label, reason=reason, gt=gt_last(), clearance=clearance())
        return reason

    def rest(sim_s, label='rest'):
        drive(0.0, 0.0, sim_s, label, wall_s=sim_s * 4 + 10)

    # ---------------------------------------------------------------------------------------- session B pieces
    def verify_target(name, idt):
        """Fresh identity check of the owned process; foreign same-domain look-alikes are never candidates."""
        problems = []
        try:
            st = proc_stat(idt['pid'])
        except OSError:
            return False, ['process gone'], None
        if st['start'] != idt['start_ticks']:
            problems.append('start ticks changed')
        if idt['pid'] not in descendants(sim.proc.pid):
            problems.append('not in launch tree')
        if not matches_node(idt['pid'], NODES[name][0], NODES[name][1]):
            problems.append('cmdline mismatch')
        if env_subset(idt['pid']) != env_expect:
            problems.append('env mismatch')
        own, foreign = find_owned(sim.proc.pid, name, env_expect, os.getpid())
        if [o['pid'] for o in own] != [idt['pid']]:
            problems.append('owned matches %s' % [o['pid'] for o in own])
        if any(f['same_env'] for f in foreign):
            problems.append('foreign same-domain process present')
        return not problems, problems, st['state']

    def target_gids(target):
        topic = {'monitor': '/diagnostics', 'supervisor': '/rar_supervisor/diagnostics',
                 'limiter': '/rar_limiter/diagnostics'}[target]
        return sorted(bytes(ep.endpoint_gid).hex() for ep in node.get_publishers_info_by_topic(topic)
                      if ep.node_name == NODES[target][0])

    def fault_gate(label, motion_since):
        now = time.monotonic()
        moving, details = prefault_ok(motion_since)
        decision = rec['decision'][-1] if rec['decision'] else None
        limiter = rec['limiter'][-1] if rec['limiter'] else None
        healthy = (decision is not None and now - decision[0] <= 0.6 and decision_state() == 'NORMAL'
                   and limiter is not None and now - limiter[0] <= 0.6
                   and limiter[3]['decision_state'] == 'NORMAL'
                   and num(limiter[3].get('decision_publishers')) == 1.0
                   and str(limiter[3].get('enforcement')).strip().lower() == 'active')
        graph_ok = all(graph('prefault_' + label, False).values())
        ok = bool(moving and healthy and graph_ok)
        event('fault_gate', label=label, ok=ok, healthy=healthy, graph_ok=graph_ok, **details)
        if not ok:
            fail('%s: blocked by pre-fault motion, decision or ownership gate' % label)
        return ok

    def kill_target(name, label, case, motion_since):
        if not fault_gate(label, motion_since):
            return False
        original_gids = target_gids(name)
        if len(original_gids) != 1 or not original_gids[0] or not any(bytes.fromhex(original_gids[0])):
            fail('%s: refusing signal without exactly one identifiable original endpoint' % label)
            return False
        event('prefault_target_gid', label=label, target=name, gids=original_gids)
        idt = res['identity']['pre_motion'][name]['owned'][0]
        pidfd = None
        if hasattr(os, 'pidfd_open') and hasattr(signal, 'pidfd_send_signal'):
            try:
                pidfd = os.pidfd_open(idt['pid'])             # taken BEFORE the check so the check binds to it
            except OSError:
                pidfd = None
        try:
            ok, problems, state = verify_target(name, idt)
            event('kill_pre_check', target=name, label=label, pid=idt['pid'], same_process=ok, problems=problems,
                  state=state, method='pidfd' if pidfd is not None else 'pid_recheck')
            if not ok:
                fail('%s: refusing to signal %s: %s' % (label, name, problems))
                return False
            before = {k: [o['pid'] for o in find_owned(sim.proc.pid, k, env_expect, os.getpid())[0]] for k in NODES}
            kill_ctx.update(name=name, node=NODES[name][0], watch=True, pid=idt['pid'], label=label,
                            original_gid=original_gids[0])
            if pidfd is not None:
                signal.pidfd_send_signal(pidfd, signal.SIGKILL)
            else:
                ok2, problems2, _ = verify_target(name, idt)       # immediately before the pid-only signal
                if not ok2:
                    kill_ctx['watch'] = False
                    fail('%s: refusing pid-only signal to %s: %s' % (label, name, problems2))
                    return False
                os.kill(idt['pid'], signal.SIGKILL)               # one verified pid, never a process group
        finally:
            if pidfd is not None:
                os.close(pidfd)
        ks = event('kill_sent', target=name, label=label, fault_label='%s_fault' % label, pid=idt['pid'],
                   gt=gt_last(), decision=decision_state(), others_before=before,
                   method='pidfd' if pidfd is not None else 'pid_recheck')
        case.update(sent=True, kill_wall=ks['wall'], kill_sim=ks['sim'], pid=idt['pid'])
        t1 = time.monotonic()
        while time.monotonic() - t1 < 3.0:
            try:
                if proc_stat(idt['pid'])['state'] == 'Z':
                    break
            except OSError:
                break
            rclpy.spin_once(node, timeout_sec=0.005)
            tick()
        try:
            gone = proc_stat(idt['pid'])['state'] == 'Z'
        except OSError:
            gone = True
        event('process_gone', target=name, label=label, gone=gone, seconds=round(time.monotonic() - t1, 3))
        after = {k: [o['pid'] for o in find_owned(sim.proc.pid, k, env_expect, os.getpid())[0]] for k in NODES}
        unchanged = all(after[k] == before[k] for k in NODES if k != name)
        event('others_after_kill', label=label, target=name, after=after, others_unchanged=unchanged)
        case['isolated_exit'] = gone and unchanged
        if not case['isolated_exit']:
            fail('%s: process exit or isolation was not verified' % label)
        return True

    def goal_phase(label, goal, on_verified=None, observe_s=2.0, target=None):
        from nav2_msgs.action import NavigateToPose
        ac = ac_box[0]
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = node.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = goal[0], goal[1]
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
        s0 = gt_last()
        fb_last = [0.0]

        def fb(m):
            now = time.monotonic()
            if now - fb_last[0] >= 1.0:
                fb_last[0] = now
                rec['nav_feedback'].append((round(now, 3), round(r.clock or 0.0, 3), label,
                                            float(m.feedback.distance_remaining)))
        out_ = {'label': label, 'target': target, 'goal': goal, 'gt_start': s0, 'accepted': False, 'verified': False,
                'result': None, 'fired': False, 'vec': None, 'progress_m': None, 'toward': None}
        event('%s_goal_sent' % label, label=label, target=target, goal=goal, gt=s0)
        fut = ac.send_goal_async(g, feedback_callback=fb)
        if not spin_until(fut.done, 20.0) or not fut.result().accepted:
            fail('%s goal not accepted' % label)
            return out_
        gh = fut.result()
        out_['accepted'] = True
        t_acc = r.clock or 0.0
        event('%s_goal_accepted' % label, label=label, target=target)
        rfut = gh.get_result_async()
        t_w, t_ver, t_fire, last_gate, gate_dead = time.monotonic(), None, None, 0.0, False
        while time.monotonic() - t_w < a.goal_timeout_s and not rfut.done():
            rclpy.spin_once(node, timeout_sec=0.005)
            tick()
            now = time.monotonic()
            if t_ver is None:
                m, g1 = gt_motion(0.5), gt_last()
                d = math.hypot(g1[1] - s0[1], g1[2] - s0[2]) if g1 and s0 else 0.0
                if m and m[0] >= a.move_min_speed and d >= a.move_min_m:
                    t_ver = now
                    out_['verified'] = True
                    out_['vec'] = (g1[1] - s0[1], g1[2] - s0[2])
                    out_['progress_m'] = fl.progress_toward((s0[1], s0[2]), (g1[1], g1[2]), goal)
                    out_['toward'] = out_['progress_m'] > 0.0          # r2: closer to THIS goal than at acceptance
                    event('%s_movement_verified' % label, label=label, target=target, displacement=d, speed=m[0],
                          yaw_rate=m[1], progress_m=out_['progress_m'], toward=out_['toward'])
                continue
            if on_verified and not out_['fired'] and not gate_dead and now - last_gate >= 0.1:
                last_gate = now
                ok, info = prefault_ok(t_acc)
                if ok and out_['toward'] is True:
                    out_['fired'] = True
                    t_fire = now
                    event('%s_prefault_ok' % label, label=label, target=target, **info)
                    if not on_verified(t_acc):
                        gate_dead = True                         # refused: nothing was sent
                        out_['fired'] = False
                elif now - t_ver > 5.0:
                    gate_dead = True
                    fail('%s: pre-fault gate not satisfied (toward=%s %s); no signal sent' %
                         (label, out_['toward'], info))
            if gate_dead:
                break
            ref = t_fire if on_verified else t_ver
            if ref is not None and now - ref >= observe_s:
                break
        if out_['fired']:
            event('%s_fault_window_end' % label, label=label, target=target, fault_label='%s_fault' % label)
        if rfut.done():
            out_['result'] = int(rfut.result().status)
            event('%s_goal_result' % label, label=label, status=out_['result'])
        else:
            event('%s_goal_cancel_sent' % label, label=label)
            cf = gh.cancel_goal_async()
            spin_until(cf.done, 5.0)
            spin_until(rfut.done, 5.0)
            out_['result'] = int(rfut.result().status) if rfut.done() else 'cancel_unconfirmed'
            event('%s_goal_result' % label, label=label, status=out_['result'], cancelled=True)
        if not out_['verified']:
            fail('%s: movement not verified (goal ended or timed out first)' % label)
        elif out_['toward'] is not True:
            fail('%s: goal motion did not progress toward the goal' % label)
        spin_wall(1.0)
        out_['gt_end'], out_['gt_motion_end'] = gt_last(), gt_motion(0.5)
        return out_

    def rest_proof(label, timeout=15.0):
        """Fresh pose shows rest and the latest guarded command is zero (zero /cmd_vel_nav only without a Nav2 goal)."""
        t0, zeroed = time.monotonic(), False
        info = None
        while time.monotonic() - t0 < timeout:
            gl, m = gt_last(), gt_motion(0.5)
            acts = list(p.act_copy())[-1:]
            fresh = gl is not None and (r.clock or 0.0) - gl[0] <= 0.5
            at_rest = m is not None and m[0] < 0.01 and abs(m[1]) < 0.02
            zero = bool(acts) and abs(acts[-1][1]) < 1e-6 and abs(acts[-1][2]) < 1e-6
            info = {'fresh_gt': fresh, 'at_rest': at_rest, 'guarded_zero': zero, 'motion': m,
                    'actuator_last': acts[-1][:3] if acts else None}
            if fresh and at_rest and zero:
                event('rest_proof', label=label, ok=True, **info)
                return True
            if not zeroed and time.monotonic() - t0 > 4.0:
                zeroed = True
                rest(1.5, 'recovery_zero_' + label)
            spin_wall(0.1)
        event('rest_proof', label=label, ok=False, **(info or {}))
        return False

    def restart_target(kill, label, sfx):
        node_name, exe = NODES[kill]
        old_pid = kill_ctx.get('pid')
        t_r = time.monotonic()
        s = SimSession(['ros2', 'run', 'rar_sim_bringup', exe, '--ros-args', '-r', '__node:=' + node_name] +
                       [x for q in RESTART_PARAMS[kill] for x in ('-p', q)], env, p_out('restart_%s.log' % kill))
        s.start()
        owned.append(s)
        event('restart_started', target=kill, label=label, pid=s.proc.pid, log='restart_%s.log' % kill)
        spin_until(lambda: any(matches_node(x, node_name, exe) for x in descendants(s.proc.pid)), 20.0)
        ids = [identity(x) for x in descendants(s.proc.pid) if matches_node(x, node_name, exe)]
        every = [x for x in scan_procs() if matches_node(x, node_name, exe)]
        exact = (len(ids) == 1 and every == [ids[0]['pid']] and ids[0]['env'] == env_expect and
                 ids[0]['pid'] != old_pid)
        event('restart_identity', target=kill, label=label, ok=exact, identities=ids, all_matching_pids=every)
        if not exact:
            fail('%s: restart of %s is not exactly one owned process' % (label, kill))
            return False

        def fresh_normal():
            d = rec['decision'][-1] if rec['decision'] else None
            lm = rec['limiter'][-1] if rec['limiter'] else None
            return (d is not None and d[0] > t_r and d[3]['state'] == 'NORMAL' and lm is not None and
                    lm[0] > t_r and lm[3]['decision_state'] == 'NORMAL' and float(lm[3]['v_max_mps'] or 0) > 0 and
                    num(lm[3].get('decision_publishers')) == 1.0 and
                    str(lm[3].get('enforcement')).strip().lower() == 'active')
        original = kill_ctx['original_gid']
        replacement = ids[0]
        restart_clock = r.clock
        stable_since = None
        stable_gid = None
        stable_clock = None
        stable_act_at = None

        def recent_zero():
            acts = p.act_copy()
            if not acts or r.clock is None or restart_clock is None:
                return False, None
            last = acts[-1]
            zero = (last[0] > restart_clock and -0.10 <= r.clock - last[0] <= 0.5
                    and abs(last[1]) < 1e-6 and abs(last[2]) < 1e-6)
            if zero and stable_act_at is not None:
                zero = not any(abs(v) >= 1e-6 or abs(w) >= 1e-6
                               for t, v, w, _ in acts if t >= stable_act_at)
            return zero, last

        def replacement_state():
            matching = [p for p in scan_procs() if matches_node(p, node_name, exe)]
            st = None
            try:
                st = proc_stat(replacement['pid'])
                owned_only = matching == [replacement['pid']] and st['state'] != 'Z' and (
                    st['start'] == replacement['start_ticks']) and replacement['pid'] in descendants(s.proc.pid)
            except OSError:
                owned_only = False
            return matching, st, owned_only

        def rest_now():
            motion = gt_motion(0.5)
            pos = gt_last()
            zero, act = recent_zero()
            stopped = (motion is not None and motion[0] < 0.01 and abs(motion[1]) < 0.02
                       and pos is not None and -0.10 <= (r.clock or 0) - pos[0] <= 0.5 and zero)
            return bool(stopped), act

        def normal_now():
            now = time.monotonic()
            return (fresh_normal() and now - rec['decision'][-1][0] <= 0.6
                    and now - rec['limiter'][-1][0] <= 0.6)

        deadline = t_r + a.restart_wait_s
        while time.monotonic() <= deadline:
            matching, st, owned_only = replacement_state()
            gids = target_gids(kill)
            new = [gid for gid in gids if gid != original]
            bad_gid = any(not gid or not any(bytes.fromhex(gid)) for gid in gids)
            c = graph('restart_sample' + sfx, False, quiet=True)
            failed = [key for key, value in c.items() if not value]
            stopped, act = rest_now()
            normal = normal_now()
            now = time.monotonic()
            event('restart_graph_sample', label=label, target=kill, original_gid=original, gids=gids,
                  pids=matching, observed_start_ticks=st['start'] if st else None, owned_only=owned_only,
                  checks=c, failed=failed, sim_clock=r.clock, guarded_last=act, stopped=bool(stopped), fresh_normal=normal)
            if not owned_only or len(new) > 1 or bad_gid:
                fail('%s: ambiguous live publisher ownership at restart of %s' % (label, kill))
                return False
            clean = gids == new and len(new) == 1 and not failed and bool(stopped) and normal
            if not clean:
                stable_since = stable_gid = stable_clock = stable_act_at = None
            elif stable_since is None or stable_gid != new[0]:
                stable_since, stable_gid, stable_clock = now, new[0], r.clock
                stable_act_at = act[0]
            elif now - stable_since >= 2.0 and r.clock - stable_clock >= 1.0:
                checked_graph = all(graph('after_restart' + sfx, False).values())
                checked_gids = target_gids(kill)
                checked_pids, checked_stat, checked_owner = replacement_state()
                checked_rest, checked_act = rest_now()
                checked_normal = normal_now()
                released_at = time.monotonic()
                if not (checked_graph and checked_gids == [stable_gid] and checked_owner and checked_normal
                        and checked_rest and checked_act[0] > stable_act_at and released_at <= deadline):
                    event('restart_release_failed', target=kill, label=label, gids=checked_gids,
                          graph_ok=checked_graph, pids=checked_pids,
                          observed_start_ticks=checked_stat['start'] if checked_stat else None,
                          owned_only=checked_owner, guarded_last=checked_act, stopped=checked_rest,
                          fresh_normal=checked_normal, within_deadline=released_at <= deadline)
                    fail('%s: final restart release check failed for %s' % (label, kill))
                    return False
                event('restart_normal', target=kill, label=label, gid=stable_gid,
                      seconds=round(released_at - t_r, 2), dwell=round(released_at - stable_since, 2))
                return True
            spin_wall(0.25)
        fail('%s: restart exclusivity, fresh NORMAL and rest did not stabilize by %.0f s' % (label, a.restart_wait_s))
        return False

    # --------------------------------------------------------------------------------------------------- run
    try:
        sim.start()
        event('launch_started', pid=sim.proc.pid, cmd=cmd)
        if A:
            for k in RELAYS:
                s = SimSession([sys.executable, os.path.abspath(__file__), '--relay', k, '--gate-file', gate_file[k],
                                '--count-file', count_file[k]], env, p_out('relay_%s.log' % k))
                s.start()
                relays[k] = s
                event('relay_started', relay=k, pid=s.proc.pid, source=RELAYS[k][0], target=RELAYS[k][1])
        rclpy.init()
        r = Recorder()
        p = ne.Nav2Probe(r)
        node = r.node
        for key, topic in (('smoothed', '/cmd_vel_smoothed'), ('limited', '/cmd_vel_limited'),
                           ('cmd_vel', '/cmd_vel'), ('nav', '/cmd_vel_nav')):
            node.create_subscription(Twist, topic, twist_cb(key), 200)
        node.create_subscription(DiagnosticArray, '/rar_supervisor/diagnostics',
                                 diag_cb('decision', 'rar_supervisor: decision'), 100)
        node.create_subscription(DiagnosticArray, '/rar_limiter/diagnostics',
                                 diag_cb('limiter', 'rar_limiter: status'), 100)
        node.create_subscription(DiagnosticArray, '/diagnostics', diag_cb('monitor', None), 100)
        if _wait_ready(r, True, a.sensor_ready_s) is None:
            raise RuntimeError('sensor streams not ready')
        event('sensors_ready')
        log_path = p_out('launch.log')
        t1 = time.monotonic()
        while time.monotonic() - t1 < a.nav2_ready_s:
            spin_wall(1.0)
            if open(log_path, errors='replace').read().count('Managed nodes are active') >= 2:
                break
        else:
            raise RuntimeError('Nav2 lifecycle managers not active')
        event('nav2_active')
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        ac_box[0] = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        if not ac_box[0].wait_for_server(timeout_sec=a.nav2_ready_s):
            raise RuntimeError('navigate_to_pose action server not ready')
        event('action_server_ready')
        if not spin_until(lambda: decision_state() == 'NORMAL', a.supervisor_normal_s):
            raise RuntimeError('supervisor never NORMAL (state %s)' % decision_state())
        spin_wall(2.0)
        if decision_state() != 'NORMAL':
            raise RuntimeError('supervisor left NORMAL before motion')
        event('supervisor_normal')
        want = dict(LIVE_TOPICS)
        if A:
            want.update(imu='/rar_fault/imu', odom='/rar_fault/odom')
        got = {k: '/' + monitor_first.get('sensor_health: %s' % k, {}).get('topic', '').lstrip('/') for k in want}
        res['monitor_topics'] = {'wanted': want, 'got': got}
        if got != want:
            raise RuntimeError('monitor topics %s differ from %s' % (got, want))
        graph('pre_motion', True)
        identify('pre_motion', True)
        premotion_gate()
        res['source']['launch_log_sha256_pre_motion'] = sha256_file(log_path)
        sample()

        if A:
            if [x for x in rec['nav'] if x[0] > time.monotonic() - 3.0]:
                raise RuntimeError('something publishes on /cmd_vel_nav (Nav2 not idle); not publishing')
            event('nav_idle_confirmed', messages_last_3s=0)
            rest(2.0, 'initial_rest')
            if not rest_proof('before_rotation'):
                raise RuntimeError('initial rest before rotation was not verified')
            # P1: pure rotation, IMU fault (DEGRADED) then recovery window
            ph = {}

            def rot_ok():
                m = gt_motion(1.0)
                return m is not None and abs(m[1]) >= a.move_min_yaw and a1_window_ready(r.clock, ph['t0'])

            def imu_on():
                if not fault_gate('imu', ph['t0']):
                    raise RuntimeError('IMU fault gate failed')
                identify('prefault_imu', True)
                event('rotation_verified', gt=gt_last(), motion=gt_motion(1.0))
                ph['on'] = r.clock
                set_gate('imu', 'drop' if a.imu_fault == 'drop' else 'bias=%r' % a.imu_bias)

            def imu_off():
                ph['off'] = r.clock
                clear_gate('imu')
            ph['t0'] = r.clock
            if a.a_mode == 'normal_cm':                         # r3 targeted: NORMAL rotation, no fault
                reason = drive(0.0, 0.5, a.rot_max_sim_s, 'rotation_normal', until=rot_ok)
                if reason != 'until':
                    fail('NORMAL rotation window not reached (%s)' % reason)
            else:
                drive(0.0, 0.5, a.rot_max_sim_s, 'rotation_imu_fault', hooks=[
                    (rot_ok, imu_on), (lambda: 'on' in ph and r.clock - ph['on'] >= a.imu_fault_s, imu_off)],
                    until=lambda: 'off' in ph and r.clock - ph['off'] >= a.recovery_window_s)
                if 'on' not in ph:
                    fail('rotation never verified; IMU fault not applied')
                if 'off' not in ph and os.path.exists(gate_file['imu']):
                    clear_gate('imu')
            rest(3.0, 'rest_after_rotation')
            if not rest_proof('after_rotation'):
                raise RuntimeError('rest after rotation was not verified')
            # P2: closed-loop alignment to the start yaw
            event('align_start')
            tw, ok_since, t_g, last = Twist(), None, time.monotonic() + 40.0, -1.0
            pub = nav_pub()
            aligned = False
            while time.monotonic() < t_g:
                g = gt_last()
                err = ang(g[3] - start[2])
                if abs(err) < 0.03:
                    ok_since = ok_since or r.clock
                    if r.clock - ok_since > 1.0:
                        aligned = True
                        break
                else:
                    ok_since = None
                tw.angular.z = max(-0.4, min(0.4, -1.5 * err))
                if r.clock - last >= 0.05:
                    pub.publish(tw)
                    last = r.clock
                rclpy.spin_once(node, timeout_sec=0.005)
                tick()
            event('align_end', aligned=aligned, gt=gt_last())
            rest(2.0, 'rest_after_align')
            if not rest_proof('after_align'):
                raise RuntimeError('rest after alignment was not verified')
            if not aligned:
                fail('alignment failed; forward phases skipped')
            else:
                if a.a_mode == 'normal_cm':                     # r3 targeted: NORMAL forward segment, no fault
                    pn = {'t0': r.clock}

                    def near_pillar():
                        c = clearance()
                        return c is not None and c < a.approach_guard_m
                    reason = drive(0.10, 0.0, 10.0, 'forward_normal',
                                   until=lambda: near_pillar() or a1_window_ready(r.clock, pn['t0']))
                    if not a1_window_ready(r.clock, pn['t0']):
                        fail('NORMAL forward window not reached (%s)' % reason)
                    rest(3.0, 'rest_after_forward')
                    if not rest_proof('after_forward'):
                        raise RuntimeError('rest after NORMAL forward segment was not verified')
                else:
                    # P3: odometry fault during forward motion (STOP)
                    pf = {'d0': gt_last(), 't0': r.clock}

                    def fwd_ok():
                        m, g1 = gt_motion(0.5), gt_last()
                        return (m is not None and m[0] >= a.move_min_speed and
                                math.hypot(g1[1] - pf['d0'][1], g1[2] - pf['d0'][2]) >= 0.05 and
                                a1_window_ready(r.clock, pf['t0']))          # r3: complete A1 window before the fault

                    def od_on():
                        if not fault_gate('odom', pf['d0'][0]):
                            raise RuntimeError('odometry fault gate failed')
                        identify('prefault_odom', True)
                        event('forward_verified', gt=gt_last(), motion=gt_motion(0.5))
                        pf['on'] = r.clock
                        set_gate('odom', 'drop')

                    def od_off():
                        pf['off'] = r.clock
                        clear_gate('odom')

                    def too_close():
                        c = clearance()
                        return c is not None and c < a.approach_guard_m
                    reason = drive(0.10, 0.0, 30.0, 'forward_odom_fault', hooks=[
                        (fwd_ok, od_on), (lambda: 'on' in pf and r.clock - pf['on'] >= a.odom_fault_s, od_off)],
                        until=lambda: too_close() or ('off' in pf and r.clock - pf['off'] >= a.recovery_window_s))
                    if 'on' not in pf:
                        fail('forward motion never verified; odometry fault not applied (%s)' % reason)
                    if os.path.exists(gate_file['odom']):
                        clear_gate('odom')
                    rest(3.0, 'rest_after_odom')
                    if not rest_proof('after_odom'):
                        raise RuntimeError('rest after odometry fault was not verified')
                # P4: Collision Monitor approach (all NORMAL)
                if decision_state() != 'NORMAL':
                    spin_until(lambda: decision_state() == 'NORMAL', 20.0)
                if decision_state() != 'NORMAL':
                    fail('decision not NORMAL before CM approach; skipped')
                else:
                    graph('pre_cm', True)
                    identify('pre_cm', True)
                    pc = {'t0': r.clock, 'min': None}

                    def cm_done():
                        c = clearance()
                        pc['min'] = c if pc['min'] is None else min(pc['min'], c)
                        m = gt_motion(1.0)
                        return c < a.cm_hard_guard_m or (r.clock - pc['t0'] > 3.0 and m is not None and m[0] < 0.005)
                    reason = drive(0.10, 0.0, a.cm_max_sim_s, 'cm_approach', until=cm_done)
                    event('cm_drive_end', reason=reason, min_clearance=pc['min'],
                          cm_state=getattr(p, 'cm_state', None))
                    rest(2.0, 'rest_after_cm')
        else:
            seq = list(a.kill_sequence) if a.kill_sequence else ([] if a.kill == 'none' else [a.kill])
            res['kill_sequence'] = seq
            n = len(seq)
            candidates = [tuple(a.goal), (start[0], start[1], start[2])]    # preregistered poses only (r2)
            goal_ended = False

            def select_leg(label):
                """r2: farthest preregistered pose from the FRESH measured rest pose, if the leg is long enough."""
                gl, m = gt_last(), gt_motion(0.5)
                fresh = gl is not None and r.clock is not None and -0.10 <= r.clock - gl[0] <= 0.5
                at_rest = m is not None and m[0] < 0.01 and abs(m[1]) < 0.02
                if fresh and at_rest:
                    leg, info = fl.choose_fault_leg((gl[1], gl[2]), candidates, a.min_leg_m)
                else:
                    leg, info = None, {'reason': 'no fresh rest pose', 'pose': gl, 'motion': m,
                                       'fresh_gt': fresh, 'at_rest': at_rest}
                event('leg_selected', label=label, goal=leg, **info)
                return leg, info

            for i in range(max(n, 1)):
                label = 'goal%d' % (i + 1)
                target = seq[i] if i < n else None
                sfx = '' if i == 0 else '_%d' % (i + 1)
                leg, leg_info = select_leg(label)
                if leg is None:
                    fail('%s: no eligible leg (%s); no goal sent, no signal' % (label, leg_info.get('reason')))
                    if target:
                        event('sequence_skipped', label=label, remaining=seq[i:], reason='no eligible leg')
                    break
                case = {'label': label, 'fault_label': '%s_fault' % label if target else None, 'target': target,
                        'goal': leg, 'leg': leg_info, 'sent': False}
                if target:
                    res['cases'].append(case)
                    cb = (lambda since, t=target, l=label, c=case: kill_target(t, l, c, since))
                else:
                    cb = None
                gp = res[label] = goal_phase(label, leg, on_verified=cb, target=target,
                                             observe_s=a.observe_s if target else 2.0)
                goal_ended = gp['result'] in (4, 5, 6)
                if not target or not case['sent']:
                    if target:
                        remaining = seq[i + 1:]
                        if remaining:
                            event('sequence_skipped', label=label, remaining=remaining,
                                  reason='no signal sent for %s' % target)
                    break
                last_case = i == n - 1
                graph('after_kill' + sfx, False)
                res['identity_after_kill' + sfx] = identify('after_kill' + sfx, False)
                reason = None
                if not case.get('isolated_exit'):
                    reason = 'target exit or other process ownership not proven'
                elif not goal_ended:
                    reason = 'goal termination not confirmed'
                elif not rest_proof(label):
                    reason = 'rest/zero not proven by fresh pose'
                elif last_case and not a.restart:
                    break
                elif not restart_target(target, label, sfx):
                    reason = 'restart not verified'
                if reason:
                    fail('%s: %s' % (label, reason))
                    if seq[i + 1:]:
                        event('sequence_skipped', label=label, remaining=seq[i + 1:], reason=reason)
                    break
                if last_case:                                            # confirmation goal, no fault
                    nl = 'goal%d' % (i + 2)
                    leg, leg_info = select_leg(nl)
                    if leg is None:
                        fail('%s: no eligible confirmation leg (%s)' % (nl, leg_info.get('reason')))
                    else:
                        res[nl] = goal_phase(nl, leg, observe_s=2.0)
                        goal_ended = res[nl]['result'] in (4, 5, 6)
            m_end = gt_motion(0.5)
            if seq and goal_ended and m_end and m_end[0] > 0.02:
                rest(1.5, 'post_goal_zero')
        graph('end', False)
        event('end')
    except Exception as e:  # noqa: BLE001 - recorded
        res['failures'].append('exception: %r' % e)
        try:
            event('exception', error=repr(e))
        except Exception:  # noqa: BLE001
            pass
    finally:
        for k in RELAYS:
            if os.path.exists(gate_file[k]):
                os.remove(gate_file[k])
        series = {'rec': rec, 'monitor_first': monitor_first}
        try:
            series['gt'] = []
            lt = None
            for g in list(r.gt):
                if lt is None or g[0] - lt >= 0.01:
                    series['gt'].append([round(x, 5) if isinstance(x, float) else x for x in g[:4]])
                    lt = g[0]
            series['clock_series'] = r.clock_series[::5]
            series['act'] = p.act_copy()
            series['cm_states'] = p.cm_state
            series['wd_status'] = p.wd_status
        except Exception as e:  # noqa: BLE001
            res['failures'].append('series capture: %r' % e)
        try:
            if p is not None:
                p.stop_injecting()
            if r is not None:
                r.destroy()
        except Exception as e:  # noqa: BLE001
            res['failures'].append('probe teardown: %r' % e)
        try:
            rclpy.try_shutdown()
        except Exception as e:  # noqa: BLE001
            res['failures'].append('rclpy shutdown: %r' % e)
        for k, f in count_file.items():
            try:
                res.setdefault('relay_counts', {})[k] = json.load(open(f))
            except (OSError, ValueError):
                pass
        t_td = time.monotonic()

        def safe_stop(key, s):
            try:
                res['stops'][key] = s.stop()
            except Exception as e:  # noqa: BLE001
                res['stops'][key] = 'stop error: %r' % e
                res['failures'].append('stop %s: %r' % (key, e))
        for k, s in relays.items():
            safe_stop('relay_' + k, s)
        for i, s in enumerate(owned):
            safe_stop('restart_%d' % i, s)
        safe_stop('sim', sim)
        res['sim_gz_stop'], res['sim_escalations'] = getattr(sim, 'gz_stop', None), getattr(sim, 'escalations', None)
        for k, f in count_file.items():
            try:
                res.setdefault('relay_counts_final', {})[k] = json.load(open(f))
            except (OSError, ValueError):
                pass
        time.sleep(0.5)
        res['leftover_gz_servers'] = leftover_sim_processes()
        res['new_world_files'] = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) -
                                        worlds_before)
        res['teardown_wall_s'] = round(time.monotonic() - t_td, 2)
        try:
            lines = [ln.rstrip()[:300] for ln in open(p_out('launch.log'), errors='replace')
                     if re.search(r'sensor_health_monitor|rar_safety_supervisor|rar_velocity_limiter|process has died|'
                                  r'exit code|Managed nodes are active|\[ERROR\]|\[FATAL\]|escalating', ln)]
            res['launch_log_evidence'] = lines[:600]
            res['launch_log_sha256_final'] = sha256_file(p_out('launch.log'))
        except OSError:
            pass
        rtfs = [x['rtf'] for x in res['resources'] if 'rtf' in x]
        res['rtf'] = {'samples': len(rtfs), 'min': min(rtfs) if rtfs else None, 'max': max(rtfs) if rtfs else None,
                      'mean': round(sum(rtfs) / len(rtfs), 3) if rtfs else None}
        try:
            res['derived_kill'] = derived_after_kill(res, rec, series.get('gt', []))
        except Exception as e:  # noqa: BLE001
            res['derived_kill'] = 'error: %r' % e
        try:
            res['derived_cases'] = derived_cases(res, rec, series.get('gt', []))
        except Exception as e:  # noqa: BLE001
            res['derived_cases'] = 'error: %r' % e
        res['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
        res['wall_total_s'] = round(time.monotonic() - mono0, 2)
        sp = p_out('series.json')
        with open(sp, 'w') as f:
            json.dump(series, f, default=str)
        res['series'] = {'path': sp, 'sha256': sha256_file(sp)}
        with open(p_out('result.json'), 'w') as f:
            json.dump(res, f, default=str, indent=1)
        evf.close()
        print('run %s: failures=%s stops=%s counts=%s' % (a.run_id, res['failures'], res['stops'],
                                                          {k: len(v) for k, v in rec.items()}))
    return 1 if res['failures'] else 0


def _derive(k, end, rec, gt):
    """Kill-relative reaction times from kill event `k`, optionally bounded by the window-end event `end`."""
    tw, ts = k['wall'], k['sim']
    tw_end = end['wall'] if end else None
    ts_end = end['sim'] if end and end.get('sim') is not None else None
    d = {'label': k.get('label'), 'target': k.get('target'), 'kill_wall': tw, 'kill_sim': ts}
    if end:
        d['analysis_label'] = '%s_analysis' % k.get('label')
        d['window_end_wall'], d['window_end_sim'] = tw_end, ts_end

    def first(rows, cond):
        for x in rows:
            if x[0] >= tw and (tw_end is None or x[0] <= tw_end) and cond(x):
                return {'wall_s_after_kill': round(x[0] - tw, 4), 'sim': x[1]}
        return None
    d['first_decision_not_normal'] = first(rec['decision'], lambda x: x[3]['state'] != 'NORMAL')
    zero = lambda x: abs(x[2]) < 1e-9 and abs(x[3]) < 1e-9     # noqa: E731
    d['first_zero_limited'] = first(rec['limited'], zero)
    d['first_zero_cmd_vel'] = first(rec['cmd_vel'], zero)
    j = 0
    for i, g in enumerate(gt):
        if g[0] < ts:
            continue
        if ts_end is not None and g[0] > ts_end:
            break
        while j < i and g[0] - gt[j][0] > 0.5:
            j += 1
        j = max(j - 1, 0)
        span = g[0] - gt[j][0]
        if span >= 0.4 and math.hypot(g[1] - gt[j][1], g[2] - gt[j][2]) / span < 0.01 and \
                abs(ang(g[3] - gt[j][3])) / span < 0.02:
            d['first_gt_rest_sim_s_after_kill'] = round(g[0] - ts, 4)
            break
    return d


def derived_after_kill(res, rec, gt):
    k = next((e for e in res['events'] if e['name'] == 'kill_sent'), None)
    if k is None:
        return None
    return _derive(k, None, rec, gt)


def derived_cases(res, rec, gt):
    out = []
    for k in (e for e in res['events'] if e['name'] == 'kill_sent'):
        end = next((e for e in res['events'] if e['name'] == '%s_fault_window_end' % k.get('label')), None)
        out.append(_derive(k, end, rec, gt))
    return out


if __name__ == '__main__':
    raise SystemExit(main())
