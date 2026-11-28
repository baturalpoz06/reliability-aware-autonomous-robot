"""Task 12B: shared benchmark runner for both arms (one Gazebo session per run). Simulation only.

  rar_benchmark plan --cells R0:M1 R1:M1 ... --reps 1                 # print the seeded run order (no ROS)
  rar_benchmark run --scenario R1 --mission M1 --arm baseline --rep 0 --out-root <dir> --domain-id 140
  rar_benchmark analyze <run dir> | verify <run dir>

A run: fresh nav2_benchmark.launch.py (real-stream relay in both arms) -> stream readiness, both lifecycle managers active,
(proposed) a NORMAL decision -> graph gate (benchmark_core.graph_checks; no motion on failure) -> one NavigateToPose goal
-> fault onset by the GT progress trigger -> gate files switched on the sim clock by the scenario schedule (identical code
for both arms) -> goal result, harness cancel (permanent faults: onset + 15 s; pre-fault failure: trigger timeout) or
goal timeout -> gates cleared -> 2 s observation -> bounded stop (SimSession) -> result.json, series.json,
analysis.json, MANIFEST.sha256. The run directory must not exist (evidence is never overwritten).
Reused: scenario_probe.Recorder (GT, clock, /scan /odom /imu), nav2_experiment.Nav2Probe (command chain, CM state,
watchdog status, guarded actuator, plan, TF), enforcement_validation process helpers, SimSession.
"""

import argparse
import json
import math
import os
import signal
import sys
import time

from rar_sim_bringup import benchmark_core as bc
from rar_sim_bringup import nav2_checks as nc

DIAG_KEYS = ('state', 'reasons', 'envelope_reason', 'enforcement', 'v_max_mps', 'w_max_radps',
             'recovery_hold_s', 'recovery_basis', 'recovery_policy')     # Task 13: adaptive hold evidence
GATE_FILE = {'lidar': 'gate_lidar', 'odom': 'gate_odom', 'isolated_imu': 'gate_isolated_imu'}
GRAPH_TOPICS = ('/scan', '/odom', '/tf', '/rar_raw/scan', '/rar_raw/odom', '/rar_raw/tf', '/cmd_vel', '/cmd_vel_smoothed',
                '/cmd_vel_limited', '/rar_fault/imu', '/cmd_vel_nav', '/rar_mission/status', '/rar_mission/goal')
MISSION_KEYS = ('state', 'reason', 'attempts', 'current_attempt', 'current_status', 'wait_reasons', 'decision_state',
                'active_goals', 'tf_ok', 'wall_s', 'last_transition', 'attempt_log', 'attribution', 'clock_mode', 'sim_s')
MISSION_RESULT = {'SUCCEEDED': 4, 'CANCELED': 5, 'ESTOPPED': 5, 'FAILED': 6}
MISSION_TERMINAL = ('SUCCEEDED', 'FAILED', 'CANCELED', 'ESTOPPED')


def set_gate(run_dir, group, mode):
    path = os.path.join(run_dir, GATE_FILE[group])
    if mode is None:
        if os.path.exists(path):
            os.remove(path)
        return
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(mode)
    os.replace(tmp, path)


class Extra:
    """Wall-stamped streams the scorer needs, decisions/limiter/monitor diagnostics and stream receptions."""

    def __init__(self, r):
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        self.r, n = r, r.node
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.twist = {k: [] for k in ('nav', 'smoothed', 'limited', 'cmd_vel')}
        for k, topic in (('nav', '/cmd_vel_nav'), ('smoothed', '/cmd_vel_smoothed'), ('limited', '/cmd_vel_limited'),
                         ('cmd_vel', '/cmd_vel')):
            n.create_subscription(Twist, topic, lambda m, k=k: self.twist[k].append(
                (time.monotonic(), r.clock, m.linear.x, m.angular.z)), q)
        self.diag = {'decision': [], 'limiter': [], 'monitor': []}
        for key, topic in (('decision', '/rar_supervisor/diagnostics'), ('limiter', '/rar_limiter/diagnostics'),
                           ('monitor', '/diagnostics')):
            n.create_subscription(DiagnosticArray, topic, self._diag(key), 100)
        self.rx = {'scan': [], 'odom': [], 'tf_odom_base': []}
        n.create_subscription(LaserScan, '/scan', lambda m: self.rx['scan'].append((r.clock, time.monotonic())),
                              qos_profile_sensor_data)
        n.create_subscription(Odometry, '/odom', lambda m: self.rx['odom'].append((r.clock, time.monotonic())),
                              qos_profile_sensor_data)
        n.create_subscription(TFMessage, '/tf', self._tf, QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE))
        # Task 13: mission-manager status (changes only) and the Nav2 goal lifecycle of every goal (all clients)
        from action_msgs.msg import GoalStatusArray
        from rclpy.qos import DurabilityPolicy
        self.mission = []
        self.goals = []
        self._goal_last = {}
        n.create_subscription(DiagnosticArray, '/rar_mission/status', self._mission, 50)
        n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self._goal_status,
                              QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                         durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _mission(self, arr):
        for s in arr.status:
            kv = {x.key: x.value for x in s.values}
            row = (time.monotonic(), self.r.clock, kv.get('state'), {k: kv.get(k) for k in MISSION_KEYS})
            key = tuple(row[3].get(k) for k in ('state', 'attempts', 'current_status', 'wait_reasons'))
            if self.mission and self.mission[-1][4] == key:
                continue
            self.mission.append(row + (key,))

    def _goal_status(self, msg):
        for s in msg.status_list:
            gid = bytes(s.goal_info.goal_id.uuid).hex()
            if self._goal_last.get(gid) != s.status:
                self._goal_last[gid] = s.status
                self.goals.append((time.monotonic(), self.r.clock, gid, int(s.status)))

    def mission_state(self):
        return self.mission[-1][2] if self.mission else None

    def mission_kv(self):
        return self.mission[-1][3] if self.mission else {}

    def _diag(self, key):
        def cb(arr):
            for s in arr.status:
                kv = {x.key: x.value for x in s.values}
                row = (time.monotonic(), self.r.clock, kv.get('state') or kv.get('envelope_reason'), s.name,
                       int.from_bytes(s.level, 'little') if isinstance(s.level, bytes) else int(s.level),
                       {k: kv.get(k) for k in DIAG_KEYS if k in kv})
                if key == 'monitor' and self.diag[key] and self.diag[key][-1][3:5] == row[3:5]:
                    continue                                # keep monitor state changes only
                self.diag[key].append(row)
        return cb

    def _tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
                self.rx['tf_odom_base'].append((self.r.clock, time.monotonic()))


def _graph(r, wait_s=5.0):
    """Publishers/subscribers per topic; retried (bounded) while discovery still reports unknown node names."""
    own, end = r.node.get_name(), time.monotonic() + wait_s
    while True:
        pubs = {t: sorted(i.node_name for i in r.node.get_publishers_info_by_topic(t) if i.node_name != own)
                for t in GRAPH_TOPICS}
        subs = {t: sorted(i.node_name for i in r.node.get_subscriptions_info_by_topic(t) if i.node_name != own)
                for t in GRAPH_TOPICS}
        unknown = any('_NODE_NAME_UNKNOWN_' in v for d in (pubs, subs) for v in d.values())
        if not unknown or time.monotonic() > end:
            return pubs, subs
        r.spin(0.2)


def _kill_supervisor(root):
    from rar_sim_bringup import enforcement_validation as ev
    pids = [p for p in ev.descendants(root) if ev.matches_node(p, 'rar_safety_supervisor', 'rar_safety_supervisor')]
    for p in pids:
        os.kill(p, signal.SIGKILL)
    return pids


def run(spec, out_root, domain_id, total_wall_s=420.0):
    import rclpy
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    from rar_sim_bringup import enforcement_validation as ev
    from rar_sim_bringup.nav2_experiment import Nav2Probe
    from rar_sim_bringup.provenance import source_identity
    from rar_sim_bringup.scenario_probe import Recorder, _versions, _wait_ready, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    bc.validate_scenarios()
    sc = bc.SCENARIOS[spec.scenario]
    ms = bc.mission_def(bc.MISSIONS[spec.mission])
    conflicts = bc.conflicting_processes({pid: ' '.join(ev.cmdline(pid)) for pid in ev.scan_procs()},
                                         own_pids=bc.ancestor_pids())
    if conflicts:                         # Task 12C.4: never start next to a still-running benchmark session
        raise RuntimeError('conflicting benchmark processes alive, run refused: %s' % conflicts[:5])
    run_dir = bc.make_run_dir(out_root, spec.run_id)
    isolated = sc['category'] == 'diagnostic'
    start, goal = ms['start'], ms['goal']
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'nav2_benchmark.launch.py', 'arm:=' + spec.arm, 'gate_dir:=' + run_dir,
           'x_pose:=%r' % start[0], 'y_pose:=%r' % start[1], 'yaw:=%r' % start[2],
           'isolated_imu:=%s' % ('true' if isolated else 'false')]
    env = sim_env(domain_id, 'rar_bench_%s_%d' % (spec.run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    res = {'spec': spec.as_dict(), 'scenario_def': sc, 'mission_def': ms, 'domain_id': domain_id, 'launch_cmd': cmd,
           'analysis_rules': 'v2',                     # Task 13: corrected tooling rules for every new run
           'started_epoch': time.time(), 'source': source_identity(), 'versions': _versions(),
           'preexisting_gz': leftover_sim_processes(), 'failures': [], 'events': [], 'graph_checks': {},
           'onset_sim': None, 'onset_wall': None, 'goal': {}, 'stops': {}, 'resources': []}
    evf = open(os.path.join(run_dir, 'events.jsonl'), 'w')
    r = p = x = None

    def event(name, **kw):
        e = dict(name=name, wall=time.monotonic(), sim=r.clock if r is not None else None, **kw)
        res['events'].append(e)
        evf.write(json.dumps(e, default=str) + '\n')
        evf.flush()
        return e

    def fail(msg):
        res['failures'].append(msg)
        event('failure', message=msg)

    sim = SimSession(cmd, env, os.path.join(run_dir, 'launch.log'))
    t_launch = time.monotonic()
    deadline = t_launch + total_wall_s
    last_sample = [0.0]

    def tick():
        now = time.monotonic()
        if now > deadline:
            raise RuntimeError('total wall deadline exceeded')
        if now - last_sample[0] >= 1.0:
            last_sample[0] = now
            u = ev.usage(sim.proc.pid)
            u.update(wall=now, sim=r.clock)
            res['resources'].append(u)
    try:
        sim.start()
        rclpy.init()
        r = Recorder()
        p = Nav2Probe(r)
        x = Extra(r)
        if _wait_ready(r, True, 90.0) is None:
            raise RuntimeError('sensor streams not ready within 90 s')
        event('streams_ready')
        while time.monotonic() < t_launch + 120.0:
            r.spin(0.5)
            tick()
            if open(os.path.join(run_dir, 'launch.log'), errors='replace').read().count('Managed nodes are active') >= 2:
                break
        else:
            raise RuntimeError('Nav2 lifecycle managers not active within 120 s')
        event('nav2_active')
        mission = spec.arm in bc.MISSION_ARMS
        if bc.enforced(spec.arm):
            t_n = time.monotonic()
            while not (x.diag['decision'] and x.diag['decision'][-1][2] == 'NORMAL'):
                if time.monotonic() - t_n > 30.0:
                    raise RuntimeError('no NORMAL supervisor decision within 30 s')
                r.spin(0.2)
                tick()
            event('decision_normal')
        if mission:                                     # Task 13: the mission manager must be up before the gate
            t_n = time.monotonic()
            while x.mission_state() != 'IDLE':
                if time.monotonic() - t_n > 30.0:
                    raise RuntimeError('mission manager IDLE status not seen within 30 s (got %r)' % x.mission_state())
                r.spin(0.2)
                tick()
            event('mission_manager_idle')
        r.spin_sim(1.0)
        pubs, subs = _graph(r)
        res['graph'] = {'pubs': pubs, 'subs': subs}
        res['graph_checks'] = bc.graph_checks(spec.arm, pubs, subs, isolated)
        if not all(res['graph_checks'].values()):
            raise RuntimeError('graph gate failed: %s' % [k for k, v in res['graph_checks'].items() if not v])
        event('graph_ok')
        G = res['goal']
        fb = []
        if mission:
            from geometry_msgs.msg import PoseStamped
            from std_msgs.msg import Empty
            gpub = r.node.create_publisher(PoseStamped, '/rar_mission/goal', 10)
            cpub = r.node.create_publisher(Empty, '/rar_mission/cancel', 10)
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = goal[0], goal[1]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
            t_s = time.monotonic()
            while x.mission_state() in (None, 'IDLE'):
                if time.monotonic() - t_s > 30.0:
                    raise RuntimeError('mission not started within 30 s')
                gpub.publish(ps)
                r.spin(0.5)
                tick()
            event('mission_started', state=x.mission_state())
            while x.mission_state() not in ('ACTIVE',) + MISSION_TERMINAL:
                if time.monotonic() - t_s > 60.0:
                    raise RuntimeError('first mission goal not accepted within 60 s (state %r, waiting %r)' % (
                        x.mission_state(), x.mission_kv().get('wait_reasons')))
                r.spin(0.05)
                tick()
            if x.mission_state() != 'ACTIVE':
                # Task 14: a goal accepted and ended within one 10 Hz status period is never seen as ACTIVE; the
                # mission still ran if at least one attempt was made (e.g. an immediate planner failure)
                if not (x.mission_state() in MISSION_TERMINAL and int(x.mission_kv().get('attempts') or 0) > 0):
                    raise RuntimeError('mission ended before the first goal was accepted: %r' % x.mission_kv())
                event('mission_terminal_before_active_seen', state=x.mission_state())
            G.update(accepted=True, accepted_sim=r.clock, accepted_wall=time.monotonic(), mission=True)
            event('goal_accepted')

            def done():
                if x.mission_state() in MISSION_TERMINAL and 'result_sim' not in G:
                    kv = x.mission_kv()
                    G['result_sim'], G['result_wall'] = r.clock, time.monotonic()
                    G['status'] = MISSION_RESULT.get(x.mission_state())
                    G['mission_state'], G['mission_reason'] = x.mission_state(), kv.get('reason')
                    G['attempts'] = int(kv.get('attempts') or 0)
                    event('goal_result', status=G['status'], mission_state=G['mission_state'],
                          reason=G['mission_reason'], attempts=G['attempts'])
                return 'result_sim' in G

            def send_cancel(reason):
                G['cancel_sim'], G['cancel_wall'] = r.clock, time.monotonic()
                event('goal_cancel_sent', reason=reason, via='rar_mission/cancel')
                cpub.publish(Empty())
        else:
            ac = ActionClient(r.node, NavigateToPose, 'navigate_to_pose')
            if not ac.wait_for_server(timeout_sec=20.0):
                raise RuntimeError('navigate_to_pose server not available')
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = 'map'
            g.pose.pose.position.x, g.pose.pose.position.y = goal[0], goal[1]
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
            send = ac.send_goal_async(g, feedback_callback=lambda m: fb.append(
                (r.clock, m.feedback.distance_remaining, m.feedback.number_of_recoveries)))
            rclpy.spin_until_future_complete(r.node, send, timeout_sec=20.0)
            handle = send.result() if send.done() else None
            if handle is None or not handle.accepted:
                raise RuntimeError('goal not accepted')
            G.update(accepted=True, accepted_sim=r.clock, accepted_wall=time.monotonic())
            event('goal_accepted')
            fut = handle.get_result_async()

            def on_result(f):                           # Task 12C.2: the result time is when it arrives
                G['result_sim'], G['result_wall'] = r.clock, time.monotonic()
                G['status'] = f.result().status
                event('goal_result', status=G['status'])
            fut.add_done_callback(on_result)

            def done():
                return fut.done()

            def send_cancel(reason):
                G['cancel_sim'], G['cancel_wall'] = r.clock, time.monotonic()
                event('goal_cancel_sent', reason=reason)
                cf = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(r.node, cf, timeout_sec=10.0)
        trig = bc.OnsetTrigger(r.clock)
        gate_now, killed, cancel_sent = None, False, False
        # Task 12C.2: the registered fault schedule is decoupled from the navigation result. An early Nav2 abort is
        # recorded as the mission outcome; the schedule and telemetry continue to its end (+ POST_SCHEDULE_S), within
        # the goal timeout and the total wall deadline. The goal is never re-sent by the harness (Task 13: in mission
        # arms only the mission manager sends goals, under its own bounded policy).
        while True:
            r.spin(0.02)
            tick()
            now = r.clock
            gt = r.gt_copy()
            if gt and res['onset_sim'] is None and sc['windows'] and not done():
                if trig.feed(gt[-1][0], gt[-1][1], gt[-1][2]) is not None:
                    res['onset_sim'], res['onset_wall'] = trig.onset, time.monotonic()
                    event('fault_onset', progress_m=trig.path)
            if res['onset_sim'] is not None:
                if sc['category'] == 'component':
                    if not killed:
                        killed = True
                        event('kill_sent', target='supervisor', pids=_kill_supervisor(sim.proc.pid))
                else:
                    mode = bc.sf.gate_at(sc['windows'], now - res['onset_sim'])
                    if mode != gate_now:
                        set_gate(run_dir, sc['group'], mode)
                        gate_now = mode
                        event('gate', group=sc['group'], mode=mode)
            act = bc.next_action(spec.scenario, now, G['accepted_sim'], res['onset_sim'], done(), trig.expired)
            if act == 'cancel' and not cancel_sent:
                cancel_sent = True
                send_cancel('schedule rule')
            elif act in ('end_timeout', 'end_prefault', 'end'):
                if act != 'end':
                    event({'end_timeout': 'goal_timeout', 'end_prefault': 'pre_fault_failure'}[act])
                break
        if not done():
            if not cancel_sent:
                send_cancel('run end')
            t_c = time.monotonic()
            while not done() and time.monotonic() - t_c < 10.0:
                r.spin(0.05)
                if not mission:
                    rclpy.spin_until_future_complete(r.node, fut, timeout_sec=0.05)
        if not done():
            G['result_sim'], G['result_wall'], G['status'] = r.clock, time.monotonic(), None
            event('goal_result', status=None)
        G['feedback'] = fb
        for grp in GATE_FILE:
            set_gate(run_dir, grp, None)
        event('gates_cleared')
        r.spin_sim(2.0)
    except Exception as e:  # noqa: BLE001 - every failure is recorded, then the session is stopped
        fail('%s: %s' % (type(e).__name__, e))
    finally:
        for grp in GATE_FILE:
            set_gate(run_dir, grp, None)
        series = {}
        if r is not None:
            series = {'gt': [g[:4] for g in r.gt_copy()], 'clock': r.clock_series, 'twist': x.twist if x else {},
                      'decision': x.diag['decision'] if x else [], 'limiter': x.diag['limiter'] if x else [],
                      'monitor': x.diag['monitor'] if x else [], 'rx': x.rx if x else {},
                      'act': p.act_copy() if p else [], 'wd_status': p.wd_status if p else [],
                      'cm_state': [(c[0], bc.sim_to_wall(r.clock_series, c[0]), c[1], c[2]) for c in p.cm_state]
                      if p else [], 'plans': p.plans if p else [], 'rosout': p.rosout if p else [],
                      'mission': [m[:4] for m in x.mission] if x else [], 'goals': x.goals if x else []}
        evf.close()
        finalize(run_dir, res, series, sim, r, rclpy.try_shutdown, t_launch)
    return run_dir, res


def _write_evidence(run_dir, res, series):
    """Atomic evidence write (result.json, series.json, relay counts folded in); returns the evidence status."""
    for path in ('stream_relay_counts.json', 'relay_imu_counts.json'):
        fp = os.path.join(run_dir, path)
        if os.path.exists(fp):
            try:
                res.setdefault('relay_counts', {})[path] = json.load(open(fp))
            except (OSError, ValueError) as e:              # a relay killed mid-write: keep the rest
                res.setdefault('relay_counts', {})[path] = {'error': str(e)}
    res['evidence_status'] = bc.classify_evidence(res, series)
    bc.dump_json(os.path.join(run_dir, 'series.json'), series)
    bc.dump_json(os.path.join(run_dir, 'result.json'), res)
    return res['evidence_status']


def _force_group_kill(sim):
    pgid = getattr(getattr(sim, 'proc', None), 'pid', None)
    if pgid is None:
        return 'no_process'
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        return 'already_gone'
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        try:
            sim.proc.poll()                  # reap the launch leader: a zombie keeps the group visible
        except Exception:  # noqa: BLE001
            pass
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            return 'killed'
        time.sleep(0.1)
    return 'still_alive'


def finalize(run_dir, res, series, sim, r, ros_shutdown, t_launch, limits=None, analyze=True):
    """Task 12C.4: evidence first, then bounded cleanup, then sealing. Never blocks longer than the sum of the
    limits (+ 5 s forced-kill wait). Order: (1) result.json + series.json written atomically, status 'pre_cleanup';
    (2) SimSession.stop, recorder destruction and ROS shutdown, each under bc.bounded_call; a timed-out session stop
    is followed by SIGKILL of the launch process group; (3) result.json rewritten with the cleanup record and stop
    outcome; (4) analysis.json (failure recorded, not fatal); (5) MANIFEST.sha256 over whatever exists."""
    lim = dict(bc.CLEANUP_LIMITS_S, **(limits or {}))
    res['cleanup'] = {'phase': 'pre_cleanup'}
    _write_evidence(run_dir, res, series)
    c = res['cleanup']
    st = bc.bounded_call(sim.stop, lim['sim_stop'])
    c['sim_stop'] = {k: v for k, v in st.items() if k != 'value'}
    res['stops']['sim'] = st['value'] if st['ok'] else ('timeout' if st['timed_out'] else 'error')
    if not st['ok']:
        c['forced_kill'] = _force_group_kill(sim)
    res['escalations'] = list(getattr(sim, 'escalations', []) or [])
    if r is not None:
        d = bc.bounded_call(r.destroy, lim['recorder_destroy'])
        c['recorder_destroy'] = {k: v for k, v in d.items() if k != 'value'}
    sd = bc.bounded_call(ros_shutdown, lim['ros_shutdown'])
    c['ros_shutdown'] = {k: v for k, v in sd.items() if k != 'value'}
    c['phase'] = 'done'
    c['ok'] = all(c[k]['ok'] for k in ('sim_stop', 'recorder_destroy', 'ros_shutdown') if k in c)
    if not c['ok']:
        res.setdefault('infrastructure_problems', []).append('cleanup: %s' % {
            k: ('timeout' if c[k]['timed_out'] else c[k]['error']) for k in ('sim_stop', 'recorder_destroy',
                                                                           'ros_shutdown') if k in c and not c[k]['ok']})
    res['ended_wall_s'] = time.monotonic() - t_launch
    _write_evidence(run_dir, res, series)
    if analyze:
        try:
            analyze_dir(run_dir)
        except Exception as e:  # noqa: BLE001 - sealing must still happen
            res['analysis_error'] = '%s: %s' % (type(e).__name__, e)
            _write_evidence(run_dir, res, series)
    bc.write_manifest(run_dir)
    return res


def analyze_dir(run_dir, out_name='analysis.json', rules=None):
    """Writes <run_dir>/<out_name> unless out_name is None (re-analysis prints only; the manifest stays valid)."""
    from ament_index_python.packages import get_package_share_directory
    res = json.load(open(os.path.join(run_dir, 'result.json')))
    series = json.load(open(os.path.join(run_dir, 'series.json')))
    try:
        omap = nc.OccupancyMap(os.path.join(get_package_share_directory('rar_sim_bringup'), 'maps',
                                            'tb3_sandbox.yaml'))
        occ = omap.occupied_points()
    except Exception:  # noqa: BLE001 - map clearance then unavailable, pillar clearance remains
        occ = None
    if rules is None:                    # Task 13: new runs carry analysis_rules='v2'; sealed V1 runs have none
        rules = res.get('analysis_rules', 'v1')
    a = bc.analyze(res, series, occ, rules=rules)
    if out_name is not None:
        bc.dump_json(os.path.join(run_dir, out_name), a)
    return a


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    pl = sub.add_parser('plan')
    pl.add_argument('--cells', nargs='+', required=True, help='SCENARIO:MISSION')
    pl.add_argument('--reps', type=int, default=1)
    ru = sub.add_parser('run')
    ru.add_argument('--scenario', required=True, choices=sorted(bc.SCENARIOS))
    ru.add_argument('--mission', required=True, choices=sorted(bc.MISSIONS))
    ru.add_argument('--arm', required=True, choices=bc.ALL_ARMS)
    ru.add_argument('--rep', type=int, required=True)
    ru.add_argument('--out-root', required=True)
    ru.add_argument('--domain-id', type=int, required=True)
    for name in ('analyze', 'verify'):
        sub.add_parser(name).add_argument('run_dir')
    a = ap.parse_args(argv)
    if a.cmd == 'plan':
        print(json.dumps(bc.build_plan([tuple(c.split(':')) for c in a.cells], a.reps), indent=1))
    elif a.cmd == 'run':
        if not 1 <= a.domain_id <= 232:
            sys.exit('domain id out of range')
        d, res = run(bc.RunSpec(a.scenario, a.mission, a.arm, a.rep), a.out_root, a.domain_id)
        print('%s evidence=%s failures=%s stop=%s cleanup_ok=%s' % (d, res.get('evidence_status'), res['failures'],
                                                                   res['stops'], res['cleanup'].get('ok')), flush=True)
        rc = 0 if res.get('evidence_status') == 'complete' and res['cleanup'].get('ok') else 1
        if not res['cleanup'].get('ok'):
            os._exit(rc)                  # abandoned cleanup threads or atexit hooks must not block the exit
        return rc
    elif a.cmd == 'analyze':
        print(json.dumps(analyze_dir(a.run_dir, None), indent=1, default=str))
    else:
        ok, probs = bc.verify_manifest(a.run_dir)
        print('OK' if ok else '\n'.join(probs))
        return 0 if ok else 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
