"""Task 4 experiments: repeated clean startups and motion validation at several spawn yaws.

Every run is one fresh simulation launched in its own process group, probed by one rclpy node, and stopped
with SIGINT. Runs execute in separate Python processes so ROS contexts and environments never leak.

  ros2 run rar_sim_bringup rar_baseline_experiments repeat --n 6
  ros2 run rar_sim_bringup rar_baseline_experiments yaw --yaws 0,1.5708,3.0,-1.5708
  ros2 run rar_sim_bringup rar_baseline_experiments one --kind startup|motion --yaw 0.0 --domain-id 120 \
        --out results/task4 --raw-out results/raw/task4 --run-id NAME
"""

import argparse
import datetime
import glob
import json
import math
import os
import re
import signal
import statistics as st
import subprocess
import sys
import tempfile
import time

from rar_sim_bringup import criteria
from rar_sim_bringup.motion_stats import (PILLARS, ROBOT_RADIUS, align_odom_to_world, angle_diff, max_path_error,
                                          classify_imu_convention, hold, mean_std, min_clearance, received_order_clock,
                                          settle_time, steady_rate, unicycle_path, unwrap, window, yaw_from_quaternion)

ANSI = re.compile(r'\x1b\[[0-9;]*m')
ERROR_PATTERN = re.compile(r'\[Err\]|\[ERROR\]|\bERROR\b|Segmentation|process has died|fatal|Traceback', re.I)
BENIGN = ('Ogre material scripts', 'gz_frame_id')


def _tf_yaw(transform):
    q = transform.transform.rotation
    return yaw_from_quaternion(q.x, q.y, q.z, q.w)


# ---------------------------------------------------------------------------------------------------
# Probes (run against an already running simulation)
# ---------------------------------------------------------------------------------------------------

def _stream_stats(stamps, rx_clock, rx_wall, ref_clock=None):
    """lag_*: clock value the probe had last processed minus the stamp (Week 1 metric; depends on the probe's executor
    scheduling). rx_lag_*: Task 8.2, the /clock value current at the message's DDS reception (received order) minus
    the stamp (results/task8_2/timing)."""
    n = len(stamps)
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    lag = [c - s for s, c in zip(stamps, rx_clock)]
    out = {'n': n, 'sim_rate': (n - 1) / (stamps[-1] - stamps[0]), 'wall_rate': (n - 1) / (rx_wall[-1] - rx_wall[0]),
           'max_gap': max(gaps), 'min_gap': min(gaps), 'non_increasing': sum(1 for g in gaps if g <= 0.0),
           'lag_min': min(lag), 'lag_max': max(lag), 'lag_mean': sum(lag) / n}
    if ref_clock is not None:
        rl = [c - s for s, c in zip(stamps, ref_clock) if c is not None]
        out.update({'rx_lag_n': len(rl), 'rx_lag_min': min(rl) if rl else None, 'rx_lag_max': max(rl) if rl else None})
    return out


def observe_startup(r, seconds=10.0):
    """Rates, gaps, lags, RTF and stationary IMU statistics over a window; then a short rotation."""
    r.spin_sim(1.0)
    n_clock, n_scan, n_odom, n_imu = len(r.clock_series), len(r.scan_series), len(r.odom), len(r.imu)
    w0, s0 = time.monotonic(), r.clock
    r.spin_sim(seconds)
    w1, s1 = time.monotonic(), r.clock
    cs, ss, os_, is_ = r.clock_series[n_clock:], r.scan_series[n_scan:], r.odom[n_odom:], r.imu[n_imu:]
    crx = list(r.clock_rx)
    streams = {
        'clock': _stream_stats([c[1] for c in cs], [c[1] for c in cs], [c[0] for c in cs]),
        'scan': _stream_stats([s[0] for s in ss], [s[1] for s in ss], [s[2] for s in ss],
                              received_order_clock([s[3] for s in ss], crx)),
        'odom': _stream_stats([o[0] for o in os_], [o[6] for o in os_], [o[7] for o in os_],
                              received_order_clock([o[8] for o in os_], crx)),
        'imu': _stream_stats([i[0] for i in is_], [i[8] for i in is_], [i[9] for i in is_],
                             received_order_clock([i[10] for i in is_], crx)),
    }
    acc = [mean_std([i[k] for i in is_])[0] for k in (4, 5, 6)]
    stationary = {'acc_mean': acc, 'acc_norm': math.sqrt(sum(a * a for a in acc)),
                  'gyro_mean': [mean_std([i[k] for i in is_])[0] for k in (1, 2, 3)]}
    static = None
    from rar_sim_bringup.scenario_probe import _static_checks
    static = _static_checks(r)
    # short rotation: IMU vs ground truth vs command
    t0, t1 = r.drive_sim(0.0, criteria.CMD_WZ, 3.0)
    r.send_zero_once()
    r.spin_sim(1.5)
    a, b = t0 + 1.0, t1
    ib, ob, gb = window(r.imu, a, b), window(r.odom, a, b), window(r.gt_copy(), a, b)
    rotation = {'imu_wz': mean_std([i[3] for i in ib])[0], 'odom_wz': mean_std([o[5] for o in ob])[0],
                'gt_wz': steady_rate([(g[0], g[1], g[2], g[3]) for g in gb], a, b)[1]}
    return {'rtf': (s1 - s0) / (w1 - w0), 'sim_window_s': s1 - s0, 'wall_window_s': w1 - w0, 'streams': streams,
            'stationary': stationary, 'static': static, 'rotation': rotation}


def baseline_dump(r):
    """Covariances, scan timing fields and ground-truth link layout, for the geometry/covariance assessment."""
    od0, od1, im0, im1, sc = r.first.get('odom'), r.last.get('odom'), r.first.get('imu'), r.last.get('imu'), r.scan
    return {
        'odom_first': {'pose_cov': list(od0.pose.covariance), 'twist_cov': list(od0.twist.covariance)} if od0 else None,
        'odom_last': {'pose_cov': list(od1.pose.covariance), 'twist_cov': list(od1.twist.covariance)} if od1 else None,
        'imu_first': {k: list(getattr(im0, k)) for k in ('orientation_covariance', 'angular_velocity_covariance',
                                                         'linear_acceleration_covariance')} if im0 else None,
        'imu_last': {k: list(getattr(im1, k)) for k in ('orientation_covariance', 'angular_velocity_covariance',
                                                        'linear_acceleration_covariance')} if im1 else None,
        'scan': {k: getattr(sc, k) for k in ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
                                             'scan_time', 'range_min', 'range_max')} if sc else None,
        'scan_n': len(sc.ranges) if sc else 0,
        'gt_entries': r.gt_first_entries,
    }


def _nearest(series, t, idx=0):
    return min(series, key=lambda s: abs(s[idx] - t))


def _cum(series, t_ref, t, yaw_idx):
    """Unwrapped yaw change from the sample held at t_ref to the sample held at t (time at index 0)."""
    s = [p for p in series if p[0] <= t]
    k0 = max(i for i, p in enumerate(s) if p[0] <= t_ref) if any(p[0] <= t_ref for p in s) else 0
    u = unwrap([p[yaw_idx] for p in s[k0:]])
    return u[-1] - u[0]


def motion_suite(r, spawn_yaw, do_helper):
    import rclpy.time
    r.spin_sim(2.0)  # let the spawn settle, robot stationary
    t_init = r.clock
    gt0, od0, im0 = r.gt_copy()[-1], r.odom[-1], r.imu[-1]
    sc = r.scan
    fwd = [x for i, x in enumerate(sc.ranges) if (i <= 30 or i >= len(sc.ranges) - 30) and math.isfinite(x)]
    conv = classify_imu_convention(im0[7], gt0[3], od0[3])
    init = {'gt_xy': [gt0[1], gt0[2]], 'gt_yaw': gt0[3], 'gt_yaw_err': angle_diff(gt0[3], spawn_yaw),
            'odom_xy': [od0[1], od0[2]], 'odom_yaw': od0[3], 'imu_yaw': im0[7], 'imu_convention': conv,
            'imu_minus_gt_yaw': angle_diff(im0[7], gt0[3]), 'forward_scan_min_m': min(fwd) if fwd else None}
    segs = [(v, w, d) for _, v, w, d in criteria.MOTION_SEGMENTS]
    plan = unicycle_path(gt0[1], gt0[2], gt0[3], segs)  # includes the in-place turn (no extra clearance)
    plan_info = {'clearance': min_clearance(plan, PILLARS, ROBOT_RADIUS), 'ideal_length': sum(
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(plan, plan[1:]))}
    phases, raw_marks = {}, {}
    helper = None
    for name, v, w, dur in criteria.MOTION_SEGMENTS:
        if name == 'rotate':
            helper = helper_checks(r) if do_helper else None  # before the turn: heading is still ~spawn yaw
        t0, t1 = r.drive_sim(v, w, dur)
        t_stop = r.send_zero_once()  # one zero command, then silence: DiffDrive holds the last command
        _, t_end = r.spin_sim(criteria.SETTLE_OBSERVE_S)
        raw_marks[name] = (t0, t1, t_stop, t_end)
    gt, odom, imu = r.gt_copy(), list(r.odom), list(r.imu)
    gt4 = [(g[0], g[1], g[2], g[3]) for g in gt]
    odom_by_time = [(o[0], o[1], o[2], o[3]) for o in odom]
    ts = criteria.TOL4['steady_start_s']
    for name, v, w, dur in criteria.MOTION_SEGMENTS:
        t0, t1, t_stop, t_end = raw_marks[name]
        gv, gw = steady_rate(gt4, t0 + ts, t1)
        ib = window(imu, t0 + ts, t1)
        ob = window(odom, t0 + ts, t1)
        g_a, g_b = hold(gt4, t0), hold(gt4, t_end)
        o_a, o_b = hold(odom_by_time, t0), hold(odom_by_time, t_end)
        r_a, r_b = hold(gt4, t_end - 1.0), hold(gt4, t_end)
        phases[name] = {
            'cmd': [v, w], 'times': [t0, t1, t_stop, t_end], 'gt_v': gv, 'gt_w': gw,
            'imu_wz': mean_std([i[3] for i in ib])[0], 'imu_wz_std': mean_std([i[3] for i in ib])[1],
            'odom_v': mean_std([o[4] for o in ob])[0], 'odom_w': mean_std([o[5] for o in ob])[0],
            'gt_disp': math.hypot(g_b[1] - g_a[1], g_b[2] - g_a[2]),
            'gt_dir_err': angle_diff(math.atan2(g_b[2] - g_a[2], g_b[1] - g_a[1]), g_a[3]) if name == 'straight' else None,
            'odom_dir': math.atan2(o_b[2] - o_a[2], o_b[1] - o_a[1]) if name == 'straight' else None,
            'gt_cum_dyaw_phase': _cum(gt4, t0, t_end, 3), 'gt_cum_yaw': _cum(gt4, t_init, t_end, 3),
            'imu_cum_yaw': _cum(imu, t_init, t_end, 7),
            'settle_s': settle_time([g for g in gt4 if g[0] <= t_end], t_stop, criteria.TOL4['settle_v'], criteria.TOL4['settle_w'],
                                    timeout_s=criteria.TOL4['settle_s_max'], t_end=t_end),
            'rest_drift_m': math.hypot(r_b[1] - r_a[1], r_b[2] - r_a[2]),
            'rest_drift_rad': abs(angle_diff(r_b[3], r_a[3])),
            'odom_v_end': hold(odom, t_end)[4], 'odom_w_end': hold(odom, t_end)[5],
        }
    # odom aligned with the spawn pose vs ground truth, over the whole suite
    sel = [o for o in odom if t_init <= o[0] <= raw_marks['rotate'][3]]
    aligned = align_odom_to_world([(o[1] - od0[1], o[2] - od0[2]) for o in sel], od0[3], (gt0[1], gt0[2]), gt0[3])
    g_t = [g[0] for g in gt if g[0] >= t_init]
    g_p = [(g[1], g[2]) for g in gt if g[0] >= t_init]
    path_err = max_path_error(aligned, g_t, g_p, [o[0] for o in sel])
    # TF vs odometry yaw (robot is stopped)
    tfr = r.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
    tf_yaw_err = angle_diff(_tf_yaw(tfr), r.odom[-1][3])
    # angle wrapping
    g_all = [g for g in gt if g[0] >= t_init]
    i_all = [i for i in imu if i[0] >= t_init]
    wrap = {'gt_total': unwrap([g[3] for g in g_all])[-1] - g_all[0][3], 'imu_total': unwrap([i[7] for i in i_all])[-1] - i_all[0][7],
            'gt_wraps': sum(1 for a, b in zip(g_all, g_all[1:]) if abs(b[3] - a[3]) > math.pi),
            'imu_wraps': sum(1 for a, b in zip(i_all, i_all[1:]) if abs(b[7] - a[7]) > math.pi)}
    # release the command publisher; nothing may publish or move afterwards
    r.release_cmd()
    t_rel = r.clock
    r.spin_sim(1.5)
    pubs_after = len(r.node.get_publishers_info_by_topic('/cmd_vel'))
    gt_now = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy()]
    p_a, p_b = hold(gt_now, t_rel + 0.5), hold(gt_now, r.clock)
    release = {'publishers_after': pubs_after, 'drift_m': math.hypot(p_b[1] - p_a[1], p_b[2] - p_a[2])}
    return {'spawn_yaw': spawn_yaw, 'init': init, 'plan': plan_info, 'phases': phases, 'odom_path_err': path_err,
            'tf_yaw_err': tf_yaw_err, 'wrap': wrap, 'release': release, 'helper': helper}


def _run_helper(r, args, interrupt_after_sim_s=None):
    """Run rar_move as a subprocess while recording; optionally SIGINT it after some simulated time."""
    proc = subprocess.Popen(['ros2', 'run', 'rar_sim_bringup', 'rar_move'] + args, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, start_new_session=True)
    t_start, interrupted = None, False
    deadline = time.monotonic() + 40.0
    while proc.poll() is None and time.monotonic() < deadline:
        r.spin(0.02)
        if interrupt_after_sim_s is not None and not interrupted:
            moving = [o for o in r.odom[-20:] if abs(o[4]) > 0.02]
            if moving and t_start is None:
                t_start = r.clock
            if t_start is not None and r.clock >= t_start + interrupt_after_sim_s:
                os.killpg(proc.pid, signal.SIGINT)
                interrupted = True
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGKILL)
    out = proc.communicate()[0]
    return proc.returncode, out


def helper_checks(r):
    """rar_move: bounded forward, SIGINT-safe stop, and rejection of out-of-range input."""
    rej = subprocess.run(['ros2', 'run', 'rar_sim_bringup', 'rar_move', '--linear', '0.5', '--duration', '1'],
                         capture_output=True, text=True, timeout=30)
    last = r.gt_copy()[-1]
    cand = []
    for sign in (1.0, -1.0):
        p = unicycle_path(last[1], last[2], last[3], [(sign * 0.1, 0.0, 3.0)])
        cand.append((min_clearance(p, PILLARS, ROBOT_RADIUS), sign))
    clear, sign = max(cand)
    if clear < criteria.TOL4['plan_clearance_min']:
        return {'skipped': True, 'reason': 'no pillar-free straight path from the current pose (%.3f m)' % clear,
                'reject_exit': rej.returncode, 'reject_msg': rej.stderr.strip()[-120:]}
    r.release_cmd()
    r.spin_sim(0.5)
    t_a = r.clock
    g_a = r.gt_copy()[-1]
    fwd_exit, fwd_out = _run_helper(r, ['--linear', str(sign * 0.1), '--duration', '1.0'])
    r.spin_sim(1.5)
    g_b = r.gt_copy()[-1]
    gt4 = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy()]
    fwd_settled = settle_time(gt4, r.clock - 1.5, criteria.TOL4['settle_v'], criteria.TOL4['settle_w'],
                              timeout_s=1.5, t_end=r.clock) is not None
    g_c = r.gt_copy()[-1]
    int_exit, int_out = _run_helper(r, ['--linear', str(sign * 0.1), '--duration', '3.0'], interrupt_after_sim_s=0.8)
    r.spin_sim(1.5)
    gt4 = [(g[0], g[1], g[2], g[3]) for g in r.gt_copy()]
    int_settled = settle_time(gt4, r.clock - 1.5, criteria.TOL4['settle_v'], criteria.TOL4['settle_w'],
                              timeout_s=1.5, t_end=r.clock) is not None
    g_d = r.gt_copy()[-1]
    return {'skipped': False, 'sign': sign, 'fwd_exit': fwd_exit, 'fwd_out': fwd_out.strip()[-120:],
            'fwd_disp': math.hypot(g_b[1] - g_a[1], g_b[2] - g_a[2]), 'fwd_settled': fwd_settled,
            'int_exit': int_exit, 'int_out': int_out.strip()[-160:],
            'int_disp': math.hypot(g_d[1] - g_c[1], g_d[2] - g_c[2]), 'int_settled': int_settled,
            'reject_exit': rej.returncode, 'reject_msg': rej.stderr.strip()[-120:], 'sim_t0': t_a}


# ---------------------------------------------------------------------------------------------------
# One complete run (launch, probe, shutdown, log scan)
# ---------------------------------------------------------------------------------------------------

def _ready(r, need_gt, timeout_s=90.0):
    from rar_sim_bringup.scenario_probe import _wait_ready
    return _wait_ready(r, need_gt, timeout_s)


def _versions():
    from rar_sim_bringup.scenario_probe import _versions as v
    return v()


def run_one(kind, yaw, domain_id, out_dir, raw_dir, run_id, helper, variant='fixed'):
    from rar_sim_bringup.scenario_probe import Recorder, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(raw_dir, exist_ok=True)
    env = sim_env(domain_id, 'rar_%s_%d' % (run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py', 'ground_truth:=true',
           'x_pose:=%s' % criteria.SPAWN_XY[0], 'y_pose:=%s' % criteria.SPAWN_XY[1], 'yaw:=%s' % yaw]
    if variant == 'original':  # negative control: the unpatched upstream model with the detached IMU
        from rar_sim_bringup.scenario_probe import ORIGINAL_SDF
        cmd.append('robot_sdf:=' + ORIGINAL_SDF)
    log = os.path.join(raw_dir, 'launch_%s.log' % run_id)
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    sim = SimSession(cmd, env, log)
    try:
        loadavg = open('/proc/loadavg').read().strip()
    except OSError:
        loadavg = None
    result = {'run_id': run_id, 'kind': kind, 'variant': variant, 'spawn_yaw': yaw, 'loadavg_at_start': loadavg,
              'package_versions': _versions(), 'spawn_xy': criteria.SPAWN_XY,
              'domain_id': domain_id, 'launch_cmd': cmd, 'started': datetime.datetime.now().isoformat(),
              'tolerances': {k: v for k, v in criteria.TOL4.items()}}
    metrics, error, dump = None, None, None
    t_launch = time.monotonic()
    pid = sim.start()
    result['launch_pid'] = pid
    try:
        import rclpy
        rclpy.init()
        r = Recorder()
        try:
            ready = _ready(r, True)
            if ready is None:
                raise RuntimeError('streams not ready within 90 s')
            result['ready_after_s'] = time.monotonic() - t_launch
            if kind == 'startup':
                metrics = observe_startup(r)
            else:
                metrics = motion_suite(r, yaw, helper)
            dump = baseline_dump(r)
        finally:
            r.release_cmd()
            r.destroy()
            rclpy.shutdown()
    except Exception as e:  # noqa: BLE001 - recorded
        error = repr(e)
    stop_result = sim.stop()
    time.sleep(0.5)
    left = leftover_sim_processes()
    with open(log, errors='replace') as f:
        lines = [ANSI.sub('', ln) for ln in f]
    errs = [ln.strip() for ln in lines if ERROR_PATTERN.search(ln) and not any(b in ln for b in BENIGN)]
    result.update({
        'error': error, 'stop_result': stop_result,
        'shutdown': {'stop_result': stop_result, 'group_alive': sim.group_alive(), 'leftover_processes': len(left),
                     'gz_stop': sim.gz_stop, 'launch_escalations': sim.escalations,
                     'stray_world_files': sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
                                                  - worlds_before)},
        'log_errors': {'count': len(errs), 'first': errs[:5]}, 'launch_log': log, 'baseline_dump': dump})
    if metrics:
        metrics['ready_after_s'] = result.get('ready_after_s')
        metrics['shutdown'] = result['shutdown']
        metrics['log_errors'] = result['log_errors']
        result['metrics'] = metrics
        try:
            result['checks'] = criteria.evaluate_startup(metrics) if kind == 'startup' else criteria.evaluate_motion(metrics)
        except Exception as e:  # noqa: BLE001
            result['error'] = (error or '') + ' evaluate: %r' % e
    path = os.path.join(out_dir, '%s.json' % run_id)
    with open(path, 'w') as f:
        json.dump(result, f, indent=2, default=str)
    return path, result


def _summarise(result):
    checks = result.get('checks') or []
    failed = [c['name'] for c in checks if not c['pass'] and not c.get('info')]
    return failed, bool(checks) and not failed and not result.get('error')


# ---------------------------------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------------------------------

def _spawn_one(args_list, timeout_s):
    return subprocess.run([sys.executable, '-m', 'rar_sim_bringup.baseline_experiments', 'one'] + args_list,
                          timeout=timeout_s, capture_output=True, text=True)


def _dist(vals):
    vals = [v for v in vals if v is not None]
    return {'n': len(vals), 'min': min(vals), 'median': st.median(vals), 'max': max(vals)} if vals else None


def cmd_repeat(a):
    stamp = datetime.datetime.now().strftime('%Y%m%dT%H%M%S')
    results = []
    for i in range(a.n):
        run_id = 'startup_%s_%02d' % (stamp, i + 1)
        cp = _spawn_one(['--kind', 'startup', '--yaw', '0.0', '--domain-id', str(a.domain_base + i), '--out', a.out,
                         '--raw-out', a.raw_out, '--run-id', run_id], timeout_s=240)
        path = os.path.join(a.out, run_id + '.json')
        if os.path.exists(path):
            res = json.load(open(path))
        else:
            res = {'run_id': run_id, 'error': 'runner failed rc=%s: %s' % (cp.returncode, cp.stderr[-300:])}
        results.append(res)
        failed, ok = _summarise(res)
        print('%s ok=%s failed=%s error=%s' % (run_id, ok, failed, res.get('error')), flush=True)
    good = [r for r in results if r.get('metrics')]
    summary = {'stamp': stamp, 'n_runs': a.n, 'n_started': len(good), 'n_all_checks_pass': sum(
        1 for r in results if _summarise(r)[1]), 'run_ids': [r['run_id'] for r in results],
        'failures': {r['run_id']: _summarise(r)[0] or r.get('error') for r in results if not _summarise(r)[1]}}
    if good:
        summary['ready_after_s'] = _dist([r['metrics']['ready_after_s'] for r in good])
        summary['rtf'] = _dist([r['metrics']['rtf'] for r in good])
        for k in ('clock', 'scan', 'odom', 'imu'):
            summary['%s_sim_rate_hz' % k] = _dist([r['metrics']['streams'][k]['sim_rate'] for r in good])
            summary['%s_max_gap_s' % k] = _dist([r['metrics']['streams'][k]['max_gap'] for r in good])
            summary['%s_lag_max_s' % k] = _dist([r['metrics']['streams'][k]['lag_max'] for r in good])
            summary['%s_non_increasing' % k] = sum(r['metrics']['streams'][k]['non_increasing'] for r in good)
        summary['acc_norm'] = _dist([r['metrics']['stationary']['acc_norm'] for r in good])
        summary['rotation_imu_wz'] = _dist([r['metrics']['rotation']['imu_wz'] for r in good])
        summary['rotation_gt_wz'] = _dist([r['metrics']['rotation']['gt_wz'] for r in good])
        summary['rotation_odom_wz'] = _dist([r['metrics']['rotation']['odom_wz'] for r in good])
        summary['log_error_lines'] = sum(r['metrics']['log_errors']['count'] for r in good)
        summary['shutdown'] = [r['metrics']['shutdown']['stop_result'] for r in good]
    path = os.path.join(a.out, 'repeatability_%s.json' % stamp)
    json.dump(summary, open(path, 'w'), indent=2)
    print(json.dumps(summary, indent=2))
    return 0 if summary['n_all_checks_pass'] == a.n else 1


def cmd_yaw(a):
    stamp = datetime.datetime.now().strftime('%Y%m%dT%H%M%S')
    yaws = [float(y) for y in a.yaws.split(',')]
    rc = 0
    for i, yaw in enumerate(yaws):
        run_id = 'motion_%s_yaw%+.4f' % (stamp, yaw)
        extra = ['--helper'] if i == 0 else []
        cp = _spawn_one(['--kind', 'motion', '--yaw', str(yaw), '--domain-id', str(a.domain_base + i), '--out', a.out,
                         '--raw-out', a.raw_out, '--run-id', run_id] + extra, timeout_s=300)
        path = os.path.join(a.out, run_id + '.json')
        res = json.load(open(path)) if os.path.exists(path) else {'run_id': run_id, 'error': cp.stderr[-300:]}
        failed, ok = _summarise(res)
        print('%s ok=%s failed=%s error=%s' % (run_id, ok, failed, res.get('error')), flush=True)
        rc |= 0 if ok else 1
    return rc


def cmd_one(a):
    path, res = run_one(a.kind, a.yaw, a.domain_id, a.out, a.raw_out, a.run_id, a.helper, a.variant)
    failed, ok = _summarise(res)
    print('%s ok=%s failed=%s error=%s -> %s' % (a.run_id, ok, failed, res.get('error'), path))
    return 0 if ok else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('repeat', 'yaw', 'one'):
        p = sub.add_parser(name)
        p.add_argument('--out', default='results/task4')
        p.add_argument('--raw-out', default='results/raw/task4')
        if name == 'repeat':
            p.add_argument('--n', type=int, default=6)
            p.add_argument('--domain-base', type=int, default=120)
        if name == 'yaw':
            p.add_argument('--yaws', default='0.0,1.5708,3.0,-1.5708')
            p.add_argument('--domain-base', type=int, default=140)
        if name == 'one':
            p.add_argument('--kind', choices=['startup', 'motion'], required=True)
            p.add_argument('--yaw', type=float, default=0.0)
            p.add_argument('--domain-id', type=int, required=True)
            p.add_argument('--run-id', required=True)
            p.add_argument('--helper', action='store_true')
            p.add_argument('--variant', choices=['fixed', 'original'], default='fixed')
    a = ap.parse_args(argv)
    bases = [getattr(a, k) for k in ('domain_id', 'domain_base') if hasattr(a, k)]
    span = {'repeat': getattr(a, 'n', 1), 'yaw': 4, 'one': 1}[a.cmd]
    if any(not 0 <= b <= 232 - span for b in bases):
        ap.error('ROS domain IDs must be within 0-232 (RTPS port limit); got %s with %d run(s)' % (bases, span))
    return {'repeat': cmd_repeat, 'yaw': cmd_yaw, 'one': cmd_one}[a.cmd](a)


if __name__ == '__main__':
    raise SystemExit(main())
