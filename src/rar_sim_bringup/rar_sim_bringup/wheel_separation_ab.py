"""Task 5: controlled A/B comparison of the DiffDrive `wheel_separation` (0.287 m vs 0.288 m).

Criteria are pre-registered in results/task5/PREREGISTRATION.md and mirrored in `AB` below. The pure functions
(phase reduction, evaluation) have no ROS dependency; `run_one` drives one fresh simulation.

  ros2 run rar_sim_bringup rar_wheelsep_ab run --n 4          # interleaved A,B,A,B,... one launch each
  ros2 run rar_sim_bringup rar_wheelsep_ab evaluate --glob 'results/task5/ab_*.json'
"""

import argparse
import datetime
import glob
import hashlib
import json
import math
import os
import statistics as st
import subprocess
import sys
import tempfile
import time

from rar_sim_bringup.motion_stats import hold, mean_std, settle_time, steady_rate, unwrap, window

SPAWN_XY = (0.55, 0.55)
SEP = {'A': 0.287, 'B': 0.288}
SEP_TRUE = 0.288                       # wheel-centre distance in the SDF (wheel links at y = +-0.144)
# config B is also the launch default since Task 5
MODEL_FILES = {'A': 'turtlebot3_waffle_imu_fixed.sdf.xacro', 'B': 'turtlebot3_waffle_imu_sep288.sdf.xacro'}
PHASES = (                             # (name, linear m/s, angular rad/s, sim seconds)
    ('straight', 0.10, 0.0, 2.0),
    ('arc_left', 0.10, 0.2, 2.0),
    ('arc_right', 0.10, -0.2, 2.0),
    ('rot_pos', 0.0, 0.5, 8.0),
    ('rot_neg', 0.0, -0.5, 8.0),
)
STATIONARY_S = 4.0
OBSERVE_S = 1.5
STEADY_START_S = 0.7
GRAVITY = 9.8
RHO_A = SEP['A'] / SEP_TRUE            # predicted GT/command yaw-rate ratio of configuration A

AB = {                                  # pre-registered tolerances (PREREGISTRATION.md)
    'rho_B': 5e-4, 'd_odom_gt_B': 0.005, 'rho_sym': 5e-4, 'improvement': 0.2, 'rho_A': 5e-4,
    'speed_ab': 0.001, 'speed_cmd': 0.01, 'arc_w': 5e-4, 'rot_disp': 0.005,
    'imu_vs_gt': 0.002, 'settle_s': 1.0, 'rest_m': 0.005, 'rest_rad': 0.005,
    'g_norm': 0.05, 'ax_ab': 0.005,
}


# ---------------------------------------------------------------------------------------------------
# Pure logic
# ---------------------------------------------------------------------------------------------------

def unwrapped_change(samples, t0, t1, idx=3):
    """Unwrapped change of the angle in column `idx` between the sample held at t0 and the one held at t1."""
    sel = [s for s in samples if t0 < s[0] <= t1]
    first = hold(samples, t0)
    u = unwrap([first[idx]] + [s[idx] for s in sel])
    return u[-1] - u[0]


def reduce_phase(cmd, times, gt, odom, imu):
    """Metrics of one command phase. times = (t_start, t_end_cmd, t_zero, t_end_obs); gt rows (t, x, y, yaw, ...)."""
    v, w = cmd
    t0, t1, t_stop, t_end = times
    gt4 = [(g[0], g[1], g[2], g[3]) for g in gt]
    gv, gw = steady_rate(gt4, t0 + STEADY_START_S, t1)
    ib, ob = window(imu, t0 + STEADY_START_S, t1), window(odom, t0 + STEADY_START_S, t1)
    a, b = hold(gt4, t0), hold(gt4, t_end)
    r_a = hold(gt4, t_end - 1.0)
    d_gt = unwrapped_change(gt4, t0, t_end)
    d_odom = unwrapped_change([(o[0], o[1], o[2], o[3]) for o in odom], t0, t_end)
    return {
        'cmd': [v, w], 'gt_v': gv, 'gt_w': gw, 'imu_wz': mean_std([i[3] for i in ib])[0],
        'odom_v': mean_std([o[4] for o in ob])[0], 'odom_w': mean_std([o[5] for o in ob])[0],
        'rho': (gw / w) if w else None,
        'dyaw_gt': d_gt, 'dyaw_odom': d_odom, 'd_odom_gt': abs(d_odom - d_gt),
        'gt_disp': math.hypot(b[1] - a[1], b[2] - a[2]),
        'settle_s': settle_time([g for g in gt4 if g[0] <= t_end], t_stop, 0.01, 0.02, timeout_s=1.0, t_end=t_end),
        'rest_m': math.hypot(b[1] - r_a[1], b[2] - r_a[2]), 'rest_rad': abs(b[3] - r_a[3]),
    }


def _chk(name, ok, value, limit):
    return {'name': name, 'pass': bool(ok), 'value': value, 'limit': limit}


def _mean(xs):
    return sum(xs) / len(xs)


def evaluate(runs_a, runs_b):
    """Pre-registered checks over lists of per-run dicts {'phases': {...}, 'stationary': {...}, 'shutdown_ok', 'log_errors'}."""
    c = []
    if not runs_a or not runs_b:
        return [_chk('both_configurations_present', False, [len(runs_a), len(runs_b)], '>= 1 each')]
    c.append(_chk('repetitions', len(runs_a) >= 3 and len(runs_b) >= 3, [len(runs_a), len(runs_b)], '>= 3 each'))
    rots = ('rot_pos', 'rot_neg')
    # Reference confirmation (R1)
    err_a = [abs(r['phases'][p]['rho'] - RHO_A) for r in runs_a for p in rots]
    c.append(_chk('R1_A_reproduces_0.287_over_0.288', max(err_a) <= AB['rho_A'], max(err_a), AB['rho_A']))
    # Primary (P1-P4)
    err_b = [abs(r['phases'][p]['rho'] - 1.0) for r in runs_b for p in rots]
    c.append(_chk('P1_B_rho_within_tol_all_runs_both_signs', max(err_b) <= AB['rho_B'], max(err_b), AB['rho_B']))
    dgt_b = [r['phases'][p]['d_odom_gt'] for r in runs_b for p in rots]
    c.append(_chk('P2_B_odom_vs_gt_cumulative_yaw', max(dgt_b) <= AB['d_odom_gt_B'], max(dgt_b), AB['d_odom_gt_B']))
    sym = [abs(r['phases']['rot_pos']['rho'] - r['phases']['rot_neg']['rho']) for r in runs_b]
    c.append(_chk('P3_B_rotation_sign_symmetry', max(sym) <= AB['rho_sym'], max(sym), AB['rho_sym']))
    ma, mb = _mean(err_a_abs(runs_a, rots)), _mean(err_b)
    c.append(_chk('P4_B_bias_at_most_0.2x_A', mb <= AB['improvement'] * ma, [mb, ma], AB['improvement']))
    # Regression (G1-G7)
    g1, g1c = [], []
    for p in ('straight', 'arc_left', 'arc_right'):
        va, vb = _mean([r['phases'][p]['gt_v'] for r in runs_a]), _mean([r['phases'][p]['gt_v'] for r in runs_b])
        g1.append((p, abs(vb - va)))
        g1c.append((p, max(abs(r['phases'][p]['gt_v'] - r['phases'][p]['cmd'][0]) for r in runs_b)))
    c.append(_chk('G1a_translational_speed_unchanged', max(x for _, x in g1) <= AB['speed_ab'], g1, AB['speed_ab']))
    c.append(_chk('G1b_B_speed_vs_command', max(x for _, x in g1c) <= AB['speed_cmd'], g1c, AB['speed_cmd']))
    g2 = [abs(r['phases'][p]['gt_w'] - r['phases'][p]['cmd'][1]) for r in runs_b for p in ('arc_left', 'arc_right')]
    c.append(_chk('G2_B_arc_yaw_rate_vs_command', max(g2) <= AB['arc_w'], max(g2), AB['arc_w']))
    g3 = abs(_mean([r['phases'][p]['gt_disp'] for r in runs_b for p in rots])
             - _mean([r['phases'][p]['gt_disp'] for r in runs_a for p in rots]))
    c.append(_chk('G3_rotation_origin_displacement_unchanged', g3 <= AB['rot_disp'], g3, AB['rot_disp']))
    g4 = [abs(r['phases'][p]['imu_wz'] - r['phases'][p]['gt_w']) for r in runs_b for p in r['phases']]
    c.append(_chk('G4_B_imu_vs_gt_yaw_rate', max(g4) <= AB['imu_vs_gt'], max(g4), AB['imu_vs_gt']))
    bad5 = [(r.get('run_id'), p) for r in runs_a + runs_b for p, ph in r['phases'].items()
            if ph['settle_s'] is None or ph['settle_s'] > AB['settle_s'] or ph['rest_m'] > AB['rest_m']
            or ph['rest_rad'] > AB['rest_rad']]
    c.append(_chk('G5_settle_and_rest_drift_all_runs', not bad5, bad5, [AB['settle_s'], AB['rest_m'], AB['rest_rad']]))
    gn = [abs(r['stationary']['acc_norm'] - GRAVITY) for r in runs_b]
    ax = abs(_mean([r['stationary']['acc_mean'][0] for r in runs_b])
             - _mean([r['stationary']['acc_mean'][0] for r in runs_a]))
    c.append(_chk('G6_stationary_gravity_and_pitch_proxy', max(gn) <= AB['g_norm'] and ax <= AB['ax_ab'],
                  [max(gn), ax], [AB['g_norm'], AB['ax_ab']]))
    bad7 = [r.get('run_id') for r in runs_a + runs_b if not r.get('shutdown_ok') or r.get('log_errors', 1) != 0
            or r.get('error')]
    c.append(_chk('G7_clean_logs_and_shutdown', not bad7, bad7, 'none'))
    return c


def err_a_abs(runs_a, rots):
    return [abs(r['phases'][p]['rho'] - 1.0) for r in runs_a for p in rots]


# ---------------------------------------------------------------------------------------------------
# Simulation driver
# ---------------------------------------------------------------------------------------------------

def _sha256(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def run_one(config, domain_id, out_dir, raw_dir, run_id, prereg):
    from ament_index_python.packages import get_package_share_directory
    from rar_sim_bringup.baseline_experiments import ANSI, BENIGN, ERROR_PATTERN, _ready, _versions
    from rar_sim_bringup.scenario_probe import Recorder, sim_env
    from rar_sim_bringup.sim_process import SimSession, leftover_sim_processes
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(raw_dir, exist_ok=True)
    model = os.path.join(get_package_share_directory('rar_sim_bringup'), 'models', MODEL_FILES[config])
    env = sim_env(domain_id, 'rar_ab_%s_%d' % (run_id, os.getpid()))
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
    cmd = ['ros2', 'launch', 'rar_sim_bringup', 'sim_headless.launch.py', 'ground_truth:=true',
           'x_pose:=%s' % SPAWN_XY[0], 'y_pose:=%s' % SPAWN_XY[1], 'yaw:=0.0', 'robot_sdf:=' + model]
    log = os.path.join(raw_dir, 'launch_%s.log' % run_id)
    worlds_before = set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf')))
    sim = SimSession(cmd, env, log)
    result = {'run_id': run_id, 'config': config, 'wheel_separation_plugin': SEP[config], 'model_file': model,
              'model_sha256': _sha256(os.path.realpath(model)), 'prereg_sha256': _sha256(prereg),
              'loadavg_at_start': open('/proc/loadavg').read().strip(), 'package_versions': _versions(),
              'domain_id': domain_id, 'launch_cmd': cmd, 'started': datetime.datetime.now().isoformat(),
              'noise_seed': 'not configured (Gazebo sensor noise uses its default generator)',
              'tolerances': AB, 'error': None}
    phases, stationary, error = {}, None, None
    t_launch = time.monotonic()
    result['launch_pid'] = sim.start()
    try:
        import rclpy
        rclpy.init()
        r = Recorder()
        try:
            if _ready(r, True) is None:
                raise RuntimeError('streams not ready within 90 s')
            result['ready_after_s'] = time.monotonic() - t_launch
            r.spin_sim(2.0)
            a0 = len(r.imu)
            r.spin_sim(STATIONARY_S)
            ib = r.imu[a0:]
            acc = [mean_std([i[k] for i in ib])[0] for k in (4, 5, 6)]
            stationary = {'acc_mean': acc, 'acc_norm': math.sqrt(sum(a * a for a in acc)), 'n': len(ib),
                          'gt_pitch': r.gt_copy()[-1][6]}
            marks = {}
            for name, v, w, dur in PHASES:
                t0, t1 = r.drive_sim(v, w, dur)
                t_stop = r.send_zero_once()
                _, t_end = r.spin_sim(OBSERVE_S)
                marks[name] = (t0, t1, t_stop, t_end)
            gt, odom, imu = r.gt_copy(), list(r.odom), list(r.imu)
            for name, v, w, _ in PHASES:
                phases[name] = reduce_phase((v, w), marks[name], gt, odom, imu)
                phases[name]['times'] = marks[name]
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
    strays = sorted(set(glob.glob(os.path.join(tempfile.gettempdir(), 'rar_world_*.sdf'))) - worlds_before)
    result.update({'error': error, 'phases': phases, 'stationary': stationary, 'stop_result': stop_result,
                   'shutdown_ok': stop_result == 'sigint' and not sim.group_alive() and not left and not strays,
                   'leftover_processes': len(left), 'stray_world_files': strays,
                   'gz_stop': sim.gz_stop, 'launch_escalations': sim.escalations,
                   'log_errors': len(errs), 'log_error_first': errs[:5], 'launch_log': log})
    path = os.path.join(out_dir, '%s.json' % run_id)
    with open(path, 'w') as f:
        json.dump(result, f, indent=2, default=str)
    return path, result


def _load(pattern):
    runs = [json.load(open(p)) for p in sorted(glob.glob(pattern))]
    return [r for r in runs if r.get('phases')], [r for r in runs if not r.get('phases')]


def report(pattern):
    runs, broken = _load(pattern)
    a = [r for r in runs if r['config'] == 'A']
    b = [r for r in runs if r['config'] == 'B']
    checks = evaluate(a, b)
    table = {}
    for cfg, rs in (('A', a), ('B', b)):
        t = {}
        for p in rs[0]['phases'] if rs else []:
            def col(k, rs=rs, p=p):
                vals = [r['phases'][p][k] for r in rs if r['phases'][p].get(k) is not None]
                return {'mean': st.mean(vals), 'min': min(vals), 'max': max(vals)} if vals else None
            t[p] = {k: col(k) for k in ('gt_v', 'gt_w', 'rho', 'imu_wz', 'odom_w', 'dyaw_gt', 'dyaw_odom', 'd_odom_gt',
                                         'gt_disp', 'settle_s')}
        table[cfg] = {'n': len(rs), 'phases': t,
                      'stationary_acc_x': [r['stationary']['acc_mean'][0] for r in rs],
                      'stationary_norm': [r['stationary']['acc_norm'] for r in rs],
                      'run_ids': [r['run_id'] for r in rs]}
    return {'checks': checks, 'all_pass': all(c['pass'] for c in checks), 'summary': table,
            'unusable_runs': [b_.get('run_id') for b_ in broken]}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--n', type=int, default=4)
    r.add_argument('--out', default='results/task5')
    r.add_argument('--raw-out', default='results/task5/raw')
    r.add_argument('--domain-base', type=int, default=150)
    r.add_argument('--prereg', default='results/task5/PREREGISTRATION.md')
    o = sub.add_parser('one')
    o.add_argument('--config', choices=['A', 'B'], required=True)
    o.add_argument('--domain-id', type=int, required=True)
    o.add_argument('--run-id', required=True)
    o.add_argument('--out', default='results/task5')
    o.add_argument('--raw-out', default='results/task5/raw')
    o.add_argument('--prereg', default='results/task5/PREREGISTRATION.md')
    e = sub.add_parser('evaluate')
    e.add_argument('--glob', default='results/task5/ab_*.json')
    e.add_argument('--out', default=None)
    a = ap.parse_args(argv)
    if a.cmd == 'one':
        if not 0 <= a.domain_id <= 232:
            ap.error('ROS domain ID must be within 0-232')
        path, res = run_one(a.config, a.domain_id, a.out, a.raw_out, a.run_id, a.prereg)
        print('%s error=%s -> %s' % (a.run_id, res['error'], path))
        return 0 if res['error'] is None else 1
    if a.cmd == 'run':
        if not 0 <= a.domain_base <= 232 - 2 * a.n:
            ap.error('domain IDs out of range 0-232')
        stamp = datetime.datetime.now().strftime('%Y%m%dT%H%M%S')
        for i in range(a.n):
            for j, cfg in enumerate('AB'):
                run_id = 'ab_%s_%s_%02d' % (stamp, cfg, i + 1)
                cp = subprocess.run([sys.executable, '-m', 'rar_sim_bringup.wheel_separation_ab', 'one', '--config', cfg,
                                     '--domain-id', str(a.domain_base + 2 * i + j), '--run-id', run_id, '--out', a.out,
                                     '--raw-out', a.raw_out, '--prereg', a.prereg],
                                    capture_output=True, text=True, timeout=300)
                print(run_id, 'rc=%s' % cp.returncode, cp.stdout.strip()[-200:], cp.stderr.strip()[-200:], flush=True)
        a.glob = os.path.join(a.out, 'ab_%s_*.json' % stamp)
        a.out = os.path.join(a.out, 'ab_%s_report.json' % stamp)
    rep = report(a.glob)
    if a.out:
        json.dump(rep, open(a.out, 'w'), indent=2)
    for c in rep['checks']:
        print('%-4s %-48s value=%s limit=%s' % ('PASS' if c['pass'] else 'FAIL', c['name'], c['value'], c['limit']))
    print('ALL PASS' if rep['all_pass'] else 'NOT ALL PASS', 'unusable runs:', rep['unusable_runs'])
    return 0 if rep['all_pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
