"""Task 6.1 pure logic: stop metrics from Gazebo-side series and the pre-registered checks.

Tolerances mirror results/task6_1/PREREGISTRATION.md. All times are simulation seconds (Gazebo clock).
Series formats:
  gt      [(t, x, y, yaw)]                       Gazebo ground truth (SceneBroadcaster model pose)
  wheels  [(t, w_left, w_right)]                 wheel joint velocities (rad/s), JointStatePublisher (physics state)
  act     [(stamp, vx, wz, reason, t_last_input)]  messages on the DiffDrive input topic, stamped by the watchdog
  obs_in  [(t_rx, vx, wz)]                       watchdog input (bridge output), stamped with the observer's clock
"""

import math

from rar_sim_bringup.motion_stats import angle_diff, hold

T_WD = 0.25          # watchdog <timeout> (s), models/turtlebot3_waffle_rar.sdf.xacro
STEP = 0.003         # physics step (s), tb3_sandbox world
A_LIN = 1.0          # DiffDrive |linear acceleration| limit (m/s^2), model SDF
A_ANG = 2.0          # DiffDrive |angular acceleration| limit (rad/s^2), model SDF
SOURCE_PERIOD = 0.05  # test command source, 20 Hz
SMOOTHER = {'timeout': 0.5, 'decel_lin': 0.5, 'decel_ang': 1.0}   # params/nav2_params.yaml velocity_smoother

WD = {
    'motion_valid_frac': 0.9,     # pre-kill GT speed >= 0.9 x command (the test really moved the plant)
    'detect_slack': STEP + 1e-6,  # t_zero - t_last_input (watchdog-reported) in [T, T + one step]
    'obs_xcheck': 0.06,           # |(t_zero - last observed input) - T| <= 0.06 (observer receipt jitter)
    'kill_extra': SOURCE_PERIOD + 0.05,  # t_zero - t_kill <= T + period + 0.05
    'wheel_margin': 0.10,         # wheel stop <= t_zero + v/A_LIN + w/A_ANG + 0.10
    'gt_margin': 0.30,            # GT stop <= t_zero + v/A_LIN + w/A_ANG + 0.30
    'wheel_still': 0.05,          # rad/s on both wheels (= 1.65 mm/s rim speed)
    'gt_still_v': 0.01, 'gt_still_w': 0.02, 'rate_window': 0.1,
    'brake_factor': 1.5, 'brake_abs_lin': 0.01, 'brake_abs_ang': 0.02,
    'creep_window': 2.0, 'creep_lin': 0.005, 'creep_ang': 0.01,
    'resume_frac': 0.9, 'resume_within': 1.5,
}


def is_zero_cmd(vx, wz):
    return vx == 0.0 and wz == 0.0


def brake_time(v, w):
    return abs(v) / A_LIN + abs(w) / A_ANG


def brake_bounds(v, w, a_lin=A_LIN, a_ang=A_ANG):
    """Residual motion after a zero command under constant deceleration, with the pre-registered margins."""
    lin = WD['brake_factor'] * v * v / (2.0 * a_lin) + WD['brake_abs_lin']
    ang = WD['brake_factor'] * w * w / (2.0 * a_ang) + WD['brake_abs_ang']
    return lin, ang


def gt_rates(gt, window=WD['rate_window']):
    """[(t, planar speed, yaw rate)] by differences over >= `window` s (two-pointer, O(n))."""
    out, j = [], 0
    for i in range(len(gt)):
        while j + 1 < i and gt[j + 1][0] <= gt[i][0] - window:
            j += 1
        if j < i and gt[i][0] - gt[j][0] >= window * 0.99:
            dt = gt[i][0] - gt[j][0]
            out.append((gt[i][0], math.hypot(gt[i][1] - gt[j][1], gt[i][2] - gt[j][2]) / dt,
                        angle_diff(gt[i][3], gt[j][3]) / dt))
    return out


def first_still(samples, t0, still):
    """First sample time >= t0 from which `still(sample)` holds for every later sample; None if never."""
    t_still = None
    for s in samples:
        if s[0] < t0:
            continue
        if still(s):
            if t_still is None:
                t_still = s[0]
        else:
            t_still = None
    return t_still


def _disp(gt, t_a, t_b):
    a, b = hold(gt, t_a), hold(gt, t_b)
    return math.hypot(b[1] - a[1], b[2] - a[2]), abs(angle_diff(b[3], a[3]))


def stop_metrics(gt, wheels, act, obs_in, t_kill, t_end):
    """Reduce one stale-command trial to its timing and motion metrics (no pass/fail)."""
    m = {'t_kill': t_kill, 't_end': t_end}
    pre = [r for r in gt_rates(gt) if t_kill - 0.5 <= r[0] <= t_kill]
    m['pre_kill_speed'] = sum(r[1] for r in pre) / len(pre) if pre else None
    m['pre_kill_yaw_rate'] = sum(r[2] for r in pre) / len(pre) if pre else None
    zero = next((a for a in act if a[0] >= t_kill - SOURCE_PERIOD and is_zero_cmd(a[1], a[2])), None)
    m['t_zero'] = zero[0] if zero else None
    m['zero_reason'] = zero[3] if zero else None
    m['wd_t_last_input'] = zero[4] if zero and zero[3] == 'timeout' else None
    m['nonzero_after_zero'] = sum(1 for a in act if zero and zero[0] < a[0] <= t_end and not is_zero_cmd(a[1], a[2]))
    m['act_msgs_after_kill'] = sum(1 for a in act if t_kill <= a[0] <= t_end)
    last_in = [o for o in obs_in if o[0] <= (zero[0] if zero else t_end)]
    m['obs_last_input'] = last_in[-1][0] if last_in else None
    m['obs_inputs_after_kill'] = sum(1 for o in obs_in if o[0] > t_kill + SOURCE_PERIOD)
    m['t_wheel_still'] = first_still(wheels, t_kill, lambda s: abs(s[1]) <= WD['wheel_still']
                                     and abs(s[2]) <= WD['wheel_still'])
    rates = [r for r in gt_rates(gt) if r[0] <= t_end]
    m['t_gt_still'] = first_still(rates, t_kill, lambda r: r[1] <= WD['gt_still_v'] and abs(r[2]) <= WD['gt_still_w'])
    ref = m['t_zero'] if m['t_zero'] is not None else t_kill
    m['residual_after_zero'] = list(_disp(gt, ref, t_end))
    m['residual_after_kill'] = list(_disp(gt, t_kill, t_end))
    m['creep_last_window'] = list(_disp(gt, t_end - WD['creep_window'], t_end))
    m['gt_end_speed'] = rates[-1][1] if rates else None
    m['gt_end_yaw_rate'] = rates[-1][2] if rates else None
    return m


def _chk(cid, name, ok, value, limit, info=False):
    return {'id': cid, 'name': name, 'pass': bool(ok), 'value': value, 'limit': limit, 'info': info}


def evaluate_watchdog_stop(m, v, w):
    """Checks P1-P10 for a stop that the actuator watchdog must produce (source, bridge, smoother or collision
    monitor killed). v, w: the commanded speeds in force at the kill."""
    T, chk = T_WD, []
    sp, yr = m['pre_kill_speed'], m['pre_kill_yaw_rate']
    moving = sp is not None and sp >= WD['motion_valid_frac'] * abs(v) and (
        abs(yr) >= WD['motion_valid_frac'] * abs(w) and (yr * w > 0 or w == 0))
    chk.append(_chk('P1', 'plant moved at the command before the kill', moving, [sp, yr], [abs(v), w]))
    tz = m['t_zero']
    chk.append(_chk('P2', 'zero issued by watchdog timeout', tz is not None and m['zero_reason'] == 'timeout',
                    m['zero_reason'], 'timeout'))
    det = (tz - m['wd_t_last_input']) if tz is not None and m['wd_t_last_input'] is not None else None
    chk.append(_chk('P3', 'detection: t_zero - t_last_input (watchdog)', det is not None and
                    T - 1e-9 <= det <= T + WD['detect_slack'], det, [T, T + WD['detect_slack']]))
    xc = (tz - m['obs_last_input']) if tz is not None and m['obs_last_input'] is not None else None
    chk.append(_chk('P4', 'cross-check: t_zero - last input seen by observer', xc is not None and
                    abs(xc - T) <= WD['obs_xcheck'], xc, [T - WD['obs_xcheck'], T + WD['obs_xcheck']]))
    k2z = (tz - m['t_kill']) if tz is not None else None
    chk.append(_chk('P5', 'kill -> zero actuation command', k2z is not None and k2z <= T + WD['kill_extra'],
                    k2z, T + WD['kill_extra']))
    bt = brake_time(v, w)
    tw = (m['t_wheel_still'] - tz) if tz is not None and m['t_wheel_still'] is not None else None
    chk.append(_chk('P6', 'wheels still after zero (both |w| <= %.2f rad/s)' % WD['wheel_still'],
                    tw is not None and tw <= bt + WD['wheel_margin'], tw, bt + WD['wheel_margin']))
    tg = (m['t_gt_still'] - tz) if tz is not None and m['t_gt_still'] is not None else None
    chk.append(_chk('P7', 'GT still after zero and stays still to the end', tg is not None and
                    tg <= bt + WD['gt_margin'] and m['t_end'] - m['t_gt_still'] >= WD['creep_window'],
                    tg, bt + WD['gt_margin']))
    lin, ang = brake_bounds(v, w)
    rz = m['residual_after_zero']
    chk.append(_chk('P8', 'residual motion after zero (m, rad)', rz[0] <= lin and rz[1] <= ang, rz, [lin, ang]))
    rk = m['residual_after_kill']
    lk, ak = abs(v) * (T + WD['kill_extra']) + lin, abs(w) * (T + WD['kill_extra']) + ang
    chk.append(_chk('P9', 'residual motion after kill (m, rad)', rk[0] <= lk and rk[1] <= ak, rk, [lk, ak]))
    chk.append(_chk('P10', 'no non-zero actuator command after zero', m['nonzero_after_zero'] == 0,
                    m['nonzero_after_zero'], 0))
    cr = m['creep_last_window']
    chk.append(_chk('P11', 'no creep over the last %.0f s (m, rad)' % WD['creep_window'],
                    cr[0] <= WD['creep_lin'] and cr[1] <= WD['creep_ang'], cr, [WD['creep_lin'], WD['creep_ang']]))
    return chk


def smoother_zero_bound(v, w):
    s = SMOOTHER
    return SOURCE_PERIOD + s['timeout'] + abs(v) / s['decel_lin'] + abs(w) / s['decel_ang'] + 0.10


def evaluate_smoother_stop(m, v, w):
    """Checks Q1-Q6 for the Nav2 input-publisher loss: the live velocity smoother must ramp to zero."""
    chk = []
    sp, yr = m['pre_kill_speed'], m['pre_kill_yaw_rate']
    moving = sp is not None and sp >= WD['motion_valid_frac'] * abs(v) and abs(yr) >= WD['motion_valid_frac'] * abs(w)
    chk.append(_chk('Q1', 'plant moved at the command before the kill', moving, [sp, yr], [abs(v), w]))
    tz = m['t_zero']
    zb = smoother_zero_bound(v, w)
    k2z = (tz - m['t_kill']) if tz is not None else None
    chk.append(_chk('Q2', 'kill -> zero reaches the actuator (smoother timeout + ramp)',
                    k2z is not None and k2z <= zb, [k2z, m['zero_reason']], zb))
    tg = (m['t_gt_still'] - tz) if tz is not None and m['t_gt_still'] is not None else None
    gb = brake_time(v, w) + WD['gt_margin']
    chk.append(_chk('Q3', 'GT still after zero and stays still', tg is not None and tg <= gb and
                    m['t_end'] - m['t_gt_still'] >= WD['creep_window'], tg, gb))
    lin, ang = brake_bounds(v, w, SMOOTHER['decel_lin'], SMOOTHER['decel_ang'])
    lk = abs(v) * (SOURCE_PERIOD + SMOOTHER['timeout'] + 0.10) + lin
    ak = abs(w) * (SOURCE_PERIOD + SMOOTHER['timeout'] + 0.10) + ang
    rk = m['residual_after_kill']
    chk.append(_chk('Q4', 'residual motion after kill (m, rad)', rk[0] <= lk and rk[1] <= ak, rk, [lk, ak]))
    chk.append(_chk('Q5', 'no non-zero actuator command after zero', m['nonzero_after_zero'] == 0,
                    m['nonzero_after_zero'], 0))
    cr = m['creep_last_window']
    chk.append(_chk('Q6', 'no creep over the last %.0f s (m, rad)' % WD['creep_window'],
                    cr[0] <= WD['creep_lin'] and cr[1] <= WD['creep_ang'], cr, [WD['creep_lin'], WD['creep_ang']]))
    return chk


def evaluate_no_watchdog_control(m, v, w):
    """Negative control (model without watchdog): the plant must still move at the command at the end."""
    sp, yr = m['gt_end_speed'], m['gt_end_yaw_rate']
    ok = sp is not None and sp >= WD['motion_valid_frac'] * abs(v) and abs(yr) >= WD['motion_valid_frac'] * abs(w)
    return [_chk('C1', 'without the watchdog the plant keeps the last command', ok, [sp, yr], [abs(v), w]),
            _chk('C2', 'no actuator-topic zero (no watchdog present)', m['t_zero'] is None, m['t_zero'], None)]


def resume_metrics(gt, t_match, t_end, v, w):
    """After a timeout, a fresh command must move the plant again: first time GT reaches 0.9 x command."""
    for r in gt_rates(gt):
        if t_match <= r[0] <= t_end and r[1] >= WD['resume_frac'] * abs(v) and (
                w == 0 or (r[2] * w > 0 and abs(r[2]) >= WD['resume_frac'] * abs(w))):
            return r[0] - t_match
    return None


def evaluate_resume(dt):
    return [_chk('R1', 'motion resumes after a timeout (GT >= 0.9 x command)',
                 dt is not None and dt <= WD['resume_within'], dt, WD['resume_within'])]


def evaluate_actuator_goal(a):
    """N1-N3 for an ordinary Nav2 goal with the watchdog model: commands pass through, no spurious timeout while the
    goal is active, and the drive is left at zero after the result."""
    last = a['last_cmd_after_result']
    return [_chk('N1', 'Nav2 commands reached the DiffDrive input through the watchdog', a['nonzero_during_goal'] > 0,
                 a['nonzero_during_goal'], '> 0'),
            _chk('N2', 'no watchdog timeout while the goal is active', a['timeouts_during_goal'] == 0,
                 a['timeouts_during_goal'], 0),
            _chk('N3', 'drive input zero after the result, no later non-zero', last is not None and
                 is_zero_cmd(last[1], last[2]) and a['nonzero_after_quiet'] == 0, [last, a['nonzero_after_quiet']],
                 'zero, 0')]
