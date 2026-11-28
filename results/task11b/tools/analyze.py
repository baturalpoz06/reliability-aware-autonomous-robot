"""Task 11B analysis (PREREGISTRATION.md A1-A7, B1-B5). Written before the session data was inspected.

  python3 results/task11b/tools/analyze.py results/task11b/run/t11b_a01.json
"""

import bisect
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


class Run:
    def __init__(self, d):
        self.d = d
        self.gt = d['gt']                                   # (t, x, y, yaw)
        self.gt_t = [g[0] for g in self.gt]
        self.act = d['act']                                 # (t_sim, v, w, reason)
        cs = d['clock_series']
        self.cw, self.cs = [c[0] for c in cs], [c[1] for c in cs]
        self.ev = d['events']
        self.rec = d['rec']

    def speed(self, t, win=0.25):
        """(GT linear speed, GT yaw rate) over [t - win, t]."""
        j = bisect.bisect_right(self.gt_t, t) - 1
        i = bisect.bisect_left(self.gt_t, t - win)
        if j <= i:
            return None
        a, b = self.gt[i], self.gt[j]
        dt = b[0] - a[0]
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return math.hypot(b[1] - a[1], b[2] - a[2]) / dt, dyaw / dt

    def mean_speed(self, t0, t1, step=0.05):
        vs = [self.speed(t0 + k * step) for k in range(int((t1 - t0) / step) + 1)]
        vs = [v for v in vs if v]
        return (sum(v[0] for v in vs) / len(vs), sum(v[1] for v in vs) / len(vs)) if vs else (None, None)

    def max_speed(self, t0, t1, step=0.05):
        vs = [self.speed(t0 + k * step) for k in range(int((t1 - t0) / step) + 1)]
        vs = [v for v in vs if v]
        return (max(v[0] for v in vs), max(abs(v[1]) for v in vs)) if vs else (None, None)

    def rest_after(self, t0, limit=5.0):
        t = t0
        while t < t0 + limit:
            s = self.speed(t)
            if s and s[0] < 0.01 and abs(s[1]) < 0.02:
                return t
            t += 0.02
        return None

    def pose_at(self, t):
        return self.gt[max(0, bisect.bisect_right(self.gt_t, t) - 1)]

    def sim_at_wall(self, w):
        i = bisect.bisect_right(self.cw, w) - 1
        return self.cs[max(i, 0)]

    def wall_at_sim(self, s):
        i = next((k for k in range(len(self.cs)) if self.cs[k] >= s), len(self.cs) - 1)
        return self.cw[i]

    def decisions(self, key='decision'):
        return [(x[0], x[1], x[3]) for x in self.rec[key]]

    def first_decision(self, after_wall, state, trigger=None, key='decision'):
        for w, s, kv in self.decisions(key):
            if w >= after_wall and kv['state'] == state and (trigger is None or trigger in (kv.get('triggers') or '')):
                return w, s, kv
        return None

    def first_limited_zero(self, after_wall):
        return next(((w, s) for w, s, v, a in self.rec['limited'] if w >= after_wall and v == 0.0 and a == 0.0), None)

    def first_act_zero(self, after_sim):
        return next((t for t, v, w, r in self.act if t >= after_sim and v == 0.0 and w == 0.0), None)

    def event(self, name, target=None, nth=0):
        xs = [e for e in self.ev if e['name'] == name and (target is None or e.get('target') == target)]
        return xs[nth] if len(xs) > nth else None


def stop_event(R, after_wall, trigger, fault_end_sim, cmd_present_until):
    d = R.first_decision(after_wall, 'STOP_REQUIRED', trigger)
    if d is None:
        return {'pass': False, 'detail': 'no STOP decision'}
    dw, ds, kv = d
    lz = R.first_limited_zero(dw - 0.05)
    az = R.first_act_zero(lz[1]) if lz else None
    rest = R.rest_after(ds)
    p0, p1 = R.pose_at(ds), R.pose_at(rest) if rest else None
    e = {'decision_wall': dw, 'decision_sim': ds, 'reasons': kv.get('reasons'),
         'limiter_zero_after_decision_wall_s': lz and lz[0] - dw,
         'actuator_zero_after_limiter_sim_s': az and lz and az - lz[1],
         'rest_after_decision_sim_s': rest and rest - ds,
         'stopping_distance_m': p1 and math.hypot(p1[1] - p0[1], p1[2] - p0[2]),
         'stopping_angle_rad': p1 and abs(math.atan2(math.sin(p1[3] - p0[3]), math.cos(p1[3] - p0[3]))),
         'speed_at_decision': R.speed(ds)}
    e['A3_pass'] = bool(lz and lz[0] - dw <= 0.10 and az is not None and az - lz[1] <= 0.30 and rest and rest - ds <= 1.0)
    # A4: from the fault end until the first NORMAL decision after it
    n = R.first_decision(R.wall_at_sim(fault_end_sim), 'NORMAL')
    e['normal_after_fault_end_sim'] = n and n[1]
    if n:
        acts = [(t, v, w) for t, v, w, _ in R.act if fault_end_sim <= t <= n[1]]
        mx = R.max_speed(fault_end_sim, n[1])
        e['act_nonzero_during_recovery'] = sum(1 for t, v, w in acts if v or w)
        e['gt_max_during_recovery'] = mx
        resumed = None
        if cmd_present_until > n[1] + 1.0:
            s = R.speed(n[1] + 1.0)
            resumed = bool(s and (s[0] > 0.02 or abs(s[1]) > 0.1))
        e['resumed_within_1s_after_normal'] = resumed
        e['A4_pass'] = (e['act_nonzero_during_recovery'] == 0 and mx[0] is not None and mx[0] < 0.01
                        and mx[1] < 0.02 and resumed is not False)
    else:
        e['A4_pass'] = False
    return e


def latency_chain(R, fault_sim, sensor, prefix='sensor_health_faulted'):
    name = '%s: %s' % (prefix, sensor)
    mon = next(((w, s) for w, s, n, kv in R.rec['monitor'] if n == name and s >= fault_sim and kv['state'] != 'HEALTHY'),
               None)
    return {'fault_start_sim': fault_sim, 'first_nonhealthy_monitor_sim': mon and mon[1],
            'monitor_detection_sim_s': mon and mon[1] - fault_sim, 'monitor_wall': mon and mon[0]}


def session_a(R):
    d, T0 = R.d, R.d['T0']
    rep = {}
    v1 = R.mean_speed(T0 + 1.0, T0 + 2.0)
    deg = R.first_decision(R.wall_at_sim(T0 + 10.0), 'DEGRADED', 'yaw_rate_consistency')
    w_before = R.mean_speed(deg[1] - 1.5, deg[1]) if deg else (None, None)
    rep['A1'] = {'gt_speed_1_2': v1[0], 'gt_yaw_rate_before_degraded': w_before[1],
                 'pass': v1[0] is not None and abs(v1[0] - 0.10) <= 0.01 and w_before[1] is not None
                 and abs(w_before[1] - 0.50) <= 0.03}
    a2 = {'degraded_decision_sim': deg and deg[1]}
    if deg:
        wd = R.mean_speed(deg[1] + 0.5, T0 + 14.0)
        n = R.first_decision(R.wall_at_sim(T0 + 14.0), 'NORMAL')
        lim = [a for w, s, v, a in R.rec['limited'] if deg[0] + 0.1 <= w <= (n[0] if n else 1e18)]
        mx = R.max_speed(T0 + 14.0, (n[1] if n else T0 + 22.0) + 0.5)
        a2.update({'gt_yaw_rate_degraded': wd[1], 'normal_after_bias_sim': n and n[1],
                   'limiter_max_abs_w_degraded_or_recovery': max((abs(x) for x in lim), default=None),
                   'gt_max_yaw_rate_recovery': mx[1]})
        a2['pass'] = (wd[1] is not None and abs(wd[1] - 0.25) <= 0.03 and lim and max(abs(x) for x in lim) <= 0.25 + 1e-6
                      and mx[1] is not None and mx[1] <= 0.28)
    else:
        a2['pass'] = False
    rep['A2'] = a2
    rep['stop_odom'] = stop_event(R, R.wall_at_sim(T0 + 2.0), 'odom', T0 + 3.0, T0 + 5.0)
    rep['stop_lidar'] = stop_event(R, R.wall_at_sim(T0 + 26.0), 'lidar', T0 + 28.0, T0 + 34.0)
    rep['A3_pass'] = rep['stop_odom'].get('A3_pass') and rep['stop_lidar'].get('A3_pass')
    rep['A4_pass'] = rep['stop_odom'].get('A4_pass') and rep['stop_lidar'].get('A4_pass')
    g = d['graph'].get('enforced_ready', {})
    ok = (g and 'rar_velocity_limiter' in g['/cmd_vel_smoothed']['subscribers']
          and 'collision_monitor' not in g['/cmd_vel_smoothed']['subscribers']
          and g['/cmd_vel_limited']['publishers'] == ['rar_velocity_limiter']
          and 'collision_monitor' in g['/cmd_vel_limited']['subscribers']
          and g['/cmd_vel']['publishers'] == ['collision_monitor']
          and all(g[t]['types'] == ['geometry_msgs/msg/Twist'] for t in g))
    rep['A5'] = {'graph': g, 'pass': bool(ok)}
    rep['A6'] = {'odom': latency_chain(R, T0 + 2.0, 'odom'), 'imu': latency_chain(R, T0 + 10.0, 'imu'),
                 'lidar': latency_chain(R, T0 + 26.0, 'lidar')}
    for k, dec_key in (('odom', 'stop_odom'), ('lidar', 'stop_lidar')):
        m, s = rep['A6'][k], rep[dec_key]
        if m['monitor_wall'] and s.get('decision_wall'):
            m['monitor_to_decision_wall_s'] = s['decision_wall'] - m['monitor_wall']
    live = R.decisions('decision_live')
    fn = next((w for w, s, kv in live if kv['state'] == 'NORMAL'), None)
    bad = [(round(s, 3), kv['state'], kv.get('reasons')) for w, s, kv in live if fn and w > fn and kv['state'] != 'NORMAL']
    rep['A7'] = {'live_records': len(live), 'live_first_normal_wall': fn, 'live_non_normal_after_first_normal': bad[:20],
                 'live_non_normal_count': len(bad)}
    return rep


def session_b(R):
    d = R.d
    rep = {}
    k = R.event('kill', 'supervisor')
    rs = R.event('restart', 'supervisor')
    lz = R.first_limited_zero(k['wall'])
    az = R.first_act_zero(lz[1]) if lz else None
    rest = R.rest_after(lz[1]) if lz else None
    n = R.first_decision(rs['wall'], 'NORMAL')
    late = [t for t, v, w, _ in R.act if k['sim'] + 1.0 <= t <= (n[1] if n else 1e18) and (v or w)]
    first_move = next((t for t, v, w, _ in R.act if t > k['sim'] + 1.0 and (v or w)), None)
    rep['B1'] = {'limiter_zero_after_kill_wall_s': lz and lz[0] - k['wall'], 'actuator_zero_after_limiter_sim_s':
                 az and lz and az - lz[1], 'rest_after_first_zero_sim_s': rest and lz and rest - lz[1],
                 'nonzero_act_before_normal': len(late), 'normal_after_restart_sim': n and n[1],
                 'first_motion_after_kill_sim': first_move}
    rep['B1']['pass'] = bool(lz and lz[0] - k['wall'] <= 0.6 and az is not None and az - lz[1] <= 1.0 and rest
                             and rest - lz[1] <= 1.0 and not late and n and first_move and first_move >= n[1])
    k = R.event('kill', 'limiter')
    lim_after = [x for x in R.rec['limited'] if x[0] > k['wall'] + 0.05 and x[0] < R.event('restart', 'limiter')['wall']]
    cv_after = [x for x in R.rec['cmd_vel'] if x[0] > k['wall'] + 0.05 and x[0] < R.event('restart', 'limiter')['wall']]
    last_cv = max((x[1] for x in R.rec['cmd_vel'] if x[0] <= k['wall'] + 0.05), default=None)
    wd = next((t for t, v, w, r in R.act if last_cv is not None and t >= last_cv and r == 'timeout'), None)
    # bounded at the limiter restart (correction after the first analysis: v1 also counted the motion after the restart)
    stale = max((t for t, v, w, r in R.act if last_cv is not None and last_cv <= t <= R.event('restart', 'limiter')['sim']
                 and (v or w)), default=None)
    rest = R.rest_after(wd) if wd else None
    rep['B2'] = {'limited_msgs_after_kill': len(lim_after), 'cmd_vel_nonzero_after_kill': sum(1 for x in cv_after if
                                                                                              x[2] or x[3]),
                 'cmd_vel_msgs_after_kill': len(cv_after), 'last_cmd_vel_sim': last_cv,
                 'watchdog_timeout_after_last_cmd_vel_sim_s': wd and last_cv and wd - last_cv,
                 'last_nonzero_act_after_last_cmd_vel_sim_s': stale and last_cv and stale - last_cv,
                 'rest_after_watchdog_sim_s': rest and wd and rest - wd}
    rep['B2']['pass'] = bool(not lim_after and not rep['B2']['cmd_vel_nonzero_after_kill'] and wd is not None
                             and wd - last_cv <= 0.5 and rest and rest - wd <= 1.0
                             and (stale is None or stale - last_cv <= 0.5))
    k = R.event('kill', 'monitor')
    dec = R.first_decision(k['wall'], 'STOP_REQUIRED')
    lz = R.first_limited_zero(k['wall'])
    rest = R.rest_after(R.sim_at_wall(k['wall']))
    moving_at_kill = R.speed(R.sim_at_wall(k['wall']))
    rep['B3_motion_at_kill'] = moving_at_kill            # added after the first analysis: (0, 0) = robot already at rest
    rep['B3'] = {'stop_after_kill_wall_s': dec and dec[0] - k['wall'], 'reasons': dec and dec[2].get('reasons'),
                 'limiter_zero_after_kill_wall_s': lz and lz[0] - k['wall'],
                 'rest_after_kill_wall_s': rest and R.wall_at_sim(rest) - k['wall']}
    rep['B3']['pass'] = bool(dec and dec[0] - k['wall'] <= 0.8 and 'DIAGNOSTICS_STALE' in (dec[2].get('reasons') or '')
                             and lz and rest and R.wall_at_sim(rest) - k['wall'] <= 1.5)
    ps, rsn = R.event('pause_sent'), R.event('resume_sent')
    if ps and rsn:
        idx = [i for i in range(1, len(R.cs)) if R.cs[i] != R.cs[i - 1]]
        a1 = R.cw[max(i for i in idx if R.cw[i] < rsn['wall'])]
        resumed_w = R.cw[next(i for i in idx if R.cw[i] > a1 + 0.01)]
        dec = R.first_decision(a1, 'STOP_REQUIRED')
        n = R.first_decision(resumed_w, 'NORMAL')
        resumed_sim = R.sim_at_wall(resumed_w)
        moving = [t for t, v, w, _ in R.act if resumed_sim <= t <= (n[1] if n else 1e18) and (v or w)]
        rep['B4'] = {'stop_after_last_clock_change_wall_s': dec and dec[0] - a1, 'reasons': dec and dec[2].get('reasons'),
                     'normal_after_resume_wall_s': n and n[0] - resumed_w, 'nonzero_act_before_normal': len(moving)}
        rep['B4']['pass'] = bool(dec and dec[0] - a1 <= 0.8 and n and not moving)
    else:
        rep['B4'] = {'pass': False, 'detail': 'pause events missing'}
    cs, ce = R.event('cm_drive_start'), R.event('cm_drive_end')
    if cs and ce:
        lim = [x for x in R.rec['limited'] if cs['wall'] <= x[0] <= ce['wall']]
        acts = [x for x in R.act if cs['sim'] <= x[0] <= ce['sim']]
        cm_actions = sorted({x[1] for x in d.get('cm_states', []) if cs['sim'] <= x[0] <= ce['sim']})
        held = [x for x in acts if x[1] == 0.0 and any(abs(y[2] - 0.10) < 1e-6 for y in lim if y[1] <= x[0])]
        rep['B5'] = {'min_clearance_m': ce.get('min_clearance'), 'limiter_max_v': max((x[2] for x in lim), default=None),
                     'act_max_v': max((x[1] for x in acts), default=None), 'act_zero_while_limiter_forwarded_0.10':
                     len(held), 'cm_action_types': cm_actions, 'guard_tripped': bool(R.event('cm_guard_tripped')),
                     'final_act_v': acts[-1][1] if acts else None}
        rep['B5']['pass'] = bool(ce.get('min_clearance') is not None and ce['min_clearance'] >= 0.05 and held
                                 and not rep['B5']['guard_tripped'])
    else:
        rep['B5'] = {'pass': False, 'detail': 'CM test events missing'}
    rep['graph'] = d['graph']
    return rep


def main(path):
    d = json.load(open(path))
    R = Run(d)
    rep = {'run_id': d['run_id'], 'session': d['session'], 'error': d['error'], 'T0': d.get('T0'),
           'fingerprint': d['source']['src_fingerprint'][:12]}
    rep.update(session_a(R) if d['session'] == 'A' else session_b(R))
    rep['shutdown'] = {k: d.get(k) for k in ('stops', 'sim_gz_stop', 'sim_escalations', 'leftover_gz_servers',
                                            'new_world_files')}
    out = os.path.join(HERE, '..', 'analysis')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, d['run_id'] + '_analysis.json'), 'w') as f:
        json.dump(rep, f, indent=1, default=str)
    print(json.dumps(rep, indent=1, default=str)[:9000])


if __name__ == '__main__':
    main(sys.argv[1])
