"""Task 8 Stage 1: post-hoc analysis of the Task 7 recoveries (read-only on results/task7).

For every Task 7 trial and dev run it aligns the launch-log events (goal received, path updates, "Failed to make
progress", "Reached the goal!") with the stored ground-truth path and replays Nav2's SimpleProgressChecker
(0.5 m / 10 s; baseline = robot xy, reset on a new controller goal) on the GT trace under two reset hypotheses:
  A: the baseline is reset only when the controller receives a goal;
  B: A, plus a reset on every "Passing new path to controller".
The replay that reproduces the logged failure times identifies the checker semantics that were in force.

Limitations: gt_path_sampled is every 10th GT sample without timestamps; times are reconstructed from the average
spacing between t_send and the end of recording (error < ~0.1 s). Log times are wall clock; RTF was 0.995-1.0, so
wall offsets from the goal start equal sim offsets to within about 0.1 s over 40 s. GT is used in place of the
odometry pose the checker actually reads (odom vs GT drift <= 0.033 m in every trial).

  python3 results/task8/recovery_analysis.py   # writes results/task8/recovery_analysis.json
"""
import glob
import json
import math
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
T7 = os.path.join(ROOT, 'task7')
ANSI = re.compile(r'\x1b\[[0-9;]*m')
TS = re.compile(r'\[(\d{10}\.\d+)\]')
RADIUS, ALLOW = 0.5, 10.0


def events(log):
    ev = []
    with open(log, errors='replace') as f:
        for ln in f:
            ln = ANSI.sub('', ln)
            m = TS.search(ln)
            if not m:
                continue
            t = float(m.group(1))
            for key, pat in (('begin', 'Begin navigating'), ('goal_rx', 'Received a goal, begin computing'),
                             ('new_path', 'Passing new path to controller'), ('fail', 'Failed to make progress'),
                             ('reached', 'Reached the goal!'), ('succeeded', 'Goal succeeded'),
                             ('rate', 'missed its desired rate')):
                if pat in ln and ('controller_server' in ln or 'bt_navigator' in ln):
                    ev.append((t, key))
    return ev


def replay(poses, resets, t_end):
    """poses: [(t, x, y, yaw)]; resets: sorted times at which the checker is reset. Returns failure times.
    After a failure, the controller is re-goaled (reset) by the BT about 0.02 s later (logged)."""
    fails, base, rs = [], None, list(resets)
    for t, x, y, _ in poses:
        if t > t_end:
            break
        while rs and rs[0] <= t:
            rs.pop(0)
            base = None
        if base is None or math.hypot(x - base[1], y - base[2]) > RADIUS:
            base = (t, x, y)
        elif t - base[0] > ALLOW:
            fails.append(t)
            base = None
            rs = [r for r in rs if r > t + 0.02]
            rs.insert(0, t + 0.02)
    return fails


def window_stats(poses, t0, t1):
    """Motion inside [t0, t1]: path length, net displacement, time rotating in place, time translating."""
    seg = [p for p in poses if t0 <= p[0] <= t1]
    if len(seg) < 2:
        return None
    rot = trans = 0.0
    plen = 0.0
    dyaw = 0.0
    for a, b in zip(seg, seg[1:]):
        dt = b[0] - a[0]
        ds = math.hypot(b[1] - a[1], b[2] - a[2])
        dth = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        plen += ds
        dyaw += abs(dth)
        v, w = ds / dt, abs(dth) / dt
        if v < 0.03 and w > 0.1:
            rot += dt
        elif v >= 0.03:
            trans += dt
    return {'t0': round(t0, 2), 't1': round(t1, 2), 'path_len': round(plen, 3),
            'net_disp': round(math.hypot(seg[-1][1] - seg[0][1], seg[-1][2] - seg[0][2]), 3),
            'abs_yaw_travel': round(dyaw, 3), 'rotating_in_place_s': round(rot, 2), 'translating_s': round(trans, 2),
            'idle_s': round(t1 - t0 - rot - trans, 2)}


def analyse(path):
    d = json.load(open(path))
    g = d.get('goal') or {}
    if not g.get('accepted'):
        return None
    rid = d['run_id']
    log = os.path.join(os.path.dirname(path), 'launch_%s.log' % rid)
    ev = events(log)
    t_begin = next(t for t, k in ev if k == 'begin')
    rel = [(round(t - t_begin, 3), k) for t, k in ev if t >= t_begin and k != 'begin']
    s = g['gt_path_sampled']
    n = len(s)
    dur = g['t_result'] - g['t_send'] + 4.0
    dt = dur / n
    poses = [(i * dt, p[0], p[1], p[2]) for i, p in enumerate(s)]
    goal = g['goal']
    t_res = g['t_result'] - g['t_send']
    rx = [t for t, k in rel if k == 'goal_rx']
    npath = [t for t, k in rel if k == 'new_path']
    logged_fail = [t for t, k in rel if k == 'fail']
    reached = next((t for t, k in rel if k == 'reached'), None)
    hypA = replay(poses, sorted(rx[:1]), t_res)
    hypB = replay(poses, sorted(rx[:1] + npath), t_res)
    out = {'run_id': rid, 'scenario': d.get('scenario'), 'recoveries': g.get('recoveries'), 'time_to_goal': g.get('time_to_goal'),
           'gt_dt': round(dt, 4), 'logged_fail_s': logged_fail, 'reached_s': reached,
           'replay_A_fail_s': [round(x, 2) for x in hypA], 'replay_B_fail_s': [round(x, 2) for x in hypB],
           'controller_goals_s': rx, 'path_updates': len(npath), 'rate_warnings': sum(1 for _, k in rel if k == 'rate'),
           'plan_first_reversals': (g.get('plan_first') or {}).get('reversals'), 'plans_with_reversals': g.get('plans_with_reversals')}
    fails = []
    for tf in logged_fail:
        p = min(poses, key=lambda q: abs(q[0] - tf))
        dgoal = math.hypot(p[1] - goal[0], p[2] - goal[1])
        yerr = math.atan2(math.sin(p[3] - goal[2]), math.cos(p[3] - goal[2]))
        fails.append({'t': tf, 'gt_pose': [round(p[1], 3), round(p[2], 3), round(p[3], 3)],
                      'dist_to_goal': round(dgoal, 3), 'heading_err_to_goal': round(yerr, 3),
                      'window': window_stats(poses, tf - ALLOW, tf),
                      'disp_from_window_start': round(math.hypot(
                          p[1] - min(poses, key=lambda q: abs(q[0] - (tf - ALLOW)))[1],
                          p[2] - min(poses, key=lambda q: abs(q[0] - (tf - ALLOW)))[2]), 3)})
    out['failures'] = fails
    # heading trace near failure: yaw every 0.5 s in the 12 s before the failure
    out['yaw_trace'] = [[round(t, 1), round(x, 3), round(y, 3), round(yw, 3)] for t, x, y, yw in poses[::max(1, int(0.5 / dt))]]
    return out


def main():
    rows = []
    for p in sorted(glob.glob(os.path.join(T7, 't7_*.json'))) + sorted(glob.glob(os.path.join(T7, 'dev', 't7dev_*.json'))):
        r = analyse(p)
        if r:
            rows.append(r)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'recovery_analysis.json')
    with open(out, 'w') as f:
        json.dump(rows, f, indent=1)
    for r in rows:
        print('%-18s rec=%s logged=%s A=%s B=%s reached=%s upd=%d' % (r['run_id'], r['recoveries'], r['logged_fail_s'],
              r['replay_A_fail_s'], r['replay_B_fail_s'], r['reached_s'], r['path_updates']))
        for fl in r['failures']:
            print('    fail@%.2f dgoal=%.3f yawerr=%.3f win=%s' % (fl['t'], fl['dist_to_goal'], fl['heading_err_to_goal'], fl['window']))
    print('->', out)


if __name__ == '__main__':
    main()
