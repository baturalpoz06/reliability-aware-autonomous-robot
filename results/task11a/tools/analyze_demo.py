"""Task 11A demonstration analysis D1-D4 (PREREGISTRATION.md section D). Written before the session data was inspected.

  python3 results/task11a/tools/analyze_demo.py results/task11a/run/t11a_d01.json
"""

import bisect
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WINDOWS = [('lidar_drop', 25.0, 27.0, 'STOP_REQUIRED', 'lidar', 1.0),
           ('imu_bias', 33.0, 37.0, 'DEGRADED', 'yaw_rate_consistency', 1.2),
           ('odom_corrupt', 43.0, 44.0, 'STOP_REQUIRED', 'odom', 0.4)]


def decisions(d, topic):
    out = []
    for r in d['records'][topic]:
        s = r['status'].get('rar_supervisor: decision')
        if s:
            out.append((r['wall'], s['state'], s.get('reasons', ''), s.get('triggers', '').split(','), s))
    return out


def main(path):
    d = json.load(open(path))
    ev = {e['name']: e for e in d['events']}
    clock = d['clock']
    cw, cs = [c[0] for c in clock], [c[1] for c in clock]

    def wall_at_sim(s):
        i = next(i for i in range(len(cs)) if cs[i] >= s)
        return cw[i]
    adv = [i for i in range(1, len(clock)) if cs[i] != cs[i - 1]]
    w_resume_req = ev['resume_sent']['wall']
    a1 = cw[max(i for i in adv if cw[i] < w_resume_req)]
    resumed = cw[next(i for i in adv if cw[i] > a1 + 0.01)]
    rep = {'run_id': d['run_id'], 'error': d['error'], 'A1_wall': a1, 'first_clock_change_after_resume_wall': resumed,
           'pause_s': resumed - a1}

    def pause_part(dec, first_normal):
        before = [x for x in dec if first_normal <= x[0] < a1]
        stop = next((x for x in dec if x[0] >= a1 and x[1] == 'STOP_REQUIRED'), None)
        normal_again = next((x for x in dec if x[0] > resumed and x[1] == 'NORMAL'), None)
        held = [x[1] for x in dec if stop and stop[0] <= x[0] < resumed]
        return {'stop_after_A1_s': stop and stop[0] - a1, 'stop_reasons': stop and stop[2],
                'stop_held_until_resume': bool(held) and all(s == 'STOP_REQUIRED' for s in held),
                'normal_after_resume_s': normal_again and normal_again[0] - resumed,
                'pause_pass': bool(stop and stop[0] - a1 <= 0.8 and normal_again
                                   and 2.0 <= normal_again[0] - resumed <= 5.0)}, before
    live = decisions(d, '/rar_supervisor/diagnostics')
    fn = next((x[0] for x in live if x[1] == 'NORMAL'), None)
    lp, before = pause_part(live, fn)
    lp['first_normal_wall'] = fn
    lp['non_normal_before_pause'] = [(round(x[0], 3), x[1], x[2]) for x in before if x[1] != 'NORMAL']
    lp['states_seen'] = sorted({x[1] for x in live})
    lp['pass'] = fn is not None and not lp['non_normal_before_pause'] and lp['pause_pass']
    rep['D1_live'] = lp
    fd = decisions(d, '/rar_fault/supervisor')
    ffn = next((x[0] for x in fd if x[1] == 'NORMAL'), None)
    win = []
    for name, s0, s1, state, trig, bound in WINDOWS:
        w0, w1 = wall_at_sim(s0), wall_at_sim(s1)
        hit = next((x for x in fd if x[0] >= w0 and x[1] == state and trig in x[3]), None)
        normal_after = next((x for x in fd if x[0] >= w1 and x[1] == 'NORMAL'), None)
        rp = any(x[1] == 'RECOVERY_PENDING' for x in fd if w0 <= x[0] <= (normal_after[0] if normal_after else 1e18))
        inside_normal = [round(x[0] - w0, 3) for x in fd if w0 + bound <= x[0] <= w1 and x[1] == 'NORMAL']
        normal_before_window = any(x[1] == 'NORMAL' for x in fd if w0 - 1.0 <= x[0] < w0)
        e = {'window': name, 'sim': [s0, s1], 'wall': [w0, w1], 'latency_s': hit and hit[0] - w0,
             'reasons': hit and hit[2], 'normal_after_end_s': normal_after and normal_after[0] - w1,
             'recovery_pending_seen': rp, 'normal_inside_window_D3': inside_normal,
             'normal_just_before_window': normal_before_window}
        e['pass'] = bool(hit and hit[0] - w0 <= bound and normal_after and normal_after[0] - w1 <= 5.0 and rp)
        win.append(e)
    fp, _ = pause_part(fd, ffn)
    rep['D2_faulted'] = {'first_normal_wall': ffn, 'windows': win, 'pause': fp,
                         'pass': all(e['pass'] for e in win) and fp['pause_pass']}
    rep['D3_pass'] = all(not e['normal_inside_window_D3'] for e in win)
    pubs = d.get('supervisor_node_publishers', {})
    allowed = {'rar_safety_supervisor': {'/rar_supervisor/diagnostics', '/rosout', '/parameter_events'},
               'rar_safety_supervisor_faulted': {'/rar_fault/supervisor', '/rosout', '/parameter_events'}}
    rep['D4'] = {'supervisor_publishers': pubs,
                 'cmd_vel_publishers_before': d['graph_before_supervisors'].get('/cmd_vel'),
                 'cmd_vel_publishers_with': d['graph_with_supervisors'].get('/cmd_vel'),
                 'pass': bool(pubs) and all(set(pubs.get(n, ['MISSING'])) <= allowed[n] for n in allowed)
                 and d['graph_before_supervisors'].get('/cmd_vel') == d['graph_with_supervisors'].get('/cmd_vel')}
    rep['transitions_live'] = [(round(x[0], 3), x[1], x[2]) for i, x in enumerate(live) if i == 0 or x[1] != live[i - 1][1]]
    rep['transitions_faulted'] = [(round(x[0], 3), x[1], x[2]) for i, x in enumerate(fd) if i == 0 or x[1] != fd[i - 1][1]]
    rep['shutdown'] = {k: d.get(k) for k in ('stop', 'sim_gz_stop', 'sim_escalations', 'leftover_gz_servers',
                                            'new_world_files')}
    out = os.path.join(HERE, '..', 'analysis')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, d['run_id'] + '_analysis.json'), 'w') as f:
        json.dump(rep, f, indent=1, default=str)
    print(json.dumps(rep, indent=1, default=str))


if __name__ == '__main__':
    main(sys.argv[1])
