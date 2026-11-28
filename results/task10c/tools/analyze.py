"""Task 10C analysis (PREREGISTRATION.md): section A on a pause-session JSON, section B replays the Task 10B.1 /clock
receipt series through MonitorSet. Written before the session data was inspected.

  python3 results/task10c/tools/analyze.py A results/task10c/run/t10c_p01.json
  python3 results/task10c/tools/analyze.py B
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'analysis')
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
SENSORS = ('lidar', 'imu', 'odom')


def section_a(path):
    d = json.load(open(path))
    ev = {e['name']: e for e in d['events']}
    clock, diag = d['clock'], d['diagnostics']
    w_pause, w_resume = ev['pause_sent']['wall'], ev['resume_sent']['wall']
    # A1: last advancing /clock before the pause took effect (the clock value stops changing after it)
    adv = [i for i in range(1, len(clock)) if clock[i][1] != clock[i - 1][1]]
    frozen_i = max(i for i in adv if clock[i][0] < w_resume)
    a1_wall, frozen = clock[frozen_i][0], clock[frozen_i][1]
    resume_i = next(i for i in adv if clock[i][0] > a1_wall + 0.01)
    w_clock_resumed = clock[resume_i][0]
    during = [c for c in clock if a1_wall < c[0] < w_clock_resumed]
    st = lambda x, k: x['status'].get(k, {})                                  # noqa: E731
    a2 = next(x for x in diag if x['wall'] > w_pause - 1.0 and abs(x['t'] - frozen) < 1e-6)
    first_stall = next((x for x in diag if x['wall'] > a1_wall and st(x, 'sim_clock').get('state') == 'STALLED'), None)
    rep = {'run_id': d['run_id'], 'error': d['error'], 'frozen_clock_s': frozen, 'A1_wall': a1_wall, 'A2_wall': a2['wall'],
           'pause_sent_wall': w_pause, 'pause_reply_wall': ev['pause_reply']['wall'], 'resume_sent_wall': w_resume,
           'first_clock_advance_after_resume_wall': w_clock_resumed,
           'clock_msgs_while_frozen': len(during), 'clock_values_while_frozen': sorted({c[1] for c in during})[:5]}
    if first_stall is None:
        rep['E1'] = {'pass': False, 'detail': 'no STALLED record'}
        return rep, d
    lat1, lat2 = first_stall['wall'] - a1_wall, first_stall['wall'] - a2['wall']
    rep['E1'] = {'first_stalled_wall': first_stall['wall'], 'latency_from_A1_s': lat1, 'latency_from_A2_s': lat2,
                 'level': st(first_stall, 'sim_clock').get('level'), 'reasons': st(first_stall, 'sim_clock').get('reasons'),
                 'pass': 0.45 <= lat1 <= 0.80 and st(first_stall, 'sim_clock').get('level') == 2}
    win = [x for x in diag if first_stall['wall'] <= x['wall'] <= w_clock_resumed]
    after01 = [x for x in win if x['wall'] >= first_stall['wall'] + 0.1]
    ok_all = all(st(x, n).get('state') != 'HEALTHY' for x in win for n in SENSORS) and \
        all(st(x, 'yaw_rate_consistency').get('state') != 'CONSISTENT' for x in win)
    ok_reason = all(all(st(x, n).get('state') == 'UNKNOWN' and st(x, n).get('reasons') == 'CLOCK_STALLED' for n in SENSORS)
                    and st(x, 'yaw_rate_consistency').get('state') == 'UNAVAILABLE'
                    and st(x, 'yaw_rate_consistency').get('reasons', '').startswith('CLOCK_STALLED') for x in after01
                    if x['wall'] < w_resume)
    first_full = next((x['wall'] for x in win if all(st(x, n).get('reasons') == 'CLOCK_STALLED' for n in SENSORS)
                       and st(x, 'yaw_rate_consistency').get('reasons', '').startswith('CLOCK_STALLED')), None)
    rep['E2'] = {'records_stall_to_resume': len(win), 'no_healthy_no_consistent': ok_all,
                 'all_clock_stalled_after_0.1s': ok_reason,
                 'first_full_stall_record_after_first_stalled_s': None if first_full is None else first_full - first_stall['wall'],
                 'pass': ok_all and ok_reason}
    paused = [x for x in diag if w_pause + 0.0 <= x['wall'] <= w_resume and x['wall'] > a1_wall]
    rep['E3'] = {'arrays_during_pause': len(paused), 'distinct_stamps': sorted({x['t'] for x in paused})[:3],
                 'pause_wall_s': w_resume - max(w_pause, a1_wall),
                 'pass': len(paused) >= 60 and len({x['t'] for x in paused}) == 1}
    # E4: resume
    run_again = next((x for x in diag if x['wall'] > w_clock_resumed and st(x, 'sim_clock').get('state') == 'RUNNING'), None)
    rep['E4'] = {'sim_clock_running_after_s': None if run_again is None else run_again['wall'] - w_clock_resumed}
    last_before = [x for x in diag if x['wall'] <= w_clock_resumed][-1]
    fresh = {}
    for n in SENSORS:
        fh = next((x for x in diag if x['wall'] > w_clock_resumed and st(x, n).get('state') == 'HEALTHY'), None)
        fresh[n] = None if fh is None else {
            'after_s': fh['wall'] - w_clock_resumed, 'stamp_after_resume_s': fh['t'] - frozen,
            'valid_increase': int(st(fh, n)['valid']) - int(st(last_before, n)['valid']),
            'states_before_healthy': sorted({st(x, n).get('reasons') for x in diag
                                             if w_clock_resumed < x['wall'] < fh['wall']})}
    rep['E4']['first_healthy'] = fresh
    cons = next((x for x in diag if x['wall'] > w_clock_resumed and st(x, 'yaw_rate_consistency').get('state') == 'CONSISTENT'),
                None)
    rep['E4']['consistent_after_wall_s'] = None if cons is None else cons['wall'] - w_clock_resumed
    rep['E4']['consistent_after_sim_s'] = None if cons is None else cons['t'] - frozen
    rep['E4']['pass'] = bool(run_again and run_again['wall'] - w_clock_resumed <= 0.3
                             and all(v and v['valid_increase'] >= 2 for v in fresh.values())
                             and cons and cons['wall'] - w_clock_resumed <= 2.0 and cons['t'] - frozen >= 0.5)
    # E5: no false stall, no SUSPECT
    stalled = [x for x in diag if st(x, 'sim_clock').get('state') == 'STALLED']
    outside = [x['wall'] for x in stalled if not (a1_wall <= x['wall'] <= w_resume + 0.3)]
    suspect = [x['wall'] for x in diag if st(x, 'yaw_rate_consistency').get('state') == 'SUSPECT']
    rep['E5'] = {'stalled_records': len(stalled), 'stalled_outside_window': outside, 'suspect_records': len(suspect),
                 'stall_count_end': st(diag[-1], 'sim_clock').get('stall_count'),
                 'pass': not outside and not suspect}
    # reported: HEALTHY / CONSISTENT on frozen evidence before detection
    pre = [x for x in diag if a1_wall < x['wall'] < first_stall['wall']]
    rep['frozen_evidence_window'] = {
        'records': len(pre),
        'last_healthy_after_A1_s': max((x['wall'] - a1_wall for x in pre if all(st(x, n).get('state') == 'HEALTHY'
                                                                                 for n in SENSORS)), default=None),
        'last_consistent_after_A1_s': max((x['wall'] - a1_wall for x in pre
                                           if st(x, 'yaw_rate_consistency').get('state') == 'CONSISTENT'), default=None)}
    rep['shutdown'] = {k: d.get(k) for k in ('monitor_stop', 'sim_stop', 'sim_gz_stop', 'sim_escalations',
                                            'leftover_gz_servers', 'new_world_files')}
    rep['gz_replies'] = {k: ev[k].get('reply') for k in ('pause_reply', 'resume_reply')}
    return rep, d


def section_b():
    sys.path.insert(0, os.path.join(ROOT, 'src', 'rar_sim_bringup'))
    from rar_sim_bringup import sensor_health as sh
    import numpy as np
    out = {}
    recorder_blocks = {'t10b1_r01': (11184.6, 11186.1), 't10b1_r02': (11399.5, 11401.8)}
    for run in ('t10b1_r01', 't10b1_r02'):
        d = json.load(open(os.path.join(ROOT, 'results', 'task10b_1', 'run', run + '.json')))
        cs = np.array(d['raw']['clock_series'])
        ms = sh.MonitorSet(sh.default_configs())
        w, i, eps, cur = cs[0, 0], 0, [], None
        while w <= cs[-1, 0]:
            while i + 1 < len(cs) and cs[i + 1, 0] <= w:
                i += 1
            _, stalled = ms.evaluate(float(cs[i, 1]), wall_now=float(w))
            if stalled and cur is None:
                cur = [float(w), None]
            elif not stalled and cur is not None:
                cur[1] = float(w)
                eps.append(cur)
                cur = None
            w += 0.05
        if cur is not None:
            eps.append(cur)
        a, b = recorder_blocks[run]
        out[run] = {'wall_span_s': float(cs[-1, 0] - cs[0, 0]), 'episodes': [[round(x, 2), y and round(y, 2)] for x, y in eps],
                    'episodes_outside_recorder_blocks': [[round(x, 2), y and round(y, 2)] for x, y in eps
                                                         if not (a - 0.1 <= x <= b + 0.1)]}
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    if sys.argv[1] == 'A':
        rep, d = section_a(sys.argv[2])
        fn = os.path.join(OUT, d['run_id'] + '_analysis.json')
    else:
        rep = section_b()
        fn = os.path.join(OUT, 'replay_task10b1_clock.json')
    with open(fn, 'w') as f:
        json.dump(rep, f, indent=1, default=str)
    print(json.dumps(rep, indent=1, default=str))


if __name__ == '__main__':
    main()
