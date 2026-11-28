"""Task 10B.1 analysis: evaluates the criteria M, D, R, F, G, N, V of PREREGISTRATION.md on a session JSON.

Written while the session was running, before its data was inspected; the thresholds are those of the pre-registration.

  python3 results/task10b_1/tools/analyze.py results/task10b_1/run/t10b1_r01.json
"""

import json
import math
import os
import sys

import cv2
import numpy as np

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'analysis')
MOVING = 0.40


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def nearest(series, t):
    return min(series, key=lambda s: abs(s[0] - t))


def episodes(recs, state):
    eps, cur = [], None
    for x in recs:
        if x['state'] == state and cur is None:
            cur = [x['t'], x['t'], x['reasons']]
        elif x['state'] == state:
            cur[1] = x['t']
        elif cur is not None:
            eps.append(cur)
            cur = None
    if cur is not None:
        eps.append(cur)
    return eps


def gaps(stamps, a, b):
    s = sorted(t for t in stamps if a <= t <= b)
    g = [y - x for x, y in zip(s, s[1:])]
    return {'n': len(s), 'max_gap_s': max(g) if g else None, 'gaps_over_0.2s': sum(1 for x in g if x > 0.2)}


def gt_rate(gt, a, b):
    s = [x for x in gt if a <= x[0] <= b]
    if len(s) < 2:
        return None
    yaw = np.unwrap([x[3] for x in s])
    return float((yaw[-1] - yaw[0]) / (s[-1][0] - s[0][0]))


def onset(d, name, seg, win, odom, imu, gt, faulted):
    T_f, T_e, value = win
    sign = 1.0 if seg[2] > 0 else -1.0
    rep = {'fault': name, 'T_f': T_f, 'T_e': T_e, 'value': value}
    pre = [(t, w) for t, _, w, *_ in odom if T_f - 2.0 <= t <= T_f]
    wz = [sign * w for _, w in pre]
    gr = gt_rate(gt, T_f - 2.0, T_f)
    # observed continuous motion before onset: walk back from T_f while sign*wz >= MOVING
    allw = [(t, sign * w) for t, _, w, *_ in odom if t <= T_f]
    t_run = T_f
    for t, w in reversed(allw):
        if w < MOVING:
            break
        t_run = t
    rep['M'] = {'odom_samples_2s': len(pre), 'odom_min_signed': min(wz) if wz else None,
                'odom_mean_signed': float(np.mean(wz)) if wz else None, 'gt_yaw_rate_2s': gr,
                'continuous_motion_s_before_onset': T_f - t_run,
                'pass': bool(wz) and min(wz) >= MOVING and gr is not None and sign * gr >= MOVING}
    recs = sorted([x for x in d['diagnostics'] if x['topic'] == '/rar_fault/diagnostics'
                   and x['name'].endswith('yaw_rate_consistency')], key=lambda x: (x['t'], x['wall']))
    before = [x for x in recs if x['t'] <= T_f]
    first = next((x for x in recs if x['t'] > T_f and x['state'] == 'SUSPECT'), None)
    rep['D'] = {'state_before_onset': before[-1]['state'] if before else None,
                'first_suspect_stamp': first['t'] if first else None,
                'latency_s': first['t'] - T_f if first else None,
                'reasons': first['reasons'] if first else None,
                'residual_at_detection': f(first['residual']) if first else None}
    if first:
        o = nearest([(t, w) for t, _, w, *_ in odom], first['t'])
        rep['D']['odom_wz_at_detection'] = o[1]
        rep['D']['moving_at_detection'] = sign * o[1] >= MOVING
        rep['D']['pass'] = (rep['D']['state_before_onset'] == 'CONSISTENT' and rep['D']['latency_s'] <= 0.8
                            and 'RESIDUAL_EXCEEDS_TOLERANCE' in (first['reasons'] or '')
                            and rep['D']['moving_at_detection'] and abs(abs(f(first['residual'])) - 0.10) <= 0.02)
    else:
        rep['D']['pass'] = False
    rec = next((x for x in recs if x['t'] >= T_e and x['state'] == 'CONSISTENT'), None)
    rep['R'] = {'first_consistent_stamp': rec['t'] if rec else None, 'recovery_s': rec['t'] - T_e if rec else None}
    if rec:
        o = nearest([(t, w) for t, _, w, *_ in odom], rec['t'])
        rep['R']['odom_wz_at_recovery'] = o[1]
        rep['R']['moving_at_recovery'] = sign * o[1] >= MOVING
        rep['R']['pass'] = rep['R']['recovery_s'] <= 0.8 and rep['R']['moving_at_recovery']
    else:
        rep['R']['pass'] = False
    a, b = T_f - 2.0, T_e + 1.0
    rep['G'] = {'imu': gaps([t for t, *_ in imu], a, b), 'odom': gaps([t for t, *_ in odom], a, b)}
    rep['G']['inconclusive'] = bool(rep['G']['imu']['gaps_over_0.2s'] or rep['G']['odom']['gaps_over_0.2s'])
    # the residual trajectory around the onset (faulted stream), for the report
    rep['residual_series'] = [[x['t'], x['state'], f(x['residual'])] for x in recs if T_f - 0.3 <= x['t'] <= T_f + 1.2]
    return rep


def video_report(path, csv_path, clock_series):
    rep = {'path': path, 'exists': os.path.exists(path)}
    if not rep['exists']:
        return rep
    cap = cv2.VideoCapture(path)
    rep['opened'] = cap.isOpened()
    rep['size_bytes'] = os.path.getsize(path)
    rep['fps_nominal'] = cap.get(cv2.CAP_PROP_FPS)
    rep['width'], rep['height'] = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    n, prev, diffs, first, last = 0, None, [], None, None
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if first is None:
            first = fr
        last = fr
        if prev is not None and n % 5 == 0:
            diffs.append(float(np.abs(fr.astype(np.int16) - prev.astype(np.int16)).mean()))
        if n % 5 == 0:
            prev = fr
        n += 1
    rep['frames_decoded'] = n
    rep['duration_s'] = n / rep['fps_nominal'] if rep['fps_nominal'] else None
    rep['first_frame_std'] = float(first.std()) if first is not None else None
    rep['last_frame_std'] = float(last.std()) if last is not None else None
    rep['mean_abs_diff_between_sampled_frames'] = float(np.mean(diffs)) if diffs else None
    rows = [ln.strip().split(',') for ln in open(csv_path)][1:] if os.path.exists(csv_path) else []
    okrows = [(int(a), float(b)) for a, b, c in rows if c == '1']
    rep['frame_log_rows'], rep['frame_log_ok'] = len(rows), len(okrows)
    if len(okrows) > 1:
        w0, w1 = okrows[0][1], okrows[-1][1]
        rep['capture_wall_span_s'] = w1 - w0
        rep['effective_capture_fps'] = (len(okrows) - 1) / (w1 - w0)
        rep['playback_speed_vs_wall'] = rep['duration_s'] / (w1 - w0) if rep['duration_s'] else None
        cw, cs = zip(*clock_series)
        s0, s1 = float(np.interp(w0, cw, cs)), float(np.interp(w1, cw, cs))
        rep['sim_span_s'] = [s0, s1]
        rep['mean_rtf_during_capture'] = (s1 - s0) / (w1 - w0)
        rep['max_frame_interval_s'] = max(y[1] - x[1] for x, y in zip(okrows, okrows[1:]))
    rep['checks'] = {
        'decodes': bool(rep.get('opened')) and n > 0,
        'frame_count_ge_80pct': rep.get('capture_wall_span_s') is not None
        and n >= 0.8 * rep['capture_wall_span_s'] * rep['fps_nominal'],
        'first_last_not_uniform': bool(first is not None and first.std() > 5 and last.std() > 5),
        'frames_change': bool(diffs) and float(np.mean(diffs)) > 0.0}
    return rep


def nav_only_report(d):
    g = d.get('goal') or {}
    live = [x for x in d['diagnostics'] if x['topic'] == '/diagnostics' and x['name'].endswith('yaw_rate_consistency')]
    cs = [tuple(x) for x in d['raw']['clock_series']]
    fe = g.get('final_gt_vs_goal')
    rep = {'run_id': d['run_id'], 'nav_only': True, 'prereg_sha256': d['prereg_sha256'], 'error': d['error'],
           'recovered_before_goal': d.get('recovered_before_goal'), 'status': g.get('status'), 'goal': g.get('goal'),
           'start_gt': g.get('start_gt'), 'final_gt': g.get('final_gt'), 'final_gt_vs_goal_(m,rad)': fe,
           'time_to_result_sim_s': g.get('time_to_result'), 'rtf': g.get('rtf'), 'recoveries': g.get('recoveries'),
           'watchdog_timeouts_during_goal': (g.get('actuator') or {}).get('timeouts_during_goal'),
           'gt_path_length': g.get('gt_path_length'), 'scenario_checks': d.get('scenario_checks'),
           'live_suspect_records': sum(1 for x in live if x['state'] == 'SUSPECT'), 'live_records': len(live),
           'live_max_abs_residual': max((abs(f(x['residual'])) for x in live if f(x['residual']) is not None), default=None),
           'live_unavailable_episodes': episodes(live, 'UNAVAILABLE')}
    rep['pass'] = bool(g.get('status') == 'SUCCEEDED' and fe and fe[0] <= 0.15 and abs(fe[1]) <= 0.20
                       and not rep['watchdog_timeouts_during_goal'])
    rep['V'] = {k: video_report(c['mp4'], c['frames_csv'], [(x, y) for x, y in cs]) for k, c in d['captures'].items()
                if 'mp4' in c}
    rep['shutdown'] = {k: d.get(k) for k in ('demo_stop', 'demo_escalations', 'sim_stop', 'sim_gz_stop', 'sim_escalations',
                                            'leftover_gz_servers', 'new_world_files', 'gui_leftovers')}
    with open(os.path.join(OUT, d['run_id'] + '_analysis.json'), 'w') as fh:
        json.dump(rep, fh, indent=1, default=str)
    print(json.dumps({k: v for k, v in rep.items() if k not in ('scenario_checks',)}, indent=1, default=str)[:6000])
    return 0


def main(path):
    d = json.load(open(path))
    os.makedirs(OUT, exist_ok=True)
    w = d['windows_sim']
    if w is None:                                   # r02: Nav2 demonstration only, no fault windows
        return nav_only_report(d)
    imu = [(t, g, wall) for t, g, wall in d['raw']['imu']]
    odom = [tuple(x) for x in d['raw']['odom']]               # (stamp, vx, wz, wall, yaw)
    gt = d['raw']['gt']
    rep = {'run_id': d['run_id'], 'T_m': d['T_m'], 'windows_sim': w, 'prereg_sha256': d['prereg_sha256'],
           'error': d['error']}
    rep['onsets'] = [onset(d, 'IMU bias +0.10 rad/s (primary)', w['segment_a'], w['imu_bias'], odom, imu, gt, True),
                     onset(d, 'odometry offset -0.10 rad/s (secondary)', w['segment_b'], w['odom_bias'], odom, imu, gt, True)]
    live = sorted([x for x in d['diagnostics'] if x['topic'] == '/diagnostics' and x['name'].endswith('yaw_rate_consistency')],
                  key=lambda x: (x['t'], x['wall']))
    flt = sorted([x for x in d['diagnostics'] if x['topic'] == '/rar_fault/diagnostics'
                  and x['name'].endswith('yaw_rate_consistency')], key=lambda x: (x['t'], x['wall']))
    first_ok = next((x['t'] for x in live if x['state'] == 'CONSISTENT'), None)
    win_ok = [(w['imu_bias'][0], w['imu_bias'][1] + 1.0), (w['odom_bias'][0], w['odom_bias'][1] + 1.0)]
    outside = [e for e in episodes(flt, 'SUSPECT') if not any(a <= e[0] <= b for a, b in win_ok)]
    big = lambda recs, a, b: max((abs(f(x['residual'])) for x in recs if a <= x['t'] <= b and f(x['residual']) is not None),  # noqa: E731
                                 default=None)
    rep['F'] = {'live_records': len(live), 'live_suspect_records': sum(1 for x in live if x['state'] == 'SUSPECT'),
                'live_first_consistent': first_ok,
                'live_unavailable_after_first_consistent': episodes([x for x in live if first_ok and x['t'] >= first_ok],
                                                                    'UNAVAILABLE'),
                'live_max_abs_residual_segment_a': big(live, *w['segment_a'][:2]),
                'live_max_abs_residual_segment_b': big(live, *w['segment_b'][:2]),
                'live_max_abs_residual_all': big(live, 0, 1e9),
                'live_records_over_tolerance': [[x['t'], f(x['residual'])] for x in live
                                                if f(x['residual']) is not None and abs(f(x['residual'])) > 0.05],
                'faulted_suspect_episodes': episodes(flt, 'SUSPECT'),
                'faulted_suspect_outside_windows': outside,
                'faulted_unavailable_after_first_consistent': episodes([x for x in flt if first_ok and x['t'] >= first_ok],
                                                                       'UNAVAILABLE')}
    rep['F']['pass'] = rep['F']['live_suspect_records'] == 0 and not outside
    rep['G_overall'] = {'imu': gaps([t for t, *_ in imu], 0, 1e9), 'odom': gaps([t for t, *_ in odom], 0, 1e9)}
    g = d.get('goal') or {}
    rep['N'] = {'recovered_before_goal': d.get('recovered_before_goal'), 'status': g.get('status'),
                'goal': g.get('goal'), 'start_gt': g.get('start_gt'), 'final_gt': g.get('final_gt'),
                'final_gt_vs_goal_(m,rad)': g.get('final_gt_vs_goal'), 'time_to_result_sim_s': g.get('time_to_result'),
                'rtf': g.get('rtf'), 'recoveries': g.get('recoveries'),
                'watchdog_timeouts_during_goal': (g.get('actuator') or {}).get('timeouts_during_goal'),
                'gt_path_length': g.get('gt_path_length'), 'clearance_pillar': g.get('pillar_clearance'),
                'scenario_checks': d.get('scenario_checks')}
    fe = g.get('final_gt_vs_goal')
    rep['N']['pass'] = bool(g.get('status') == 'SUCCEEDED' and fe and fe[0] <= 0.15 and abs(fe[1]) <= 0.20
                            and not rep['N']['watchdog_timeouts_during_goal'])
    cs = [tuple(x) for x in d['raw']['clock_series']]
    rep['V'] = {k: video_report(c['mp4'], c['frames_csv'], [(a, b) for a, b in cs]) for k, c in d['captures'].items()
                if 'mp4' in c}
    rep['shutdown'] = {k: d.get(k) for k in ('demo_stop', 'demo_escalations', 'sim_stop', 'sim_gz_stop', 'sim_escalations',
                                            'leftover_gz_servers', 'new_world_files', 'gui_leftovers')}
    rep['cmd_routing'] = d.get('cmd_routing')
    with open(os.path.join(OUT, d['run_id'] + '_analysis.json'), 'w') as fh:
        json.dump(rep, fh, indent=1, default=str)
    print(json.dumps({k: rep[k] for k in ('onsets', 'F', 'N')}, indent=1, default=str)[:6000])
    print(json.dumps(rep['V'], indent=1, default=str)[:3000])
    print(json.dumps(rep['shutdown'], default=str))


if __name__ == '__main__':
    main(sys.argv[1])
