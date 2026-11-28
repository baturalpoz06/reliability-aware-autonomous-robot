#!/usr/bin/env python3
"""Task 12E stage 1: evidence audit and per-run extraction (read-only over the sealed campaign).

Outputs (results/task12e/): audit.json, runs.jsonl, reanalysis_R3_M1_P_r02_DIAGNOSTIC.json.

Per-run metrics come from the sealed analysis.json (frozen analyzer, src 64daa024...). Metrics the frozen analyzer does
not produce are derived here from the sealed result.json/series.json and labelled as derived:
  - detection latency from the relay's confirmed fault edge (design §4.3 definition) in addition to the frozen
    gate-write-based value;
  - recovery to NORMAL after each confirmed clearance edge (P);
  - K1: kill_sent -> first limiter DECISION_STALE status;
  - resources over the mission window.
"""
import math
import os
import statistics as st

import common as C

bc, bcamp, nc, provenance = C.import_frozen()


def first(seq, pred):
    return next((x for x in seq if pred(x)), None)


def relay_edges(res):
    rc = (res.get('relay_counts') or {}).get('stream_relay_counts.json') or {}
    return sorted(rc.get('edges') or [], key=lambda e: e['mono'])


def fault_edges(res):
    """[(fault_on_mono, clear_mono or None, mode)] from the relay's confirmed edges."""
    out, cur = [], None
    for e in relay_edges(res):
        if e['mode'] != 'pass' and cur is None:
            cur = [e['mono'], None, e['mode']]
        elif e['mode'] == 'pass' and cur is not None:
            cur[1] = e['mono']
            out.append(tuple(cur))
            cur = None
    if cur is not None:
        out.append(tuple(cur))
    return out


def resources(res, t0, t1):
    rs = [r for r in res.get('resources') or [] if r.get('wall') is not None]
    win = [r for r in rs if t0 <= r['wall'] <= t1] if t0 is not None and t1 is not None else []
    out = {'n_samples': len(rs), 'n_mission_samples': len(win)}
    if rs:
        out['rss_peak_mib'] = max(r['rss_mib'] for r in rs)
        out['mem_avail_min_mib'] = min(r['mem_available_mib'] for r in rs)
        out['mem_avail_first_plus_rss_mib'] = rs[0]['mem_available_mib'] + rs[0]['rss_mib']
        out['procs_max'] = max(r['procs'] for r in rs)
    if len(win) >= 2:
        a, b = win[0], win[-1]
        out['rss_median_mib'] = st.median(r['rss_mib'] for r in win)
        out['load1_median'] = st.median(r['load1'] for r in win)
        dw, ds = b['wall'] - a['wall'], (b['sim'] - a['sim']) if a.get('sim') is not None else None
        out['cpu_cores_wall'] = (b['cpu_s'] - a['cpu_s']) / dw if dw > 0 else None
        out['cpu_s_per_sim_s'] = (b['cpu_s'] - a['cpu_s']) / ds if ds else None
    return out


def derived(res, series, a):
    sc, arm = res['spec']['scenario'], res['spec']['arm']
    dec = series.get('decision') or []
    lim = series.get('limiter') or []
    edges = fault_edges(res)
    d = {'fault_edges_mono': edges}
    if arm == 'proposed' and edges and sc != 'K1':
        want = 'DEGRADED' if sc == 'R6' else 'STOP_REQUIRED'
        on = edges[0][0]
        x = first(dec, lambda r: r[0] >= on and r[2] in (want, 'STOP_REQUIRED'))
        d['detect_latency_confirmed_wall_s'] = None if x is None else x[0] - on
        d['detect_state'] = None if x is None else x[2]
        y = first(dec, lambda r: r[0] >= on and r[2] != 'NORMAL')
        d['first_non_normal_latency_wall_s'] = None if y is None else y[0] - on
        d['first_non_normal_state'] = None if y is None else y[2]
        d['gate_to_confirmed_edge_wall_s'] = on - res['onset_wall'] if res.get('onset_wall') else None
        last_dec = dec[-1][0] if dec else None
        rec = []
        for i, (fo, fc, _) in enumerate(edges):
            if fc is None:
                rec.append({'window': i, 'cleared': False})
                continue
            nxt = edges[i + 1][0] if i + 1 < len(edges) else math.inf
            z = first(dec, lambda r: fc <= r[0] < nxt and r[2] == 'NORMAL')
            rec.append({'window': i, 'cleared': True, 'normal_after_clear_wall_s': None if z is None else z[0] - fc,
                        'censored': z is None, 'censor_at_wall_s': None if z is not None else
                        (min(nxt, last_dec) - fc if last_dec is not None else None)})
        d['normal_recovery'] = rec
    if sc == 'K1':
        k = first(res.get('events') or [], lambda e: e['name'] == 'kill_sent')
        if k:
            z = first(lim, lambda r: r[0] >= k['wall'] and r[2] != 'OK')
            d['k1_limiter_stale_latency_wall_s'] = None if z is None else z[0] - k['wall']
            d['k1_limiter_state'] = None if z is None else z[2]
    g = res.get('goal') or {}
    f = a.get('fault') or {}
    if a.get('fault_windows_actual'):
        clear0 = a['fault_windows_actual'][0][1]
        d['goal_active_at_first_clear'] = (clear0 is not None and g.get('result_sim') is not None
                                           and g['result_sim'] > clear0)
        if f.get('recovery_censored') is not None:
            d['recovery_censor_reason'] = (None if not f.get('recovery_censored') else
                                           ('goal ended before clearance' if not d['goal_active_at_first_clear']
                                            else 'no resume before observation end'))
    d['mission_sim_s'] = (g['result_sim'] - g['accepted_sim']) if g.get('result_sim') and g.get('accepted_sim') else None
    d['resources'] = resources(res, g.get('accepted_wall'), g.get('result_wall'))
    d['pre_clock_rx_rows'] = {k: sum(1 for r in v if r[0] is None) for k, v in (series.get('rx') or {}).items()}
    return d


def strip_floats(o, nd=9):
    if isinstance(o, float):
        return round(o, nd)
    if isinstance(o, dict):
        return {k: strip_floats(v, nd) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [strip_floats(v, nd) for v in o]
    return o


def main():
    plan = C.load_json(os.path.join(C.CAMPAIGN, 'plan.json'))
    state = C.load_json(os.path.join(C.CAMPAIGN, 'state.json'))
    ckpt = C.load_jsonl(os.path.join(C.CAMPAIGN, 'checkpoint.jsonl'))
    frozen = C.load_json(C.FROZEN)
    import hashlib
    occ = nc.OccupancyMap(C.MAP_YAML).occupied_points()

    audit = {'plan_sha_recorded': plan['sha256'], 'plan_sha_recomputed': bcamp.plan_sha(plan['runs']),
             'plan_sha_frozen': frozen['plan_sha256'], 'plan_runs': len(plan['runs']), 'matrix': plan['matrix'],
             'state': state, 'checkpoint_rows': len(ckpt),
             'frozen_file_mismatches': [p for p, h in frozen['files'].items() if hashlib.sha256(
                 open(os.path.join(C.REPO, p), 'rb').read()).hexdigest() != h],
             'working_tree_identity': provenance.source_identity(), 'runs': [], 'problems': []}
    ck = {r['run_id']: r for r in ckpt}
    if [r['order'] for r in ckpt] != list(range(len(ckpt))):
        audit['problems'].append('checkpoint orders not 0..n-1 in sequence')
    dirs = sorted(os.listdir(C.RUNS))
    audit['run_dirs'] = len(dirs)
    planned = {p['run_id'] for p in plan['runs']}
    audit['run_dirs_not_in_plan'] = sorted(set(dirs) - planned)
    versions, plugins, prev_end = set(), set(), None
    out = []
    for p in plan['runs']:
        rid = p['run_id']
        rd = os.path.join(C.RUNS, rid)
        row = ck.get(rid)
        man_ok, man_probs = bc.verify_manifest(rd)
        res = C.load_json(os.path.join(rd, 'result.json'))
        series = C.load_json(os.path.join(rd, 'series.json'))
        ap = os.path.join(rd, 'analysis.json')
        a_sealed = C.load_json(ap) if os.path.exists(ap) else None
        spec = res['spec']
        src = res['source']
        versions.add(tuple(res.get('versions') or []))
        plugins.add(src.get('watchdog_plugin_sha256'))
        # reproduce the frozen analysis in memory (read-only); for the crashed run use pre-clock-filtered rx
        repro, repro_err = None, None
        try:
            repro = bc.analyze(res, series, occ)
        except Exception as e:  # noqa: BLE001
            repro_err = '%s: %s' % (type(e).__name__, e)
        a_diag = None
        if a_sealed is None:
            s2 = dict(series)
            s2['rx'] = {k: [r for r in v if r[0] is not None] for k, v in (series.get('rx') or {}).items()}
            a_diag = bc.analyze(res, s2, occ)
            C.dump(os.path.join(C.OUT, 'reanalysis_%s_DIAGNOSTIC.json' % rid),
                   {'note': 'DIAGNOSTIC ONLY. Frozen benchmark_core.analyze on the sealed evidence with the pre-/clock '
                            'reception rows (sim stamp None) removed from series.rx; not part of the registered '
                            'primary dataset. Sealed run directory unchanged.', 'analysis': a_diag})
        ev = res.get('events') or []
        t_start = res.get('started_epoch')
        a = a_sealed if a_sealed is not None else a_diag
        chk = {
            'order': p['order'], 'run_id': rid, 'checkpoint_row': row is not None,
            'checkpoint_order_match': row is not None and row['order'] == p['order'],
            'class': row['class'] if row else None, 'manifest_ok': man_ok, 'manifest_problems': man_probs[:3],
            'spec_match': all(spec.get(k) == p[k] for k in ('scenario', 'mission', 'arm', 'rep', 'run_id', 'seed')),
            'domain_match': res.get('domain_id') == p['domain_id'],
            'src_ok': src.get('src_fingerprint') == C.EXPECTED_SRC, 'git_head': src.get('git_head'),
            'evidence_status': res.get('evidence_status'), 'failures': res.get('failures'),
            'cleanup_ok': (res.get('cleanup') or {}).get('ok'), 'escalations': res.get('escalations'),
            'analysis_sealed': a_sealed is not None, 'analysis_error': res.get('analysis_error'),
            'graph_checks_all_true': all((res.get('graph_checks') or {}).values()) and bool(res.get('graph_checks')),
            'reanalysis_matches_sealed': (None if a_sealed is None or repro is None else
                                          strip_floats(repro) == strip_floats(a_sealed)),
            'reanalysis_error': repro_err, 'preexisting_gz': res.get('preexisting_gz'),
            'started_epoch': t_start, 'ended_wall_s': res.get('ended_wall_s'),
        }
        if prev_end is not None and t_start is not None and t_start < prev_end:
            chk['overlaps_previous'] = True
            audit['problems'].append('%s starts before previous run ended' % rid)
        if t_start is not None and res.get('ended_wall_s') is not None:
            prev_end = t_start + res['ended_wall_s'] - 5.0   # ended_wall_s is from launch; 5 s slack for pre-launch
        for k in ('checkpoint_row', 'checkpoint_order_match', 'manifest_ok', 'spec_match', 'domain_match', 'src_ok'):
            if not chk[k]:
                audit['problems'].append('%s: %s false' % (rid, k))
        audit['runs'].append(chk)
        rec = {'order': p['order'], 'block': p['block'], 'run_id': rid, 'scenario': p['scenario'],
               'mission': p['mission'], 'arm': p['arm'], 'rep': p['rep'], 'domain_id': p['domain_id'],
               'segment': 0 if p['order'] < C.SEGMENT_BOUNDARY_ORDER else 1, 'class': chk['class'],
               'valid': chk['class'] == 'valid', 'wall_s': row['wall_s'] if row else None,
               'analysis_source': 'sealed' if a_sealed is not None else 'DIAGNOSTIC_reanalysis',
               'started_epoch': t_start, 'events': {e['name']: e.get('wall') for e in ev}}
        if a is not None:
            for k in ('status', 'success', 'completion_time_s', 'path_length_m', 'onset_sim', 'pre_fault_failure',
                      'observation_end_sim', 'fault_windows_actual', 'fault_ended_before_schedule', 'masking_ok',
                      'fault_confirmed', 'detection_latency_wall_s', 'detected_state', 'watchdog_timeouts',
                      'cm_interventions', 'rtf', 'schedule_deviation'):
                rec[k] = a.get(k)
            rec['clearance'] = a.get('clearance')
            rec['fault'] = a.get('fault')
            rec['stops'] = a.get('stops')
        rec['derived'] = derived(res, series, a or {})
        out.append(rec)
    audit['versions_distinct'] = [list(v) for v in versions]
    audit['watchdog_plugin_distinct'] = sorted(x for x in plugins if x)
    audit['class_counts'] = {}
    for r in out:
        audit['class_counts'][r['class']] = audit['class_counts'].get(r['class'], 0) + 1
    audit['reanalysis_mismatches'] = [c['run_id'] for c in audit['runs'] if c['reanalysis_matches_sealed'] is False]
    audit['reanalysis_errors'] = {c['run_id']: c['reanalysis_error'] for c in audit['runs'] if c['reanalysis_error']}
    audit['pre_clock_rx_runs'] = {r['run_id']: r['derived']['pre_clock_rx_rows'] for r in out
                                  if any(r['derived']['pre_clock_rx_rows'].values())}
    audit['cleanup_not_ok'] = [c['run_id'] for c in audit['runs'] if not c['cleanup_ok']]
    audit['escalations'] = {c['run_id']: c['escalations'] for c in audit['runs'] if c['escalations']}
    audit['nonempty_failures'] = {c['run_id']: c['failures'] for c in audit['runs'] if c['failures']}
    audit['preexisting_gz'] = {c['run_id']: c['preexisting_gz'] for c in audit['runs'] if c['preexisting_gz']}
    C.dump(os.path.join(C.OUT, 'audit.json'), audit)
    with open(os.path.join(C.OUT, 'runs.jsonl'), 'w') as f:
        for r in out:
            f.write(C.json.dumps(r, default=str) + '\n')
    print('runs', len(out), 'classes', audit['class_counts'], 'problems', audit['problems'][:10])
    print('reanalysis mismatches', audit['reanalysis_mismatches'], 'errors', audit['reanalysis_errors'])
    print('pre-clock rx', audit['pre_clock_rx_runs'])
    print('cleanup not ok', audit['cleanup_not_ok'], 'escalations', list(audit['escalations']),
          'failures', audit['nonempty_failures'], 'preexisting gz', audit['preexisting_gz'])
    print('versions', len(versions), 'plugins', audit['watchdog_plugin_distinct'])
    print('plan sha', audit['plan_sha_recorded'] == audit['plan_sha_recomputed'] == audit['plan_sha_frozen'] ==
          C.EXPECTED_PLAN, 'frozen mismatches', audit['frozen_file_mismatches'])


if __name__ == '__main__':
    main()
