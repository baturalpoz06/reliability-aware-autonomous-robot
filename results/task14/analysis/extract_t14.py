#!/usr/bin/env python3
"""Task 14: per-run extraction = Task 13 extract_v2 (frozen, imported unchanged) + attempt-level attribution evidence.

  python3 extract_t14.py <campaign_dir> <out.jsonl>

Adds per run: 'attempt_details' (from mission_events.jsonl: status, class, attribution reason, Nav2 error_code/msg,
safety interruptions per goal), 'progress_failures' (controller 'Failed to make progress' log lines after onset),
'abort_log' (bt_navigator/controller error lines within 1 s of each goal abort), 'clock_mode' and 'attribution'.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'task13', 'analysis'))
import extract_v2  # noqa: E402


def details(run_dir, rec):
    p = os.path.join(run_dir, 'mission_events.jsonl')
    att = {}
    if os.path.exists(p):
        for line in open(p):
            e = json.loads(line)
            la = e.get('last_attempt')
            if la and la.get('status') not in (None, 'pending', 'accepted'):
                att[la['id']] = la
    rec['attempt_details'] = [att[k] for k in sorted(att)]
    s = json.load(open(os.path.join(run_dir, 'series.json')))
    on = rec.get('onset_sim')
    rec['progress_failures'] = [round(m[0] - (on or 0), 2) for m in s.get('rosout') or []
                                if 'Failed to make progress' in m[3] and (on is None or m[0] >= on)]
    aborts = [g[1] for g in s.get('goals') or [] if g[3] == 6]
    rec['abort_log'] = [[round(m[0] - (on or 0), 2), m[1], m[3][:160]] for m in s.get('rosout') or []
                        if m[2] >= 40 and any(abs(m[0] - t) <= 1.0 for t in aborts)]
    rows = s.get('mission') or []
    kv = rows[-1][3] if rows else {}
    rec['clock_mode'], rec['attribution'] = kv.get('clock_mode'), kv.get('attribution')
    return rec


def main(cdir, out):
    rows = [json.loads(x) for x in open(os.path.join(cdir, 'checkpoint.jsonl')) if x.strip()]
    recs = []
    for r in rows:
        rd = os.path.join(cdir, 'runs', r['run_id'])
        rec = extract_v2.extract(rd, r)
        if not rec.get('missing_analysis'):
            rec = details(rd, rec)
        recs.append(rec)
    with open(out, 'w') as f:
        for r in recs:
            f.write(json.dumps(r, default=str) + '\n')
    return recs


if __name__ == '__main__':
    for r in main(sys.argv[1], sys.argv[2]):
        print(r['run_id'], r['class'], r.get('mission_state'), r.get('mission_reason'), 'att', r.get('attempts'),
              'codes', [(a.get('error_code'), a.get('attribution')) for a in r.get('attempt_details') or []],
              'pf', r.get('progress_failures'), 'cpu', r.get('cpu_cores') and round(r['cpu_cores'], 2),
              'unsafe', r.get('unsafe_events'), r.get('clock_mode'), r.get('attribution'))
