"""Task 8.2 §3: physical-stop analysis of the TS trials (BT timeout TS1, client cancel TS2) from the stored run JSONs.
  python3 results/task8_2/stop_analysis.py <run.json> [...] -> <run>_stop.json next to each, plus a printed table
Uses nav2_checks.stop_analysis / evaluate_stop (unit-tested in test_task8_2.py).
"""
import json
import os
import sys

from rar_sim_bringup import nav2_checks as nc


def main(paths):
    ok = True
    for p in paths:
        d = json.load(open(p))
        g = d.get('goal') or {}
        tl = g.get('stop_timeline')
        if not tl:
            print(p, 'no stop timeline')
            ok = False
            continue
        sa = nc.stop_analysis(tl, g.get('t_result_rx'))
        s8 = next((c['pass'] for c in d.get('stationary_checks', []) if c['id'] == 'S8'), False)
        checks = nc.evaluate_stop(sa, s8) if sa.get('t_halt') is not None else []
        out = {'run': d['run_id'], 'status': g.get('status'), 'timed_out_harness': g.get('timed_out'),
               't_send': g.get('t_send'), 't_cancel_sent': g.get('t_cancel_sent'), 'analysis': sa, 'checks': checks,
               'pass': bool(checks) and all(c['pass'] for c in checks),
               'events_after_send': [[round(e[0] - g['t_send'], 3), e[1], e[2]] for e in tl['events']]}
        json.dump(out, open(p[:-5] + '_stop.json', 'w'), indent=1)
        ok = ok and out['pass']
        print('%s status %s halt %.3f s after send (source %s; result - controller log %s s)' % (
            d['run_id'], g.get('status'), sa['t_halt'] - g['t_send'], sa.get('halt_source'),
            sa.get('result_minus_controller_log_s')))
        print('   speed at halt %s  stop after %s s  travel %s m  first zero %s' % (
            sa.get('gt_speed_at_halt'), sa.get('stop_after_halt_s'), sa.get('travel_after_halt_m'),
            sa.get('first_zero_after_halt_s')))
        for c in checks:
            print('   %s %s %s %s' % ('PASS' if c['pass'] else 'FAIL', c['id'], c['name'], c['value']))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
