"""Task 9: Stage 3 summary (C7 counts, Wilson 95 % intervals, C1 signature) from the stored probe JSONs."""
import glob, json, math, re, sys

def wilson(k, n, z=1.96):
    if n == 0:
        return (None, None)
    p = k / n; d = 1 + z * z / n; c = p + z * z / (2 * n); h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (max(0.0, round((c - h) / d, 3)), round((c + h) / d, 3))

def runs(pattern, arm=None):
    out = []
    for f in sorted(glob.glob(pattern)):
        d = json.load(open(f))
        if arm and d.get('arm') != arm:
            continue
        out.append(d)
    return out

def c1(d):
    """launch logged the gz exit after the harness SIGINT although the harness had declared gz exited"""
    L = [l for t, l in d['log_lines_during_stop']]
    i_s = next((i for i, l in enumerate(L) if 'user interrupted' in l), None)
    i_g = next((i for i, l in enumerate(L) if re.search(r'\[gz-\d+\]: process has', l)), None)
    return bool((d['gz_stop'] or {}).get('exited')) and i_s is not None and i_g is not None and i_g > i_s

base = sys.argv[1] if len(sys.argv) > 1 else 'stage3'
sets = [('M1 watchdog model, unchanged stop (m1a+m1b+ab control)',
         runs(base + '/m1/t9d_m1*.json') + runs(base + '/ab/t9d_ab_*.json', 'control')),
        ('M1 pause before stop (ab pause)', runs(base + '/ab/t9d_ab_*.json', 'pause')),
        ('M1 no-watchdog model (nowd)', runs(base + '/nowd/t9d_nowd_*.json')),
        ('M0 gz only, no robot (m0b, readiness unconfirmed)', runs(base + '/m0/t9d_m0b_*.json')),
        ('M2 nav2, fixed harness F1+F3, launch --debug (m2)', runs(base + '/m2/t9d_m2_*.json'))]
print('| Set | n | C7 (service ack, gz present 10 s later) | Wilson 95 % | any escalation | C1 signature | leftovers | new world files |')
print('|---|---|---|---|---|---|---|---|')
for name, R in sets:
    k = sum(1 for d in R if not (d['gz_stop'] or {}).get('exited'))
    esc = sum(1 for d in R if d['escalations'])
    print('| %s | %d | %d | %s | %d | %d | %d | %d |' % (name, len(R), k, wilson(k, len(R)), esc, sum(c1(d) for d in R),
          sum(len(d['partition_leftovers']) for d in R), sum(len(d['new_world_files']) for d in R)))
