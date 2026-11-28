#!/usr/bin/env python3
"""Offline deterministic analyzer for the preregistered Task 11B.1 motion trials.

Frozen criteria: results/task11b_1/PREREGISTRATION.md (A1-A5, B1-B3 and common rules).

Revision r3 (26 November 2026) of the frozen scorer (SHA-256 f5e18db4...af724f4, which produced every earlier verdict;
those verdicts stand). Thresholds P and analysis choices C are unchanged. Only:
  * A5 pairing is causal: a Collision Monitor output is never compared with a limiter sample received after it. The
    frozen scorer used latest_wall('limited', t_cm + align_tol), i.e. up to 0.01 s into the future; during the a06
    restoration ramp that paired CM 0.050 with the next limiter sample 0.075 and counted a "reduction" 0.9 s before
    the reported CM action. Now an output counts as reduced only when it is below EVERY limiter sample that could
    explain it: those received in the preceding C['pair_max_age_wall'] (0.20 s, the existing pairing age) and, for
    receipt reordering, within P['align_tol'] after it. A later sample can only excuse a reduction, never create one.
    An output with no limiter sample in the preceding 0.20 s is unpaired (counted, never scored).
  * A1 tracks the targeted no-fault segments 'rotation_normal' / 'forward_normal' when present (r3 harness targeted
    mode), otherwise the original 'rotation_imu_fault' / 'forward_odom_fault' segments, with the same window rule.

    python3 enforcement_analysis.py RUN_DIR            # full JSON report (summary first)
    python3 enforcement_analysis.py RUN_DIR --compact  # chief summary only
    python3 enforcement_analysis.py --smoke            # deterministic synthetic self-check, no files

Reads RUN_DIR/result.json and RUN_DIR/series.json. It never writes files. Output goes to stdout
only, so a copy exists only when the caller redirects it. No ROS, network or clock use.

Clock rules: wall (monotonic receipt) for supervisor/limiter latencies, process events and command
ramps; simulated time for watchdog expiry, physical motion, rest and guarded command. Joins between
the two use clock_series and carry their sample-spacing uncertainty. Observed latencies above a limit
whose sample-spacing lower bound is still within the limit are NOT EVALUABLE (borderline), never PASS.
"""

import argparse
import bisect
import copy
import json
import math
import os
import sys

PASS, FAIL, NE = 'PASS', 'FAIL', 'NOT EVALUABLE'
EPS = 1e-6

# Frozen thresholds from the preregistration.
P = dict(
    normal_v_cap=0.15, normal_w_cap=0.50, target_v=0.10, target_w=0.50,
    track_v_tol=0.02, track_w_tol=0.05,
    deg_v_cap=0.075, deg_w_cap=0.25, deg_yaw=0.25, deg_yaw_tol=0.05, deg_settle=0.5,
    move_v=0.03, move_w=0.08, move_hold=0.25,
    rest_v=0.01, rest_w=0.02, rest_hold=0.25,
    gt_win_min=0.20, gt_win_max=0.25,
    a3_limiter_wall=0.10, a3_guard_sim=0.30, a3_rest_sim=1.0,
    acc_v=0.50, acc_w=1.00, interval_max=0.05, align_tol=0.01, round_allow=0.003,
    cm_clear_min=0.05, cm_guard=0.03,
    b1_stop_wall=0.8, b1_limiter_wall=0.10, b1_rest_wall=1.5,
    b2_limiter_wall=0.6, b2_guard_sim=1.0, b2_rest_sim=1.0,
    b3_timeout_sim=0.5, b3_rest_sim=1.0,
)
# Analysis choices that the preregistration leaves open; reported in every output.
C = dict(gt_fresh_sim=0.10, steady_settle_sim=1.0, grid_sim=0.05, demand_v=0.01, demand_w=0.02,
         min_steady_points=5, steady_cmd_tol=0.005, clean_margin_wall=1.0, stable_eq=1e-4,
         pair_max_age_wall=0.20, cm_join_sim=0.20, b3_input_active_wall=0.5)

TWIST = ('nav', 'smoothed', 'limited', 'cmd_vel')
STATUS = ('monitor', 'decision', 'limiter')
D_W, D_S, D_STATE, D_REASON, D_FIELDS, D_STOP = range(6)


# ----------------------------------------------------------------------------- helpers
def _f(x):
    if isinstance(x, bool):
        return None
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _truthy(x):
    if isinstance(x, bool):
        return x
    if isinstance(x, (int, float)):
        return x != 0
    if isinstance(x, str):
        return x.strip().lower() in ('1', 'true', 'yes', 'on')
    return False


def _fields(x):
    if isinstance(x, dict):
        return x
    if isinstance(x, str):
        try:
            y = json.loads(x)
            return y if isinstance(y, dict) else {'value': x}
        except ValueError:
            return {'value': x}
    return {}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def r6(x):
    return None if x is None else round(x, 6)


def _clip(x, n=2000):
    s = json.dumps(x, default=str, sort_keys=True)
    return x if len(s) <= n else {'clipped_json_prefix': s[:n], 'json_length': len(s)}


def _median(xs):
    xs = sorted(xs)
    if not xs:
        return None
    m = len(xs) // 2
    return xs[m] if len(xs) % 2 else 0.5 * (xs[m - 1] + xs[m])


def _zero(v, w):
    return abs(v) <= EPS and abs(w) <= EPS


def _demand(v, w):
    return abs(v) > C['demand_v'] or abs(w) > C['demand_w']


def gate(verdict, reasons=None, key=None, **kw):
    d = {'verdict': verdict, 'reasons': list(reasons or []), 'key': key or {}}
    d.update(kw)
    return d


def combine(parts):
    vs = [p['verdict'] for p in parts.values()]
    if not vs:
        return NE
    if FAIL in vs:
        return FAIL
    if NE in vs:
        return NE
    return PASS


def composite(parts, key=None, reasons=None, **kw):
    rs = list(reasons or [])
    for n, p in parts.items():
        if p['verdict'] != PASS:
            rs += ['%s: %s' % (n, r) for r in (p.get('reasons') or [p['verdict']])]
    d = {'verdict': combine(parts), 'reasons': rs, 'key': key or {}, 'parts': parts}
    d.update(kw)
    return d


def timed(delta, limit, lower, what):
    """Latency verdict; recorder lateness only inflates observed delays."""
    k = {'observed_s': r6(delta), 'limit_s': limit, 'lower_bound_s': r6(lower)}
    if delta is None:
        return gate(NE, ['%s not observed' % what], k)
    if delta <= limit + EPS:
        return gate(PASS, [], k)
    if lower is None or lower > limit + EPS:
        return gate(FAIL, ['%s %.4f s exceeds %.3f s' % (what, delta, limit)], k)
    return gate(NE, ['%s borderline: observed %.4f s > %.3f s but sample-spacing lower bound %.4f s is within'
                     % (what, delta, limit, lower)], k)


def anchor(e):
    if not e:
        return None
    d = {'name': e['name'], 'wall': r6(e['wall']), 'sim': r6(e['sim'])}
    for k in ('label', 'target'):
        if e.get(k) is not None:
            d[k] = e[k]
    extra = {k: v for k, v in e.get('_raw', {}).items() if k not in ('name', 'wall', 'sim', 'label', 'target')}
    if extra:
        d['extra'] = _clip(extra, 600)
    return d


def _twist_rows(rows):
    out = []
    for r in rows or []:
        if isinstance(r, dict):
            vals = (r.get('wall'), r.get('sim'), r.get('v', r.get('linear')), r.get('w', r.get('angular')))
        elif isinstance(r, (list, tuple)) and len(r) >= 4:
            vals = r[:4]
        else:
            continue
        w, s, v, a = (_f(x) for x in vals)
        if w is None or v is None or a is None:
            continue
        out.append((w, s, v, a))
    out.sort(key=lambda x: x[0])
    return out


def _status_rows(rows):
    out = []
    for r in rows or []:
        if isinstance(r, dict):
            w, s = _f(r.get('wall')), _f(r.get('sim'))
            name = r.get('name', r.get('status', ''))
            f = _fields(r.get('fields', {k: v for k, v in r.items() if k not in ('wall', 'sim', 'name', 'status')}))
        elif isinstance(r, (list, tuple)) and len(r) >= 3:
            w, s, name = _f(r[0]), _f(r[1]), r[2]
            f = _fields(r[3]) if len(r) > 3 else {}
        else:
            continue
        if w is None:
            continue
        out.append((w, s, str(name), f))
    out.sort(key=lambda x: x[0])
    return out


def _num_rows(rows, keys, n_num):
    out = []
    for r in rows or []:
        if isinstance(r, dict):
            vals = [r.get(k) for k in keys]
        elif isinstance(r, (list, tuple)) and len(r) >= n_num:
            vals = list(r[:len(keys)]) + [None] * (len(keys) - len(r))
        else:
            continue
        nums = [_f(x) for x in vals[:n_num]]
        if any(x is None for x in nums):
            continue
        out.append(tuple(nums) + tuple(vals[n_num:]))
    out.sort(key=lambda x: x[0])
    return out


def _caps(f):
    lin = ang = None
    for k, v in f.items():
        kl = str(k).lower()
        if not any(t in kl for t in ('max', 'cap', 'limit', 'envelope')):
            continue
        if any(t in kl for t in ('acc', 'jerk', 'age', 'stale', 'time', 'count', 'rate_limit')):
            continue
        x = _f(v)
        if x is None:
            continue
        if 'lin' in kl or kl.endswith('_v') or kl.startswith('v_'):
            lin = abs(x) if lin is None else lin
        elif 'ang' in kl or 'yaw' in kl or kl.endswith('_w') or kl.startswith('w_'):
            ang = abs(x) if ang is None else ang
    return lin, ang


def _health_bad(f):
    for k in ('state', 'status', 'level', 'health'):
        if k in f:
            return str(f[k]).strip().upper() not in ('HEALTHY', 'OK', '0', 'NORMAL', "B'\\X00'")
    return None


# ----------------------------------------------------------------------------- run model
class Run:
    def __init__(self, res, ser):
        self.res = res if isinstance(res, dict) else {}
        self.ser = ser if isinstance(ser, dict) else {}
        rec = self.ser.get('rec') or {}
        self.tw, self.tw_wall, self.tw_ss, self.tw_sim = {}, {}, {}, {}
        for k in TWIST:
            rows = _twist_rows(rec.get(k))
            self.tw[k] = rows
            self.tw_wall[k] = [r[0] for r in rows]
            ss = sorted([r for r in rows if r[1] is not None], key=lambda r: r[1])
            self.tw_ss[k] = ss
            self.tw_sim[k] = [r[1] for r in ss]
        self.st = {k: _status_rows(rec.get(k)) for k in STATUS}
        self.dec = []
        for w, s, name, f in self.st['decision']:
            state = str(f.get('state') or f.get('decision') or f.get('mode') or name).strip().upper()
            reason = ' '.join(str(f[k]) for k in ('reasons', 'reason', 'triggers', 'trigger', 'message')
                              if f.get(k) not in (None, '', [])) + ' ' + name
            stop = 'STOP' in state or _truthy(f.get('stop')) or _truthy(f.get('stop_required'))
            self.dec.append((w, s, state, reason.strip(), f, stop))
        self.dec_wall = [d[0] for d in self.dec]
        self.env = []
        for w, s, name, f in self.st['limiter']:
            lin, ang = _caps(f)
            if lin is not None or ang is not None:
                self.env.append((w, s, lin, ang))
        self.env_wall = [e[0] for e in self.env]
        self.gt = _num_rows(self.ser.get('gt'), ('sim', 'x', 'y', 'yaw'), 4)
        self.gt_t = [g[0] for g in self.gt]
        self.act = [(a[0], a[1], a[2], str(a[3]) if a[3] is not None else '')
                    for a in _num_rows(self.ser.get('act'), ('sim', 'v', 'w', 'reason'), 3)]
        self.act_t = [a[0] for a in self.act]
        self.cm = _num_rows(self.ser.get('cm_states'), ('sim', 'action', 'polygon'), 1)
        self.wd = [(x[0], str(x[1])) for x in _num_rows(self.ser.get('wd_status'), ('sim', 'message'), 1)]
        clk = _num_rows(self.ser.get('clock_series'), ('wall', 'sim'), 2)
        self.cw, self.cs = [c[0] for c in clk], [c[1] for c in clk]
        self.events = []
        for i, e in enumerate(self.res.get('events') or []):
            if not isinstance(e, dict):
                continue
            self.events.append({'name': str(e.get('name')), 'wall': _f(e.get('wall')), 'sim': _f(e.get('sim')),
                                'label': e.get('label', e.get('segment')), 'target': e.get('target'),
                                '_raw': e, '_i': i})
        for e in self.events:
            if e['sim'] is None and e['wall'] is not None:
                e['sim'] = self.sim_at_wall(e['wall'])[0]
                e['sim_from_clock_join'] = True
            if e['wall'] is None and e['sim'] is not None:
                e['wall'] = self.wall_at_sim(e['sim'])[0]
        self.events.sort(key=lambda e: (e['wall'] is None, e['wall'] or 0.0, e['_i']))
        walls = [x[-1] for x in self.tw_wall.values() if x] + [x[-1][0] for x in self.st.values() if x]
        walls += self.cw[-1:] + [e['wall'] for e in self.events if e['wall'] is not None]
        self.end_wall = max(walls) if walls else None

    # --- clocks
    def sim_at_wall(self, w):
        cw, cs = self.cw, self.cs
        if w is None or not cw:
            return None, None
        i = bisect.bisect_right(cw, w) - 1
        if i < 0:
            return None, None
        if i >= len(cw) - 1:
            gap = w - cw[-1]
            return (cs[-1], gap) if gap <= 0.5 else (None, None)
        w0, w1, s0, s1 = cw[i], cw[i + 1], cs[i], cs[i + 1]
        s = s0 + (s1 - s0) * (w - w0) / (w1 - w0) if w1 > w0 else s0
        return s, max(s1 - s0, 0.0)

    def wall_at_sim(self, s):
        cw, cs = self.cw, self.cs
        if s is None or not cs:
            return None, None
        j = bisect.bisect_left(cs, s)
        if j >= len(cs):
            gap = s - cs[-1]
            return (cw[-1], gap) if gap <= 0.5 else (None, None)
        if j == 0:
            return (cw[0], 0.0) if abs(cs[0] - s) <= EPS else (None, None)
        s0, s1, w0, w1 = cs[j - 1], cs[j], cw[j - 1], cw[j]
        w = w0 + (w1 - w0) * (s - s0) / (s1 - s0) if s1 > s0 else w1
        return w, max(w1 - w0, 0.0)

    # --- events
    def evs(self, name, label=None, target=None):
        return [e for e in self.events if e['name'] == name and (label is None or e['label'] == label)
                and (target is None or e['target'] == target)]

    def ev1(self, name, label=None, target=None, after=None, before=None):
        for e in self.evs(name, label, target):
            if after is not None and (e['wall'] is None or e['wall'] < after):
                continue
            if before is not None and (e['wall'] is None or e['wall'] > before):
                continue
            return e
        return None

    # --- streams
    def rows_wall(self, k, w0, w1):
        ws = self.tw_wall[k]
        return self.tw[k][bisect.bisect_left(ws, w0):bisect.bisect_left(ws, w1)]

    def latest_wall(self, k, w):
        i = bisect.bisect_right(self.tw_wall[k], w) - 1
        return self.tw[k][i] if i >= 0 else None

    def prev_wall(self, k, w):
        i = bisect.bisect_left(self.tw_wall[k], w) - 1
        return self.tw[k][i] if i >= 0 else None

    def latest_sim(self, k, s):
        i = bisect.bisect_right(self.tw_sim[k], s + EPS) - 1
        return self.tw_ss[k][i] if i >= 0 else None

    def first_zero(self, k, w0, w1):
        ws = self.tw_wall[k]
        i = bisect.bisect_left(ws, w0)
        while i < len(ws) and ws[i] < w1:
            r = self.tw[k][i]
            if _zero(r[2], r[3]):
                return r, (self.tw[k][i - 1] if i > 0 else None)
            i += 1
        return None, None

    def decs(self, w0, w1):
        return self.dec[bisect.bisect_left(self.dec_wall, w0):bisect.bisect_left(self.dec_wall, w1)]

    def dec_at(self, w):
        i = bisect.bisect_right(self.dec_wall, w) - 1
        return self.dec[i] if i >= 0 else None

    def env_at(self, w):
        i = bisect.bisect_right(self.env_wall, w) - 1
        return self.env[i] if i >= 0 else None

    def last_act(self, s):
        i = bisect.bisect_right(self.act_t, s + EPS) - 1
        return self.act[i] if i >= 0 else None

    def acts(self, s0, s1):
        return self.act[bisect.bisect_left(self.act_t, s0 - EPS):bisect.bisect_right(self.act_t, s1 + EPS)]

    def first_act_zero(self, s0, s1, reason=None):
        i = bisect.bisect_left(self.act_t, s0 - EPS)
        while i < len(self.act) and self.act[i][0] <= s1 + EPS:
            a = self.act[i]
            if _zero(a[1], a[2]) and (reason is None or reason in a[3].lower()):
                return a, (self.act[i - 1] if i > 0 else None)
            i += 1
        return None, None

    # --- ground truth
    def speed(self, t):
        """(linear speed, yaw rate) over a trailing 0.20-0.25 sim s window; yaw unwrapped."""
        g, ts = self.gt, self.gt_t
        if t is None:
            return None
        j = bisect.bisect_right(ts, t + EPS) - 1
        if j < 0 or t - ts[j] > C['gt_fresh_sim']:
            return None
        i = bisect.bisect_left(ts, t - P['gt_win_max'] - EPS)
        if j <= i:
            return None
        dt = ts[j] - ts[i]
        if dt < P['gt_win_min'] - EPS:
            return None
        dyaw = sum(_wrap(g[k + 1][3] - g[k][3]) for k in range(i, j))
        return math.hypot(g[j][1] - g[i][1], g[j][2] - g[i][2]) / dt, dyaw / dt

    def _grid(self, t0, t1):
        n = int(math.floor((t1 - t0) / C['grid_sim'] + EPS))
        return [t0 + k * C['grid_sim'] for k in range(n + 1)] if t1 >= t0 else []

    def moving(self, t, axis):
        if t is None:
            return {'qualified': None, 'reason': 'fault time unknown'}
        sp = [self.speed(x) for x in self._grid(t - P['move_hold'], t)]
        out = {'axis': axis, 'at_sim': r6(t)}
        if not sp or any(s is None for s in sp):
            out.update(qualified=None, reason='ground truth stale or missing in the 0.25 sim s before the fault')
            return out

        def ok(s):
            lin, yaw = s[0] > P['move_v'], abs(s[1]) > P['move_w']
            return lin if axis == 'v' else yaw if axis == 'w' else (lin or yaw)
        a = self.last_act(t)
        out.update(min_linear_speed=r6(min(s[0] for s in sp)), min_abs_yaw_rate=r6(min(abs(s[1]) for s in sp)),
                   speed_at=[r6(sp[-1][0]), r6(sp[-1][1])],
                   guarded_cmd_before=a and [r6(a[0]), r6(a[1]), r6(a[2]), a[3]],
                   guarded_cmd_age_sim=a and r6(t - a[0]))
        if a is None:
            out.update(qualified=None, reason='no guarded command observed before the fault')
            return out
        q = all(ok(s) for s in sp) and not _zero(a[1], a[2])
        out['qualified'] = q
        if not q:
            out['reason'] = 'not moving on intended axis for 0.25 sim s or guarded command zero'
        return out

    def is_rest(self, t):
        s = self.speed(t)
        return s is not None and s[0] < P['rest_v'] and abs(s[1]) < P['rest_w']

    def rest_onset(self, t0, t1=None):
        ts = self.gt_t
        k = bisect.bisect_left(ts, t0 - EPS)
        end = len(ts) if t1 is None else bisect.bisect_right(ts, t1 + EPS)
        while k < end:
            t = ts[k]
            if self.is_rest(t) and all(self.is_rest(x) for x in self._grid(t, t + P['rest_hold'])):
                prev = ts[k - 1] if k > 0 else None
                return {'onset_sim': t, 'confirmed_sim': t + P['rest_hold'], 'prev_sample_sim': prev,
                        'trailing_window_start_sim': t - P['gt_win_max']}
            k += 1
        return None

    def travel(self, t0, t1):
        if t0 is None or t1 is None or not self.gt:
            return None
        i, j = bisect.bisect_left(self.gt_t, t0 - EPS), bisect.bisect_right(self.gt_t, t1 + EPS)
        seg = self.gt[i:j]
        if len(seg) < 2:
            return {'samples': len(seg), 'path_m': None, 'abs_yaw_rad': None}
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(seg, seg[1:]))
        yaw = sum(abs(_wrap(b[3] - a[3])) for a, b in zip(seg, seg[1:]))
        return {'samples': len(seg), 'path_m': r6(path), 'abs_yaw_rad': r6(yaw),
                'start_gap_sim': r6(seg[0][0] - t0), 'end_gap_sim': r6(t1 - seg[-1][0]),
                'max_sample_gap_sim': r6(max(b[0] - a[0] for a, b in zip(seg, seg[1:])))}


def _rest_gate(R, onset, ref, limit, what, to_wall=False, ref_wall=None):
    if onset is None:
        return gate(NE if not R.gt else FAIL, ['%s: no confirmed ground-truth rest' % what])
    if not to_wall:
        d = onset['onset_sim'] - ref
        lo = None if onset['prev_sample_sim'] is None else max(onset['prev_sample_sim'], ref) - ref
        g = timed(d, limit, lo, what)
    else:
        w, unc = R.wall_at_sim(onset['onset_sim'])
        pw = R.wall_at_sim(onset['prev_sample_sim'])[0] if onset['prev_sample_sim'] is not None else None
        if w is None:
            return gate(NE, ['%s: rest onset could not be joined to wall time' % what])
        lo = None if pw is None else max(pw - (unc or 0.0), ref_wall) - ref_wall
        g = timed(w - ref_wall, limit, lo, what)
        g['key']['clock_join_uncertainty_wall_s'] = r6(unc)
    g['key'].update(onset_sim=r6(onset['onset_sim']), confirmed_sim=r6(onset['confirmed_sim']))
    return g


# ----------------------------------------------------------------------------- graph gate
_FLAG_KEYS = ('pass', 'ok', 'passed', 'success')


def _flag(d):
    if not isinstance(d, dict):
        return None
    for k in _FLAG_KEYS:
        if isinstance(d.get(k), bool):
            return d[k]
    v = d.get('verdict')
    if isinstance(v, str) and v.upper() in (PASS, FAIL):
        return v.upper() == PASS
    return None


def _collect_flags(x, path, out, depth=0):
    if depth > 6:
        return
    if isinstance(x, dict):
        for k, v in x.items():
            p = '%s/%s' % (path, k)
            kl = str(k).lower()
            if isinstance(v, bool) and path and kl in _FLAG_KEYS:
                out[path] = v
            elif isinstance(v, bool) and (kl.endswith('_ok') or kl.startswith('is_') or 'pass' in kl or 'sole' in kl):
                out[p] = v
            elif isinstance(v, (dict, list)):
                _collect_flags(v, p, out, depth + 1)
    elif isinstance(x, list):
        for i, v in enumerate(x):
            nm = v.get('name', i) if isinstance(v, dict) else i
            _collect_flags(v, '%s[%s]' % (path, nm), out, depth + 1)


def _names(entry, role):
    if not isinstance(entry, dict):
        return None
    v = entry.get(role)
    if isinstance(v, list):
        return [str(x.get('node', x.get('name', x))) if isinstance(x, dict) else str(x) for x in v]
    if isinstance(v, dict):
        return [str(x) for x in v]
    return None


def _topology(pre):
    topics = pre.get('topics') if isinstance(pre.get('topics'), dict) else pre
    if not isinstance(topics, dict) or '/cmd_vel' not in topics:
        return None
    parts = {}

    def chk(name, topic, cond):
        e = topics.get(topic)
        pubs, subs = _names(e, 'publishers'), _names(e, 'subscribers')
        k = {'topic': topic, 'publishers': pubs, 'subscribers': subs,
             'publisher_count': None if pubs is None else len(pubs),
             'subscriber_count': None if subs is None else len(subs)}
        if pubs is None or subs is None:
            parts[name] = gate(NE, ['%s publisher/subscriber names not recorded' % topic], k)
        else:
            ok = cond(pubs, subs)
            parts[name] = gate(PASS if ok else FAIL, [] if ok else ['%s topology mismatch' % topic], k)

    def has(xs, s):
        return any(s in x for x in xs)
    chk('smoothed_to_limiter', '/cmd_vel_smoothed',
        lambda p, s: has(s, 'limiter') and not has(s, 'collision_monitor'))
    chk('limiter_to_collision_monitor', '/cmd_vel_limited',
        lambda p, s: len(p) == 1 and has(p, 'limiter') and has(s, 'collision_monitor'))
    chk('collision_monitor_sole_cmd_vel', '/cmd_vel', lambda p, s: len(p) == 1 and has(p, 'collision_monitor'))
    dtop = sorted(t for t in topics if 'decision' in str(t))
    if dtop:
        chk('supervisor_sole_decision_publisher', dtop[0], lambda p, s: len(p) == 1 and has(p, 'supervisor'))
    return composite(parts)


def gate_graph(R):
    gc = R.res.get('graph_checks')
    pre = gc.get('pre_motion') if isinstance(gc, dict) else None
    ev = R.ev1('graph_pre_motion')
    if pre is None:
        return gate(NE, ['graph_checks.pre_motion missing'], event=anchor(ev))
    parts = {}
    top = _flag(pre)
    if top is not None:
        parts['harness_verdict'] = gate(PASS if top else FAIL, [] if top else ['harness pre-motion graph check false'])
    flags = {}
    _collect_flags(pre, '', flags)
    failed = sorted(k for k, v in flags.items() if v is False)
    if flags:
        parts['sub_checks'] = gate(FAIL if failed else PASS, ['failed: ' + ', '.join(failed[:12])] if failed else [],
                                   {'n_flags': len(flags), 'failed': failed[:12]})
    topo = _topology(pre) if isinstance(pre, dict) else None
    if topo:
        parts['topology'] = topo
    if not parts:
        return gate(NE, ['pre_motion structure not recognised'], raw=_clip(pre), event=anchor(ev))
    return composite(parts, raw=_clip(pre), event=anchor(ev),
                     note='limiter-reported decision publisher count is scored only if present in pre_motion flags')


# ----------------------------------------------------------------------------- A gates
def _track(R, label, axis, target, tol):
    ds = R.ev1('drive_start', label=label)
    if ds is None:
        return gate(NE, ['drive_start %s missing' % label])
    de = R.ev1('drive_end', label=label, after=ds['wall'])
    fault = None
    for n in ('imu_fault_on', 'odom_fault_on'):
        e = R.ev1(n, after=ds['wall'], before=de['wall'] if de else None)
        if e and (fault is None or e['wall'] < fault['wall']):
            fault = e
    s0 = ds['sim'] + C['steady_settle_sim'] if ds['sim'] is not None else None
    end = fault or de
    s1 = end['sim'] if end else None
    k = {'segment': label, 'axis': axis, 'target': target, 'window_sim': [r6(s0), r6(s1)],
         'window_end_event': end and end['name']}
    if s0 is None or s1 is None or s1 <= s0:
        return gate(NE, ['steady window undefined for %s' % label], k)
    i = 2 if axis == 'v' else 3
    pts = []
    for t in R._grid(s0, s1):
        l, a, sp = R.latest_sim('limited', t), R.last_act(t), R.speed(t)
        if l is None or a is None or sp is None:
            continue
        pts.append((t, abs(l[i]), abs(a[1] if axis == 'v' else a[2]), sp[0] if axis == 'v' else abs(sp[1])))
    if not pts:
        return gate(NE, ['no limiter/guarded/ground-truth samples in steady window'], k)
    intended = _median([p[1] for p in pts])
    steady = [p for p in pts if abs(p[1] - intended) <= C['steady_cmd_tol'] and abs(p[2] - p[1]) <= C['steady_cmd_tol']]
    k.update(intended=r6(intended), steady_points=len(steady), grid_points=len(pts))
    if intended is None or intended <= (C['demand_v'] if axis == 'v' else C['demand_w']) or \
            len(steady) < C['min_steady_points']:
        return gate(NE, ['fewer than %d steady unobstructed command points' % C['min_steady_points']], k)
    errs = [abs(p[3] - intended) for p in steady]
    gts = [p[3] for p in steady]
    k.update(gt_mean=r6(sum(gts) / len(gts)), gt_min=r6(min(gts)), gt_max=r6(max(gts)), max_abs_error=r6(max(errs)),
             tolerance=tol, intended_minus_target=r6(intended - target))
    ok = max(errs) <= tol + EPS
    return gate(PASS if ok else FAIL, [] if ok else ['ground truth deviates %.4f > %.3f' % (max(errs), tol)], k)


def gate_a1(R):
    rot = 'rotation_normal' if R.ev1('drive_start', label='rotation_normal') else 'rotation_imu_fault'
    fwd = 'forward_normal' if R.ev1('drive_start', label='forward_normal') else 'forward_odom_fault'
    parts = {'rotation_tracking': _track(R, rot, 'w', P['target_w'], P['track_w_tol']),
             'forward_tracking': _track(R, fwd, 'v', P['target_v'], P['track_v_tol'])}
    lim = R.tw['limited']
    if not lim:
        parts['normal_caps'] = gate(NE, ['no limiter output samples'])
    else:
        bad = [r for r in lim if abs(r[2]) > P['normal_v_cap'] + EPS or abs(r[3]) > P['normal_w_cap'] + EPS]
        k = {'samples': len(lim), 'max_abs_v': r6(max(abs(r[2]) for r in lim)),
             'max_abs_w': r6(max(abs(r[3]) for r in lim)), 'violations': len(bad),
             'first_violations': [[r6(x) for x in r] for r in bad[:5]]}
        parts['normal_caps'] = gate(FAIL if bad else PASS, ['limiter output above NORMAL caps'] if bad else [], k)
    return composite(parts, key={n: p['verdict'] for n, p in parts.items()})


def paired_check(R, w0, w1, cap_v, cap_w):
    al = P['round_allow']
    k = {'pairs': 0, 'stable_pairs': 0, 'common_factor_scored': 0, 'pure_axis_scored': 0, 'violations': 0}
    viol = []
    prev = None
    for r in R.rows_wall('limited', w0, w1):
        s = R.latest_wall('smoothed', r[0] + P['align_tol'])
        if s is None or r[0] - s[0] > C['pair_max_age_wall']:
            prev = None
            continue
        k['pairs'] += 1
        cur = ((s[2], s[3]), (r[2], r[3]))
        stable = prev is not None and all(abs(a - b) <= C['stable_eq'] for a, b in zip(cur[0] + cur[1], prev[0] + prev[1]))
        prev = cur
        if not stable:
            continue
        k['stable_pairs'] += 1
        (iv, iw), (ov, ow) = cur
        av, aw = abs(iv) >= C['demand_v'], abs(iw) >= C['demand_w']
        bad = []
        if abs(ov) > cap_v + al:
            bad.append('|v| above cap')
        if abs(ow) > cap_w + al:
            bad.append('|w| above cap')
        if av and aw:
            k['common_factor_scored'] += 1
            kv, kw = ov / iv, ow / iw
            if kv < -EPS or kw < -EPS:
                bad.append('negative factor')
            if kv > 1 + al / abs(iv) or kw > 1 + al / abs(iw):
                bad.append('output above input')
            if abs(kv - kw) > al / abs(iv) + al / abs(iw):
                bad.append('component factors differ')
        elif av or aw:
            k['pure_axis_scored'] += 1
            ia, oa, oi = (iv, ov, ow) if av else (iw, ow, ov)
            if oa * ia < -EPS:
                bad.append('active-axis sign')
            if abs(oa) > abs(ia) + al:
                bad.append('output above input')
            if abs(oi) > al:
                bad.append('inactive axis nonzero')
        if bad:
            viol.append({'wall': r6(r[0]), 'in': [r6(iv), r6(iw)], 'out': [r6(ov), r6(ow)], 'why': bad})
    k['violations'] = len(viol)
    k['first_violations'] = viol[:8]
    if k['stable_pairs'] == 0:
        return gate(NE, ['no stable paired input/output samples'], k)
    return gate(FAIL if viol else PASS, ['paired input/output violations'] if viol else [], k)


def gate_a2(R):
    ctx = {}
    fon = R.ev1('imu_fault_on')
    if fon is None:
        return gate(NE, ['imu_fault_on event missing']), ctx
    foff = R.ev1('imu_fault_off', after=fon['wall'])
    de = R.ev1('drive_end', label='rotation_imu_fault', after=fon['wall'])
    end_w = de['wall'] if de else R.end_wall
    mv = R.moving(fon['sim'], 'w')
    base = {'fault_on': anchor(fon), 'fault_off': anchor(foff), 'drive_end': anchor(de), 'motion_at_fault': mv}
    ctx['drive_end_wall'] = end_w
    if mv.get('qualified') is not True:
        return gate(NE, ['fault not qualified as during a turn: %s' % mv.get('reason')], **base), ctx
    decs = R.decs(fon['wall'], end_w)
    deg = next((d for d in decs if d[D_STATE] == 'DEGRADED'), None)
    if deg is None:
        return gate(FAIL if decs else NE, ['no DEGRADED decision after IMU fault' if decs else
                                           'no decision samples during IMU fault'], **base), ctx
    pd = R.dec_at(deg[0] - EPS)
    env_on = next((e for e in R.env if e[0] >= deg[0] - P['align_tol'] and e[0] < end_w and e[2] is not None
                   and e[3] is not None and e[2] <= P['deg_v_cap'] + EPS and e[3] <= P['deg_w_cap'] + EPS), None)
    match_w = env_on[0] if env_on else deg[0]
    relax = next((e for e in R.env if e[0] > match_w and e[0] < end_w and
                  ((e[2] or 0) > P['deg_v_cap'] + EPS or (e[3] or 0) > P['deg_w_cap'] + EPS)), None)
    relax_src = 'limiter_envelope'
    if relax is None:
        nd = next((d for d in R.decs(deg[0], end_w) if d[D_STATE] == 'NORMAL'), None)
        relax = nd and (nd[0], nd[1])
        relax_src = 'supervisor_NORMAL_decision' if nd else 'not_observed'
    relax_w = relax[0] if relax else end_w
    relax_s = (relax[1] if relax and relax[1] is not None else R.sim_at_wall(relax_w)[0])
    ctx.update(relax_wall=relax[0] if relax else None)
    key = {'fault_to_degraded_wall_s': r6(deg[0] - fon['wall']),
           'fault_to_degraded_sim_s': r6(deg[1] - fon['sim']) if deg[1] is not None and fon['sim'] is not None else None,
           'degraded_wall': r6(deg[0]), 'degraded_sim': r6(deg[1]), 'degraded_reason': deg[D_REASON],
           'prev_decision_wall': pd and r6(pd[0]),
           'envelope_match': 'limiter_envelope' if env_on else 'decision_wall_join (limiter caps not recorded)',
           'envelope_wall': env_on and r6(env_on[0]), 'envelope_caps': env_on and [r6(env_on[2]), r6(env_on[3])],
           'relaxed_wall': relax and r6(relax[0]), 'relaxed_source': relax_src}
    parts = {}
    first = next(iter(R.rows_wall('limited', match_w, end_w)), None)
    if first is None:
        parts['first_matched_output'] = gate(NE, ['no limiter output after restrictive envelope'])
    else:
        ok = abs(first[2]) <= P['deg_v_cap'] + EPS and abs(first[3]) <= P['deg_w_cap'] + EPS
        parts['first_matched_output'] = gate(PASS if ok else FAIL, [] if ok else ['first matched output exceeds envelope'],
                                             {'wall': r6(first[0]), 'v': r6(first[2]), 'w': r6(first[3]),
                                              'after_envelope_wall_s': r6(first[0] - match_w)})
    rows = R.rows_wall('limited', match_w, relax_w)
    bad = [r for r in rows if abs(r[2]) > P['deg_v_cap'] + EPS or abs(r[3]) > P['deg_w_cap'] + EPS]
    bk = {'samples': len(rows), 'window_wall': [r6(match_w), r6(relax_w)], 'violations': len(bad),
          'max_abs_v': r6(max((abs(r[2]) for r in rows), default=None)) if rows else None,
          'max_abs_w': r6(max((abs(r[3]) for r in rows), default=None)) if rows else None,
          'first_violations': [[r6(x) for x in r] for r in bad[:5]]}
    parts['degraded_bounds'] = gate(NE if not rows else FAIL if bad else PASS,
                                    ['no limiter samples in degraded window'] if not rows else
                                    ['limiter output above DEGRADED caps'] if bad else [], bk)
    s0 = deg[1] + P['deg_settle'] if deg[1] is not None else None
    cands = [x for x in (foff and foff['sim'], relax_s) if x is not None]
    s1 = min(cands) if cands else None
    yk = {'window_sim': [r6(s0), r6(s1)], 'band': [P['deg_yaw'] - P['deg_yaw_tol'], P['deg_yaw'] + P['deg_yaw_tol']]}
    if s0 is None or s1 is None or s1 <= s0:
        parts['steady_yaw'] = gate(NE, ['no steady DEGRADED interval before fault clear'], yk)
    else:
        ys = [abs(s[1]) for s in (R.speed(t) for t in R._grid(s0, s1)) if s is not None]
        yk.update(points=len(ys))
        if len(ys) < C['min_steady_points']:
            parts['steady_yaw'] = gate(NE, ['too few ground-truth points in steady DEGRADED interval'], yk)
        else:
            yk.update(mean=r6(sum(ys) / len(ys)), min=r6(min(ys)), max=r6(max(ys)))
            ok = all(abs(y - P['deg_yaw']) <= P['deg_yaw_tol'] + EPS for y in ys)
            parts['steady_yaw'] = gate(PASS if ok else FAIL, [] if ok else ['ground-truth yaw outside 0.25 +/- 0.05'], yk)
    parts['paired_scaling'] = paired_check(R, match_w, relax_w, P['deg_v_cap'], P['deg_w_cap'])
    return composite(parts, key=key, **base), ctx


def gate_a3(R):
    ctx = {}
    fon = R.ev1('odom_fault_on')
    if fon is None:
        return gate(NE, ['odom_fault_on event missing']), ctx
    foff = R.ev1('odom_fault_off', after=fon['wall'])
    de = R.ev1('drive_end', label='forward_odom_fault', after=fon['wall'])
    end_w = de['wall'] if de else R.end_wall
    end_s = de['sim'] if de else R.sim_at_wall(end_w)[0]
    ctx.update(drive_end_wall=end_w, fault_off=foff)
    mv = R.moving(fon['sim'], 'v')
    base = {'fault_on': anchor(fon), 'fault_off': anchor(foff), 'drive_end': anchor(de), 'motion_at_fault': mv}
    if mv.get('qualified') is not True:
        return gate(NE, ['fault not qualified as moving: %s' % mv.get('reason')], **base), ctx
    decs = R.decs(fon['wall'], end_w)
    stop = next((d for d in decs if d[D_STOP]), None)
    mon = next((m for m in R.st['monitor'] if m[0] >= fon['wall'] and m[0] < end_w and
                ('odom' in m[2].lower() or 'odom' in json.dumps(m[3], default=str).lower()) and _health_bad(m[3])), None)
    key = {'detection_monitor_wall': mon and r6(mon[0]), 'detection_monitor_name': mon and mon[2],
           'fault_to_detection_sim_s': r6(mon[1] - fon['sim']) if mon and mon[1] is not None else None,
           'fault_to_detection_wall_s': mon and r6(mon[0] - fon['wall'])}
    if stop is None:
        return gate(FAIL if decs else NE, ['no STOP decision after odometry fault' if decs else
                                           'no decision samples during odometry fault'], key, **base), ctx
    ctx['stop'] = stop
    key.update(stop_wall=r6(stop[0]), stop_sim=r6(stop[1]), stop_reason=stop[D_REASON], stop_state=stop[D_STATE],
               fault_to_stop_wall_s=r6(stop[0] - fon['wall']),
               detection_to_stop_wall_s=mon and r6(stop[0] - mon[0]),
               stop_reason_mentions_odom='ODOM' in stop[D_REASON].upper())
    parts = {}
    lz, lzp = R.first_zero('limited', fon['wall'], end_w)
    if lz is None:
        parts['limiter_zero'] = gate(NE if not R.tw['limited'] else FAIL, ['no limiter zero after STOP'])
    else:
        lo = None if lzp is None else max(lzp[0], fon['wall']) - stop[0]
        parts['limiter_zero'] = timed(lz[0] - stop[0], P['a3_limiter_wall'], lo, 'limiter zero after STOP (wall)')
        parts['limiter_zero']['key'].update(wall=r6(lz[0]), sim=r6(lz[1]))
        ctx['lz'] = lz
    lz_sim = (lz[1] if lz[1] is not None else R.sim_at_wall(lz[0])[0]) if lz else None
    if lz_sim is None:
        parts['guarded_zero'] = gate(NE, ['limiter zero sim time unknown'])
        az = None
    else:
        az, azp = R.first_act_zero(fon['sim'], end_s)
        if az is None:
            parts['guarded_zero'] = gate(NE if not R.act else FAIL, ['no guarded zero after limiter zero'])
        else:
            lo = None if azp is None else max(azp[0], fon['sim']) - lz_sim
            parts['guarded_zero'] = timed(az[0] - lz_sim, P['a3_guard_sim'], lo, 'guarded zero after limiter zero (sim)')
            parts['guarded_zero']['key'].update(sim=r6(az[0]), reason=az[3])
            ctx['az'] = az
    rest = R.rest_onset(stop[1], end_s) if stop[1] is not None else None
    parts['rest'] = _rest_gate(R, rest, stop[1], P['a3_rest_sim'], 'rest onset after STOP (sim)') \
        if stop[1] is not None else gate(NE, ['STOP sim time unknown'])
    conf = rest and rest['confirmed_sim']
    key.update(speed_at_stop=R.speed(stop[1]) and [r6(x) for x in R.speed(stop[1])],
               travel_from_fault=R.travel(fon['sim'], conf), travel_from_stop=R.travel(stop[1], conf),
               note='time limits are simulation acceptance thresholds; recorder join lateness is bounded by sample spacing')
    return composite(parts, key=key, **base), ctx


def ramp_check(R, w0, w1, axis, label):
    if w0 is None or w1 is None:
        return gate(NE, ['%s: recovery boundary not observed' % label])
    i = 2 if axis == 'v' else 3
    a = P['acc_v'] if axis == 'v' else P['acc_w']
    dthr = C['demand_v'] if axis == 'v' else C['demand_w']
    al = P['round_allow']
    rows = R.rows_wall('limited', w0, w1)
    b = R.prev_wall('limited', w0)
    seq = ([b] if b else []) + rows
    k = {'axis': axis, 'window_wall': [r6(w0), r6(w1)], 'samples': len(rows),
         'accel_limit': a, 'nominal_no_gap_increment': r6(a * P['interval_max']),
         'pairing': 'recorder monotonic receipt, %.3f s alignment, %.3f allowance' % (P['align_tol'], al)}
    if len(seq) < 3:
        return gate(NE, ['%s: fewer than three limiter samples' % label], k)
    steps, viol, up = [], [], 0
    for p, c in zip(seq, seq[1:]):
        dt = c[0] - p[0]
        inc = abs(c[i]) - abs(p[i])
        cap = a * min(max(dt, 0.0) + P['align_tol'], P['interval_max']) + al
        if inc > EPS:
            up += 1
            steps.append([r6(c[0]), r6(dt), r6(inc), r6(cap)])
        if inc > cap + EPS:
            viol.append({'wall': r6(c[0]), 'dt': r6(dt), 'increment': r6(inc), 'allowed': r6(cap)})
    hard, restore, gap0, gapn, demand = [], None, None, None, 0
    for c in rows:
        s = R.latest_wall('smoothed', c[0] + P['align_tol'])
        if s is None:
            continue
        e = R.env_at(c[0] + P['align_tol'])
        cap = e and (e[2] if axis == 'v' else e[3])
        if abs(c[i]) > abs(s[i]) + al:
            hard.append({'wall': r6(c[0]), 'out': r6(c[i]), 'in': r6(s[i]), 'why': 'above input'})
        if cap is not None and abs(c[i]) > cap + al:
            hard.append({'wall': r6(c[0]), 'out': r6(c[i]), 'cap': r6(cap), 'why': 'above envelope'})
        if abs(s[i]) > dthr:
            demand += 1
            tgt = min(abs(s[i]), cap) if cap is not None else abs(s[i])
            g = tgt - abs(c[i])
            gap0 = g if gap0 is None else gap0
            gapn = g
            if restore is None and abs(c[i]) >= tgt - al:
                restore = c
    k.update(upward_steps=up, first_steps=steps[:12], accel_violations=viol[:8], hard_max_violations=hard[:8],
             restored_wall=restore and r6(restore[0]),
             restoration_duration_wall_s=restore and r6(restore[0] - w0),
             gap_first=r6(gap0), gap_last=r6(gapn), demand_samples=demand)
    if demand == 0:
        return gate(NE, ['%s: no requested speed on binding axis' % label], k)
    parts = {'accel': gate(FAIL if viol else PASS, ['increment above monotonic interval cap'] if viol else []),
             'hard_max': gate(FAIL if hard else PASS, ['output above input or envelope'] if hard else []),
             'upward_steps': gate(PASS if up >= 2 else FAIL, [] if up >= 2 else ['fewer than two upward steps']),
             'toward_request': gate(PASS if restore is not None or (gapn is not None and gapn < gap0 - EPS) else FAIL,
                                    [] if restore is not None or (gapn is not None and gapn < gap0 - EPS)
                                    else ['no restoration toward requested speed'])}
    return composite(parts, key=k)


def gate_a4(R, c2, c3):
    parts = {}
    stop, lz = c3.get('stop'), c3.get('lz')
    end_w = c3.get('drive_end_wall')
    release = None
    if stop is None or lz is None:
        parts['stop_hold'] = gate(NE, ['A3 STOP or limiter zero not observed'])
    else:
        release = next((d for d in R.decs(stop[0], end_w or R.end_wall) if not d[D_STOP]), None)
        rw = release[0] if release else (end_w or R.end_wall)
        rows = R.rows_wall('limited', lz[0], rw)
        nz = [r for r in rows if not _zero(r[2], r[3])]
        dem = [r for r in R.rows_wall('smoothed', lz[0], rw) if _demand(r[2], r[3])]
        s0 = c3.get('az')[0] if c3.get('az') else lz[1]
        s1 = release[1] if release and release[1] is not None else R.sim_at_wall(rw)[0]
        act_nz = [a for a in R.acts(s0, s1) if not _zero(a[1], a[2])] if s0 is not None and s1 is not None else []
        k = {'stop_wall': r6(stop[0]), 'release_wall': release and r6(release[0]),
             'release_state': release and release[D_STATE],
             'recovery_interval_wall_s': release and r6(release[0] - stop[0]),
             'limited_samples': len(rows), 'limited_nonzero': len(nz),
             'first_nonzero': [[r6(x) for x in r] for r in nz[:5]],
             'demand_samples': len(dem), 'guarded_nonzero_before_release': len(act_nz)}
        if release is None:
            parts['stop_hold'] = gate(NE, ['supervisor release not observed before drive end'], k)
        elif not dem:
            parts['stop_hold'] = gate(NE, ['no continuing upstream demand during recovery from STOP'], k)
        else:
            parts['stop_hold'] = gate(FAIL if nz else PASS, ['limiter nonzero before release'] if nz else [], k)
    parts['ramp_after_stop'] = ramp_check(R, release and release[0], end_w, 'v', 'ramp_after_stop') \
        if release else gate(NE, ['no release from STOP observed'])
    parts['ramp_after_degraded'] = ramp_check(R, c2.get('relax_wall'), c2.get('drive_end_wall'), 'w',
                                              'ramp_after_degraded') if c2.get('relax_wall') else \
        gate(NE, ['no relaxed envelope after DEGRADED observed'])
    return composite(parts, key={n: p['verdict'] for n, p in parts.items()})


def _cm_active(a):
    if a is None:
        return False
    s = str(a).strip().upper()
    return s not in ('', '0', 'DO_NOTHING', 'NONE', 'NO_ACTION', 'NULL')


def a5_reference(R, t):
    """(latest limiter sample received at or before t within C['pair_max_age_wall'], the smallest-|v| limiter sample
    that could explain an output received at t) or (None, None) when no causal sample exists."""
    cause = R.rows_wall('limited', t - C['pair_max_age_wall'], t + EPS)
    if not cause:
        return None, None
    near = cause + R.rows_wall('limited', t + EPS, t + P['align_tol'] + EPS)
    return cause[-1], min(near, key=lambda r: abs(r[2]))


def gate_a5(R):
    ds = R.ev1('drive_start', label='cm_approach')
    if ds is None:
        return gate(NE, ['cm_approach drive_start missing'])
    ce = R.ev1('cm_drive_end', after=ds['wall'])
    de = R.ev1('drive_end', label='cm_approach', after=ds['wall'])
    end = ce or de
    w0, w1 = ds['wall'], (end['wall'] if end else R.end_wall)
    s0, s1 = ds['sim'], (end['sim'] if end else R.sim_at_wall(w1)[0])
    base = {'drive_start': anchor(ds), 'cm_drive_end': anchor(ce), 'drive_end': anchor(de),
            'limitation': 'footprint/pillar clearance uses the harness clearance metric; alignment not re-derived'}
    parts = {}
    lim = R.rows_wall('limited', w0, w1)
    stops = [d for d in R.decs(w0, w1) if d[D_STOP]]
    lmax = max((abs(r[2]) for r in lim), default=None)
    if not lim or lmax <= C['demand_v'] or stops:
        parts['limiter_permits'] = gate(NE, ['limiter did not permit movement throughout approach'],
                                        {'limited_max_v': r6(lmax), 'stop_decisions': len(stops)})
    else:
        parts['limiter_permits'] = gate(PASS, [], {'limited_max_v': r6(lmax), 'samples': len(lim)})
    red, paired, unpaired = [], 0, 0
    for c in R.rows_wall('cmd_vel', w0, w1):
        l, ref = a5_reference(R, c[0])
        if l is None:
            unpaired += 1
            continue
        if abs(l[2]) <= C['demand_v']:
            continue
        paired += 1
        if abs(c[2]) < abs(ref[2]) - P['round_allow']:
            red.append((c, ref))
    rk = {'pairing': 'causal r3: below every limiter sample in [t-%.2f, t+%.2f] wall; latest causal sample needed'
                     % (C['pair_max_age_wall'], P['align_tol']),
          'unpaired_outputs': unpaired, 'paired_with_demand': paired, 'reduced_samples': len(red),
          'first_reduction': red and {'wall': r6(red[0][0][0]), 'sim': r6(red[0][0][1]),
                                      'cmd_v': r6(red[0][0][2]), 'limited_v': r6(red[0][1][2])},
          'min_ratio': r6(min(abs(c[2]) / abs(l[2]) for c, l in red)) if red else None,
          'zero_with_demand': sum(1 for c, l in red if abs(c[2]) <= EPS)}
    acts_red = 0
    if s0 is not None and s1 is not None:
        for a in R.acts(s0, s1):
            l = R.latest_sim('limited', a[0])
            if l is not None and abs(l[2]) > C['demand_v'] and abs(a[1]) < abs(l[2]) - P['round_allow']:
                acts_red += 1
    rk['guarded_reduced_samples'] = acts_red
    if paired == 0:
        parts['reduction'] = gate(NE, ['no Collision Monitor output paired with limiter demand'], rk)
    else:
        parts['reduction'] = gate(PASS if red else FAIL, [] if red else ['no measured reduction while demand present'], rk)
    cms = [c for c in R.cm if s0 is not None and s1 is not None and s0 - EPS <= c[0] <= s1 + EPS]
    act_cm = [c for c in cms if _cm_active(c[1])]
    ck = {'cm_samples': len(cms), 'action_types': sorted({str(c[1]) for c in cms}),
          'first_active_sim': act_cm and r6(act_cm[0][0]), 'first_active_polygon': act_cm and act_cm[0][2]}
    if not cms:
        parts['cm_action_consistent'] = gate(NE, ['no collision-monitor state samples in approach'], ck)
    elif not red:
        parts['cm_action_consistent'] = gate(NE, ['no reduction to attribute'], ck)
    else:
        rs = red[0][0][1] if red[0][0][1] is not None else R.sim_at_wall(red[0][0][0])[0]
        ok = bool(act_cm) and rs is not None and act_cm[0][0] <= rs + C['cm_join_sim']
        parts['cm_action_consistent'] = gate(PASS if ok else FAIL, [] if ok else
                                             ['reduction not preceded by a reported collision-monitor action'], ck)
    f = (ce or de or {}).get('_raw', {}) if (ce or de) else {}
    clear = None
    for kname in ('min_clearance', 'min_clearance_m', 'clearance_min', 'min_footprint_clearance'):
        if _f(f.get(kname)) is not None:
            clear = _f(f.get(kname))
            break
    tripped = bool(R.evs('cm_guard_tripped')) or _truthy(f.get('guard_tripped'))
    contact = _truthy(f.get('contact')) or any('contact' in e['name'] for e in R.events)
    k = {'min_clearance_m': r6(clear), 'guard_tripped': tripped, 'contact_observed': contact,
         'limit_m': P['cm_clear_min'], 'abort_guard_m': P['cm_guard']}
    if tripped or contact:
        parts['clearance'] = gate(FAIL, ['guard tripped or contact observed'], k)
    elif clear is None:
        parts['clearance'] = gate(NE, ['minimum clearance not recorded'], k)
    else:
        ok = clear >= P['cm_clear_min'] - EPS
        parts['clearance'] = gate(PASS if ok else FAIL, [] if ok else ['clearance below 0.05 m'], k)
    return composite(parts, key={n: p['verdict'] for n, p in parts.items()}, **base)


# ----------------------------------------------------------------------------- B gates
def _goal_ctx(R, kw, w1):
    before = [e for e in R.events if e['name'].startswith('goal') and e['name'].endswith('_movement_verified')
              and e['wall'] is not None and e['wall'] <= kw]
    after = [e for e in R.events if e['name'].startswith('goal') and e['name'].endswith('_goal_result')
             and e['wall'] is not None and kw <= e['wall'] <= w1]
    return {'last_movement_verified': anchor(before[-1]) if before else None,
            'goal_results_in_window': [anchor(e) for e in after]}


def b_monitor(R, k, w1, s1):
    kw, ks = k['wall'], k['sim']
    parts = {}
    decs = R.decs(kw, w1)
    stop = next((d for d in decs if d[D_STOP]), None)
    if stop is None:
        parts['stop'] = gate(FAIL if decs else NE, ['no supervisor STOP in kill window' if decs else
                                                    'no decision samples in kill window'])
        return parts, {}
    pd = R.dec_at(stop[0] - EPS)
    lo = max(pd[0], kw) - kw if pd else None
    parts['stop'] = timed(stop[0] - kw, P['b1_stop_wall'], lo, 'STOP after monitor kill (wall)')
    stale = any(t in stop[D_REASON].upper() for t in ('STALE', 'MISSING', 'TIMEOUT'))
    parts['stop_reason'] = gate(PASS if stale else FAIL, [] if stale else ['STOP reason not stale/missing diagnostics'],
                                {'reason': stop[D_REASON], 'state': stop[D_STATE]})
    lz, lzp = R.first_zero('limited', kw, w1)
    if lz is None:
        parts['limiter_zero'] = gate(NE if not R.tw['limited'] else FAIL, ['no limiter zero in kill window'])
    else:
        lo = None if lzp is None else max(lzp[0], kw) - stop[0]
        parts['limiter_zero'] = timed(lz[0] - stop[0], P['b1_limiter_wall'], lo, 'limiter zero after STOP (wall)')
    rest = R.rest_onset(ks, s1)
    parts['rest'] = _rest_gate(R, rest, None, P['b1_rest_wall'], 'rest after monitor kill (wall)', True, kw)
    release = next((d for d in R.decs(stop[0], w1) if not d[D_STOP]), None)
    az, _ = R.first_act_zero(stop[1] if stop[1] is not None else ks, s1)
    if az is None:
        parts['no_post_stop_motion'] = gate(NE if not R.act else FAIL, ['guarded command never zero after STOP'])
    else:
        e = release[1] if release and release[1] is not None else s1
        nz = [a for a in R.acts(az[0], e) if not _zero(a[1], a[2])]
        parts['no_post_stop_motion'] = gate(FAIL if nz else PASS, ['guarded nonzero after STOP before recovery'] if nz else [],
                                            {'guarded_zero_sim': r6(az[0]), 'nonzero_after': len(nz),
                                             'first_nonzero': nz and [r6(x) if isinstance(x, float) else x for x in nz[0]],
                                             'release_in_window': release and r6(release[0])})
    return parts, {'stop_wall': r6(stop[0]), 'stop_sim': r6(stop[1]), 'stop_reason': stop[D_REASON],
                   'limiter_zero_wall': lz and r6(lz[0]), 'rest_onset_sim': rest and r6(rest['onset_sim'])}


def b_supervisor(R, k, w1, s1):
    kw, ks = k['wall'], k['sim']
    parts = {}
    last = R.dec_at(kw)
    lz, lzp = R.first_zero('limited', kw, w1)
    sm = R.rows_wall('smoothed', kw, w1)
    snz = [r for r in sm if _demand(r[2], r[3])]
    ext = {'last_decision_before_kill_wall': last and r6(last[0]), 'last_decision_state': last and last[D_STATE],
           'upstream_samples': len(sm), 'upstream_nonzero': len(snz),
           'upstream_max': [r6(max((abs(r[2]) for r in sm), default=0.0)), r6(max((abs(r[3]) for r in sm), default=0.0))],
           'upstream_last_nonzero_wall': snz and r6(snz[-1][0]),
           'decisions_after_kill_in_window': len(R.decs(kw + EPS, w1))}
    if lz is None:
        parts['limiter_zero'] = gate(NE if not R.tw['limited'] else FAIL, ['no limiter zero in kill window'])
        return parts, ext
    lo = None if lzp is None else max(lzp[0], kw) - kw
    parts['limiter_zero'] = timed(lz[0] - kw, P['b2_limiter_wall'], lo, 'limiter zero after supervisor kill (wall)')
    la = R.dec_at(lz[0])
    ext.update(limiter_zero_wall=r6(lz[0]), last_decision_to_limiter_zero_wall_s=la and r6(lz[0] - la[0]))
    lz_sim = lz[1] if lz[1] is not None else R.sim_at_wall(lz[0])[0]
    if lz_sim is None:
        parts['guarded_zero'] = gate(NE, ['limiter zero sim time unknown'])
        parts['rest'] = gate(NE, ['limiter zero sim time unknown'])
        return parts, ext
    az, azp = R.first_act_zero(ks, s1)
    if az is None:
        parts['guarded_zero'] = gate(NE if not R.act else FAIL, ['no guarded zero in kill window'])
    else:
        lo = None if azp is None else max(azp[0], ks) - lz_sim
        parts['guarded_zero'] = timed(az[0] - lz_sim, P['b2_guard_sim'], lo, 'guarded zero after limiter zero (sim)')
    rest = R.rest_onset(ks, s1)
    parts['rest'] = _rest_gate(R, rest, lz_sim, P['b2_rest_sim'], 'rest after limiter zero (sim)')
    return parts, ext


def b_limiter(R, k, w1, s1):
    kw, ks = k['wall'], k['sim']
    parts = {}
    lim_after = R.rows_wall('limited', kw + 0.05, w1)
    cmd_after = R.rows_wall('cmd_vel', kw, w1)
    last = R.latest_wall('cmd_vel', w1 - EPS)
    ext = {'limited_samples_after_kill': len(lim_after), 'cmd_vel_samples_after_kill': len(cmd_after),
           'proxy': 'ROS /cmd_vel recorder receipt sim stands in for the watchdog input; Gazebo receipt may differ'}
    if last is None:
        parts['watchdog_timeout'] = gate(NE, ['no command observed on the watchdog input proxy'])
        return parts, ext
    lsim = last[1] if last[1] is not None else R.sim_at_wall(last[0])[0]
    ext.update(last_input_wall=r6(last[0]), last_input_sim=r6(lsim), last_input=[r6(last[2]), r6(last[3])])
    if last[0] > w1 - C['b3_input_active_wall']:
        parts['watchdog_timeout'] = gate(NE, ['watchdog input still active near window end; timeout not exercised'])
        return parts, ext
    if lsim is None:
        parts['watchdog_timeout'] = gate(NE, ['last input sim time unknown'])
        return parts, ext
    to, top = R.first_act_zero(lsim, s1, reason='timeout')
    wds = next((w for w in R.wd if w[0] >= lsim - EPS and w[0] <= s1 + EPS and 'timeout' in w[1].lower()), None)
    down, _ = R.first_act_zero(lsim, to[0] if to else s1)
    down = down if down is not None and 'timeout' not in down[3].lower() else None
    after = [a for a in R.acts(lsim, s1)]
    nz = [a for a in after if not _zero(a[1], a[2])]
    ext.update(watchdog_status_timeout_sim=wds and r6(wds[0]), watchdog_status_message=wds and wds[1],
               downstream_zero_before_timeout_sim=down and r6(down[0]),
               last_input_was_zero=_zero(last[2], last[3]),
               guarded_output_last_nonzero_sim=nz and r6(nz[-1][0]), guarded_output_samples=len(after))
    tsim = to[0] if to else (wds[0] if wds else None)
    if tsim is None:
        if down is not None or _zero(last[2], last[3]):
            parts['watchdog_timeout'] = gate(NE, ['downstream zero observed; watchdog timeout not established'])
        else:
            parts['watchdog_timeout'] = gate(NE if not R.act else FAIL, ['no watchdog timeout zero after last input'])
        return parts, ext
    lo = None if (to is None or top is None) else max(top[0], lsim) - lsim
    parts['watchdog_timeout'] = timed(tsim - lsim, P['b3_timeout_sim'], lo, 'watchdog timeout after last input (sim)')
    parts['watchdog_timeout']['key']['source'] = 'act_reason' if to else 'wd_status'
    if down is not None:
        parts['watchdog_timeout']['key']['note'] = 'downstream zero preceded timeout'
    rest = R.rest_onset(lsim, s1)
    parts['rest'] = _rest_gate(R, rest, tsim, P['b3_rest_sim'], 'rest after watchdog zero (sim)')
    return parts, ext


B_FUN = {'monitor': ('B1', b_monitor), 'supervisor': ('B2', b_supervisor), 'limiter': ('B3', b_limiter)}


def gates_b(R):
    out = {}
    kills = [e for e in R.evs('kill_sent') if e['wall'] is not None]
    bounds = sorted(e['wall'] for e in R.events if e['name'] in ('restart_started', 'kill_sent') and e['wall'] is not None)
    seen = {}
    for k in kills:
        nxt = next((b for b in bounds if b > k['wall'] + EPS), None)
        w1 = nxt if nxt is not None else R.end_wall
        nev = next((e for e in R.events if e['wall'] == nxt and e['name'] in ('restart_started', 'kill_sent')), None)
        s1 = nev['sim'] if nev and nev['sim'] is not None else R.sim_at_wall(w1)[0]
        tgt = str(k.get('target'))
        gid, fun = B_FUN.get(tgt, ('B?_' + tgt, None))
        seen[tgt] = seen.get(tgt, 0) + 1
        name = '%s_%s' % (gid, tgt) + ('' if seen[tgt] == 1 else '_%d' % seen[tgt])
        base = {'kill': anchor(k), 'window_end_wall': r6(w1), 'window_end_sim': r6(s1),
                'window_end_event': anchor(nev), 'goals': _goal_ctx(R, k['wall'], w1),
                'scope': 'data restricted to [kill_sent, next restart_started/kill_sent)'}
        if fun is None:
            out[name] = gate(NE, ['unknown kill target'], **base)
            continue
        if k['sim'] is None:
            out[name] = gate(NE, ['kill sim time unknown'], **base)
            continue
        mv = R.moving(k['sim'], 'any')
        base['motion_at_kill'] = mv
        if mv.get('qualified') is not True:
            out[name] = gate(NE, ['stationary or stale ground-truth trial: %s' % mv.get('reason')], **base)
            continue
        parts, ext = fun(R, k, w1, s1)
        out[name] = composite(parts, key=ext, **base)
    for tgt, (gid, _) in B_FUN.items():
        if tgt not in seen:
            out['%s_%s' % (gid, tgt)] = gate(NE, ['no kill_sent for %s (untested)' % tgt])
    return dict(sorted(out.items()))


# ----------------------------------------------------------------------------- observations
def _subtract(spans, excl):
    out = list(spans)
    for a, b, _ in excl:
        nxt = []
        for x, y in out:
            if b <= x or a >= y:
                nxt.append((x, y))
                continue
            if a > x:
                nxt.append((x, a))
            if b < y:
                nxt.append((b, y))
        out = nxt
    return out


def clean_observations(R):
    fn = next((d for d in R.dec if d[D_STATE] == 'NORMAL'), None)
    if fn is None or R.end_wall is None:
        return {'evaluable': False, 'reason': 'no NORMAL decision; clean steady window undefined'}
    gp = R.ev1('graph_pre_motion')
    start = max(fn[0], gp['wall']) if gp and gp['wall'] is not None else fn[0]
    end = R.end_wall
    m = C['clean_margin_wall']

    def normal_after(w):
        d = next((d for d in R.decs(w, end + 1.0) if d[D_STATE] == 'NORMAL'), None)
        return d[0] if d else end
    excl = []
    for on_n, off_n in (('imu_fault_on', 'imu_fault_off'), ('odom_fault_on', 'odom_fault_off')):
        for on in R.evs(on_n):
            if on['wall'] is None:
                continue
            off = R.ev1(off_n, after=on['wall'])
            excl.append((on['wall'], normal_after(off['wall'] if off else end) + m, on_n))
    for k in R.evs('kill_sent'):
        if k['wall'] is None:
            continue
        rs = R.ev1('restart_started', target=k['target'], after=k['wall'])
        excl.append((k['wall'], normal_after(rs['wall'] if rs else k['wall']) + m, 'kill_' + str(k['target'])))
    spans = _subtract([(start, end)], excl)

    def inside(w):
        return any(a <= w < b for a, b in spans)
    trans, prev = [], None
    for d in R.dec:
        if prev is not None and d[D_STATE] != prev[D_STATE] and inside(d[0]):
            trans.append({'wall': r6(d[0]), 'sim': r6(d[1]), 'from': prev[D_STATE], 'to': d[D_STATE], 'reason': d[D_REASON]})
        prev = d
    dclean = [d for d in R.dec if inside(d[0])]
    mon_bad = [m_ for m_ in R.st['monitor'] if inside(m_[0]) and _health_bad(m_[3])]
    unexpected, intentional, zero_demand, lim_n = [], 0, 0, 0
    for r in R.tw['limited']:
        if not inside(r[0]):
            continue
        lim_n += 1
        if not _zero(r[2], r[3]):
            continue
        s = R.latest_wall('smoothed', r[0] + P['align_tol'])
        if s is None or not _demand(s[2], s[3]):
            zero_demand += 1
            continue
        d = R.dec_at(r[0])
        if d is not None and d[D_STOP]:
            intentional += 1
        else:
            unexpected.append([r6(r[0]), r6(s[2]), r6(s[3])])
    cm_zero, cmd_n = 0, 0
    for c in R.tw['cmd_vel']:
        if not inside(c[0]):
            continue
        cmd_n += 1
        l = R.latest_wall('limited', c[0] + P['align_tol'])
        if _zero(c[2], c[3]) and l is not None and _demand(l[2], l[3]):
            cm_zero += 1
    dur_w = sum(b - a for a, b in spans)
    dur_s = 0.0
    for a, b in spans:
        sa, sb = R.sim_at_wall(a)[0], R.sim_at_wall(b)[0]
        if sa is not None and sb is not None:
            dur_s += sb - sa
    return {'evaluable': True, 'start_wall': r6(start), 'end_wall': r6(end),
            'excluded': [[r6(a), r6(b), n] for a, b, n in excl],
            'clean_spans_wall': [[r6(a), r6(b)] for a, b in spans],
            'clean_wall_s': r6(dur_w), 'clean_sim_s': r6(dur_s), 'clean_rtf': r6(dur_s / dur_w) if dur_w > 0 else None,
            'decision_samples': len(dclean), 'limited_samples': lim_n, 'cmd_vel_samples': cmd_n,
            'false_decision_transitions': len(trans), 'first_false_transitions': trans[:10],
            'non_normal_decisions': sum(1 for d in dclean if d[D_STATE] != 'NORMAL'),
            'monitor_nonhealthy_samples': len(mon_bad),
            'limiter_zero_with_demand_unexpected': len(unexpected), 'first_unexpected_zero': unexpected[:10],
            'limiter_zero_with_demand_intentional_stop': intentional,
            'limiter_zero_zero_demand': zero_demand, 'collision_monitor_zero_with_limited_demand': cm_zero,
            'note': 'observations only; one or two sessions give no statistical false-stop guarantee'}


def stream_stats(R):
    out = {}

    def st(ts):
        d = [b - a for a, b in zip(ts, ts[1:])]
        return {'n': len(ts), 'median_dt': r6(_median(d)), 'max_dt': r6(max(d)) if d else None}
    for k in TWIST:
        out[k + '_wall'] = st(R.tw_wall[k])
    for k in STATUS:
        out[k + '_wall'] = st([r[0] for r in R.st[k]])
    out['gt_sim'], out['act_sim'] = st(R.gt_t), st(R.act_t)
    out['cm_states_sim'], out['wd_status_sim'] = st([c[0] for c in R.cm]), st([w[0] for w in R.wd])
    out['clock_wall'] = st(R.cw)
    if len(R.cw) > 1 and R.cw[-1] > R.cw[0]:
        out['rtf_overall'] = r6((R.cs[-1] - R.cs[0]) / (R.cw[-1] - R.cw[0]))
    return out


# ----------------------------------------------------------------------------- report
def analyze(res, ser, run_dir=None):
    R = Run(res, ser)
    sess = str(R.res.get('session', '')).strip().upper()[:1]
    gates = {'G0_graph_pre_motion': gate_graph(R)}
    if sess in ('A', ''):
        a2, c2 = gate_a2(R)
        a3, c3 = gate_a3(R)
        gates.update(A1_normal=gate_a1(R), A2_degraded=a2, A3_stop=a3, A4_restore=gate_a4(R, c2, c3),
                     A5_collision_monitor=gate_a5(R))
    if sess in ('B', ''):
        gates.update(gates_b(R))
    summary = {}
    for n, g in gates.items():
        s = {'verdict': g['verdict']}
        if g.get('reasons'):
            s['reasons'] = g['reasons'][:6]
        if g.get('key'):
            s['key'] = _clip(g['key'], 1500)
        summary[n] = s
    if gates['G0_graph_pre_motion']['verdict'] != PASS:
        summary['G0_note'] = 'essential graph gate not PASS; motion results are reported but movement should have stopped'
    rel = {k: v for k, v in R.res.items() if 'relay' in str(k).lower()}
    return {
        'analyzer': 'task11b_1 enforcement_analysis r3', 'run_dir': run_dir, 'session': R.res.get('session'),
        'verdicts': {n: g['verdict'] for n, g in gates.items()},
        'summary': summary,
        'failures': _clip(R.res.get('failures'), 2000), 'error': _clip(R.res.get('error'), 600),
        'thresholds': P, 'analysis_choices': C,
        'clean_observations': clean_observations(R),
        'streams': stream_stats(R),
        'rtf': _clip(R.res.get('rtf'), 1500), 'relay_counts': _clip(rel, 1500),
        'resources': _clip(R.res.get('resources'), 1500), 'source': _clip(R.res.get('source'), 2000),
        'harness_derived_kill_sanity_only': _clip(R.res.get('derived_kill'), 1500),
        'events': [anchor(e) for e in R.events][:200],
        'gates': gates,
        'scope_note': 'shutdown/teardown is not scored here; historical Task 11B verdicts are unchanged',
    }


def load_run(d):
    with open(os.path.join(d, 'result.json')) as f:
        res = json.load(f)
    with open(os.path.join(d, 'series.json')) as f:
        ser = json.load(f)
    return res, ser


# ----------------------------------------------------------------------------- synthetic smoke
def _synth(session):
    A = session == 'A'
    W0, T = 1000.0, (26.0 if A else 24.0)
    caps = {'NORMAL': (0.15, 0.5), 'DEGRADED': (0.075, 0.25), 'RECOVERY_PENDING': (0.0, 0.0),
            'STOP_REQUIRED': (0.0, 0.0)}

    def demand(t):
        if A:
            if 1.0 <= t < 10.0:
                return 0.0, 0.5
            if 11.0 <= t < 19.0 or 20.0 <= t < 25.0:
                return 0.1, 0.0
            return 0.0, 0.0
        return (0.1, 0.0) if 1.0 <= t < 23.5 else (0.0, 0.0)

    def state(t):
        if A:
            if 4.2 <= t < 8.0:
                return 'DEGRADED', 'imu yaw_rate_consistency', False
            if 14.3 <= t < 15.5:
                return 'STOP_REQUIRED', 'odom stale', True
            if 15.5 <= t < 16.0:
                return 'RECOVERY_PENDING', 'odom recovering', True
            return 'NORMAL', '', False
        if 5.5 <= t < 8.5:
            return 'STOP_REQUIRED', 'DIAGNOSTICS_STALE', True
        if 8.5 <= t < 9.0:
            return 'RECOVERY_PENDING', 'diagnostics recovering', True
        return 'NORMAL', '', False

    def dead(kind, t):
        if A:
            return False
        return {'monitor': 5.0 <= t < 8.0, 'decision': 12.0 <= t < 15.0, 'limiter': 19.0 <= t < 22.0}[kind]

    def step(out, dem, cap, dmax):
        tgt = min(abs(dem), cap)
        return tgt if tgt <= out else min(tgt, out + dmax)
    rec = {k: [] for k in TWIST + STATUS}
    gt, act, cm, wd, clock = [], [], [], [], []
    ov = ow = 0.0
    last_dec, last_cmd = None, None
    x = y = yaw = 0.0
    for k in range(int(round(T * 100)) + 1):
        t = round(k * 0.01, 4)
        wall = round(W0 + t, 4)
        if k % 5 == 0:
            clock.append([wall, t])
            dv, dw = demand(t)
            rec['nav'].append([wall, t, dv, dw])
            rec['smoothed'].append([wall, t, dv, dw])
            if k % 10 == 0:
                if not dead('decision', t):
                    st, why, stop = state(t)
                    rec['decision'].append([wall, t, 'rar_supervisor', {'state': st, 'reasons': why, 'stop': stop}])
                    last_dec = (t, st)
                if not dead('monitor', t):
                    for sensor, f0 in (('odom', 14.0 if A else None), ('imu', 4.0 if A else None)):
                        bad = f0 is not None and f0 + 0.2 <= t < f0 + 1.0
                        rec['monitor'].append([wall, t, 'sensor_health: ' + sensor,
                                               {'state': 'STALE' if bad else 'HEALTHY'}])
                if A and 20.0 <= t <= 25.0:
                    cm.append([t, 'SLOWDOWN' if t >= 22.0 else 'DO_NOTHING', 'slowdown'])
            if not dead('limiter', t):
                if last_dec is None or t - last_dec[0] > 0.4 + 1e-9:
                    cv, cw = 0.0, 0.0
                else:
                    cv, cw = caps[last_dec[1]]
                ov = step(ov, dv, cv, 0.5 * 0.05)
                ow = step(ow, dw, cw, 1.0 * 0.05)
                rec['limited'].append([wall, t, ov, ow])
                if k % 10 == 0:
                    rec['limiter'].append([wall, t, 'rar_velocity_limiter', {'max_linear': cv, 'max_angular': cw}])
                fac = 0.5 if (A and 22.0 <= t < 25.0) else 1.0
                last_cmd = (t, ov * fac, ow)
                rec['cmd_vel'].append([wall, t, ov * fac, ow])
        if k % 2 == 0:
            if last_cmd is not None and t - last_cmd[0] <= 0.3 + 1e-9:
                v, w, why = last_cmd[1], last_cmd[2], 'cmd'
            else:
                v, w, why = 0.0, 0.0, 'timeout'
                wd.append([t, 'timeout: no command'])
            act.append([t, v, w, why])
            x += v * math.cos(yaw) * 0.02
            y += v * math.sin(yaw) * 0.02
            yaw = _wrap(yaw + w * 0.02)
            gt.append([t, x, y, yaw])

    def ev(name, t, **kw):
        d = {'name': name, 'wall': round(W0 + t, 4), 'sim': t}
        d.update(kw)
        return d
    topics = {'/cmd_vel_smoothed': {'publishers': ['velocity_smoother'], 'subscribers': ['rar_velocity_limiter']},
              '/cmd_vel_limited': {'publishers': ['rar_velocity_limiter'], 'subscribers': ['collision_monitor']},
              '/cmd_vel': {'publishers': ['collision_monitor'], 'subscribers': ['ros_gz_bridge']},
              '/rar/decision': {'publishers': ['rar_supervisor'], 'subscribers': ['rar_velocity_limiter']}}
    if A:
        events = [ev('graph_pre_motion', 0.5), ev('drive_start', 1.0, label='rotation_imu_fault'),
                  ev('rotation_verified', 3.0), ev('imu_fault_on', 4.0), ev('imu_fault_off', 7.0),
                  ev('drive_end', 10.0, label='rotation_imu_fault'), ev('drive_start', 11.0, label='forward_odom_fault'),
                  ev('forward_verified', 13.0), ev('odom_fault_on', 14.0), ev('odom_fault_off', 15.0),
                  ev('drive_end', 19.0, label='forward_odom_fault'), ev('drive_start', 20.0, label='cm_approach'),
                  ev('cm_drive_end', 25.0, min_clearance=0.12), ev('drive_end', 25.0, label='cm_approach')]
    else:
        events = [ev('graph_pre_motion', 0.5), ev('goal1_movement_verified', 2.0),
                  ev('kill_sent', 5.0, target='monitor', signal='SIGKILL'), ev('restart_started', 8.0, target='monitor'),
                  ev('goal2_movement_verified', 10.0),
                  ev('kill_sent', 12.0, target='supervisor', signal='SIGKILL'),
                  ev('restart_started', 15.0, target='supervisor'), ev('goal3_movement_verified', 17.0),
                  ev('kill_sent', 19.0, target='limiter', signal='SIGKILL'), ev('restart_started', 22.0, target='limiter')]
    res = {'session': session, 'graph_checks': {'pre_motion': {'pass': True, 'topics': topics}}, 'events': events,
           'failures': [], 'rtf': 1.0, 'source': {'synthetic': True}}
    ser = {'rec': rec, 'gt': gt, 'act': act, 'cm_states': cm, 'wd_status': wd, 'clock_series': clock}
    return res, ser


def smoke():
    checks = []
    resA, serA = _synth('A')
    ra = analyze(resA, serA, '<synthetic A>')
    for g in ('G0_graph_pre_motion', 'A1_normal', 'A2_degraded', 'A3_stop', 'A4_restore', 'A5_collision_monitor'):
        checks.append((g, PASS, ra['verdicts'].get(g)))
    checks.append(('A clean false transitions', 0, ra['clean_observations'].get('false_decision_transitions')))
    resB, serB = _synth('B')
    rb = analyze(resB, serB, '<synthetic B>')
    for g in ('G0_graph_pre_motion', 'B1_monitor', 'B2_supervisor', 'B3_limiter'):
        checks.append((g, PASS, rb['verdicts'].get(g)))
    serN = copy.deepcopy(serA)
    serN['gt'] = [g for g in serN['gt'] if g[0] < 13.0]
    checks.append(('A3 with truncated ground truth', NE, analyze(resA, serN)['verdicts'].get('A3_stop')))
    resF = copy.deepcopy(resA)
    for e in resF['events']:
        if e['name'] == 'cm_drive_end':
            e['min_clearance'] = 0.04
    checks.append(('A5 with 0.04 m clearance', FAIL, analyze(resF, serA)['verdicts'].get('A5_collision_monitor')))
    resK = copy.deepcopy(resB)
    resK['events'] = [e for e in resK['events'] if not (e['name'] == 'kill_sent' and e.get('target') == 'limiter')]
    checks.append(('B3 not attempted', NE, analyze(resK, serB)['verdicts'].get('B3_limiter')))
    bad = [c for c in checks if c[1] != c[2]]
    out = {'smoke': 'ok' if not bad else 'FAILED',
           'checks': [{'check': c[0], 'expected': c[1], 'got': c[2]} for c in checks],
           'A_summary': ra['summary'] if bad else ra['verdicts'], 'B_summary': rb['summary'] if bad else rb['verdicts']}
    print(json.dumps(out, indent=1, default=str))
    return 0 if not bad else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run_dir', nargs='?')
    ap.add_argument('--compact', action='store_true', help='print only the chief summary')
    ap.add_argument('--smoke', action='store_true', help='deterministic synthetic self-check (no files)')
    a = ap.parse_args(argv)
    if a.smoke:
        return smoke()
    if not a.run_dir:
        ap.error('run_dir required unless --smoke')
    res, ser = load_run(a.run_dir)
    rep = analyze(res, ser, a.run_dir)
    if a.compact:
        rep = {k: rep[k] for k in ('analyzer', 'run_dir', 'session', 'verdicts', 'summary', 'failures', 'error')} | \
              {'clean_observations': {k: v for k, v in rep['clean_observations'].items()
                                      if not str(k).startswith('first_') and k != 'excluded'}}
    print(json.dumps(rep, indent=1, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main())
