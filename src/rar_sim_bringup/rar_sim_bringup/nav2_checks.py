"""Task 6 pure logic: map loading, map/world alignment, pose errors, launch-log classification, and the
pre-registered Nav2 acceptance checks (results/task6/PREREGISTRATION.md). No ROS imports.
"""

import math
import os
import re

import yaml

from rar_sim_bringup.motion_stats import angle_diff

PILLARS = [(x, y) for x in (-1.1, 0.0, 1.1) for y in (-1.1, 0.0, 1.1)]   # world cylinders, r = 0.15 m
PILLAR_RADIUS = 0.15
ROBOT_RADIUS = 0.22                       # nav2 costmap robot_radius
SCAN_OFFSET_X = -0.064                    # base_footprint -> base_scan (URDF and SDF agree in x)
START_POSE = (-2.0, -0.5, 0.0)
GOAL_POSE = (-1.4, -0.5, 0.0)
MANAGED_NODES = ('map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server', 'route_server',
                 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor',
                 'docking_server')
V_MAX, W_MAX = 0.15, 0.5                 # params/nav2_params.yaml velocity_smoother bounds
VELOCITY_TIMEOUT = 0.5

NAV = {                                   # pre-registered tolerances (PREREGISTRATION.md)
    'scan_median_err': 0.05, 'scan_within': 0.10, 'scan_within_frac': 0.80,
    'init_pos': 0.10, 'init_yaw': 0.05,
    'odom_tf_rate_hz': 1000.0 / 36.0, 'odom_tf_rate_rel': 0.10,
    'odom_tf_lag': 0.1, 'map_odom_stamp': (-0.5, 1.1),
    'rtf_min': 0.8, 'rest_disp': 0.005,
    'wd_zero_after': VELOCITY_TIMEOUT + 0.25, 'wd_settle': 1.5, 'wd_hold': 1.0, 'wd_min_disp': 0.05,
    'goal_pos': 0.30, 'goal_yaw': 0.30, 'loc_pos': 0.10, 'loc_yaw': 0.05, 'goal_time': 30.0,
    'clearance': ROBOT_RADIUS, 'post_settle': 2.0, 'post_quiet': 1.0, 'settle_v': 0.01,
    'cmd_eps': 1e-6,
    # Amendment 1 (EXPLORATORY, after dev runs; PREREGISTRATION.md)
    'a1_scan_median_err': 0.075, 'a1_scan_min_signed': -0.025,
}


# ---------------------------------------------------------------------------------------------------
# Map
# ---------------------------------------------------------------------------------------------------

def read_pgm(path):
    """Binary PGM (P5, 8-bit) with comments -> (width, height, bytes); row 0 is the top of the image."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        ch = data[i:i + 1]
        if ch == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
        elif ch.isspace():
            i += 1
        else:
            j = i
            while not data[j:j + 1].isspace():
                j += 1
            tokens.append(data[i:j])
            i = j
    if tokens[0] != b'P5' or int(tokens[3]) > 255:
        raise ValueError('only 8-bit binary PGM is supported')
    w, h = int(tokens[1]), int(tokens[2])
    return w, h, data[i + 1:i + 1 + w * h]


class OccupancyMap:
    """map_server semantics for mode 'trinary', negate 0: occupied if (255 - p)/255 > occupied_thresh."""

    def __init__(self, yaml_path):
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        self.meta = meta
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        if float(meta['origin'][2]) != 0.0 or int(meta.get('negate', 0)) != 0:
            raise ValueError('rotated or negated maps are not supported')
        img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(yaml_path), meta['image'])
        self.w, self.h, self.px = read_pgm(img)
        occ_t, free_t = float(meta['occupied_thresh']), float(meta['free_thresh'])
        self.state = bytearray(self.w * self.h)  # 0 unknown, 1 free, 2 occupied
        for k, p in enumerate(self.px):
            o = (255 - p) / 255.0
            self.state[k] = 2 if o > occ_t else (1 if o < free_t else 0)

    def cell(self, x, y):
        c = int(math.floor((x - self.ox) / self.res))
        r_from_bottom = int(math.floor((y - self.oy) / self.res))
        if not (0 <= c < self.w and 0 <= r_from_bottom < self.h):
            return None
        return (self.h - 1 - r_from_bottom) * self.w + c

    def occupied(self, x, y):
        k = self.cell(x, y)
        return k is not None and self.state[k] == 2

    def occupied_points(self):
        pts = []
        for k, s in enumerate(self.state):
            if s == 2:
                r, c = divmod(k, self.w)
                pts.append((self.ox + (c + 0.5) * self.res, self.oy + (self.h - 1 - r + 0.5) * self.res))
        return pts

    def raycast(self, x, y, angle, max_range):
        """Distance to the first occupied cell along the ray (step res/4), or None if none within max_range."""
        step = self.res / 4.0
        d = 0.0
        ca, sa = math.cos(angle), math.sin(angle)
        while d <= max_range:
            if self.occupied(x + d * ca, y + d * sa):
                return d
            d += step
        return None


def pillar_alignment(occ_points, radius=0.3):
    """Per pillar: centroid offset (dx, dy) of occupied cells within `radius` of the world pillar centre."""
    out = []
    for cx, cy in PILLARS:
        near = [p for p in occ_points if math.hypot(p[0] - cx, p[1] - cy) < radius]
        if not near:
            out.append({'pillar': (cx, cy), 'n': 0, 'offset': None})
            continue
        mx = sum(p[0] for p in near) / len(near)
        my = sum(p[1] for p in near) / len(near)
        out.append({'pillar': (cx, cy), 'n': len(near), 'offset': (mx - cx, my - cy)})
    return out


def scan_vs_map(omap, pose, angle_min, angle_inc, ranges, range_min, range_max):
    """Compare a measured scan with the map ray-cast from the scanner pose implied by base pose (x, y, yaw)."""
    x, y, yaw = pose
    sx, sy = x + SCAN_OFFSET_X * math.cos(yaw), y + SCAN_OFFSET_X * math.sin(yaw)
    errs = []
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min <= r <= range_max):
            continue
        exp = omap.raycast(sx, sy, yaw + angle_min + i * angle_inc, range_max)
        if exp is not None:
            errs.append(abs(r - exp))
    if not errs:
        return {'n': 0, 'median': None, 'frac_within': 0.0}
    errs.sort()
    return {'n': len(errs), 'median': errs[len(errs) // 2], 'p90': errs[int(0.9 * (len(errs) - 1))],
            'frac_within': sum(1 for e in errs if e <= NAV['scan_within']) / len(errs)}


def scan_vs_map_signed(omap, pose, angle_min, angle_inc, ranges, range_min, range_max):
    """Diagnostic: signed errors (measured - expected) for the boundary ray-cast and for a variant that ends the ray
    at the centre of the first occupied cell, to separate grid quantization from misalignment."""
    x, y, yaw = pose
    sx, sy = x + SCAN_OFFSET_X * math.cos(yaw), y + SCAN_OFFSET_X * math.sin(yaw)
    signed, centre, signed_idx = [], [], []
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min <= r <= range_max):
            continue
        a = yaw + angle_min + i * angle_inc
        exp = omap.raycast(sx, sy, a, range_max)
        if exp is None:
            continue
        signed.append(r - exp)
        signed_idx.append((r - exp, i))
        k = omap.cell(sx + (exp + 1e-6) * math.cos(a), sy + (exp + 1e-6) * math.sin(a))
        rr, cc = divmod(k, omap.w)
        cx, cy = omap.ox + (cc + 0.5) * omap.res, omap.oy + (omap.h - 1 - rr + 0.5) * omap.res
        centre.append(r - math.hypot(cx - sx, cy - sy))

    def stats(v):
        if not v:
            return None
        s = sorted(v)
        a = sorted(abs(e) for e in v)
        return {'median_signed': s[len(s) // 2], 'mean_signed': sum(v) / len(v), 'median_abs': a[len(a) // 2],
                'frac_abs_within_0p10': sum(1 for e in a if e <= 0.10) / len(a)}
    sectors = {}
    for name, lo_, hi_ in (('front', -45, 45), ('left', 45, 135), ('back', 135, 225), ('right', 225, 315)):
        vals = [e for e, i in signed_idx if lo_ <= (math.degrees(angle_min + i * angle_inc) % 360 + 45) % 360 - 45 < hi_]
        vals.sort()
        sectors[name] = {'n': len(vals), 'median_signed': vals[len(vals) // 2] if vals else None}
    return {'boundary': stats(signed), 'cell_centre': stats(centre), 'sectors': sectors}


# ---------------------------------------------------------------------------------------------------
# Poses and paths
# ---------------------------------------------------------------------------------------------------

def pose_error(a, b):
    """(position error, heading error) between (x, y, yaw) poses; heading wrapped to (-pi, pi]."""
    return math.hypot(a[0] - b[0], a[1] - b[1]), angle_diff(a[2], b[2])


def path_clearance(points):
    """Minimum distance from the robot centre path to any pillar surface, minus nothing (raw surface distance)."""
    return min(math.hypot(px - cx, py - cy) - PILLAR_RADIUS for px, py in points for cx, cy in PILLARS)


def max_abs_cmd(cmds):
    """cmds: list of (t, v, w) -> (max |v|, max |w|)."""
    if not cmds:
        return 0.0, 0.0
    return max(abs(c[1]) for c in cmds), max(abs(c[2]) for c in cmds)


def is_zero(cmd):
    return abs(cmd[1]) <= NAV['cmd_eps'] and abs(cmd[2]) <= NAV['cmd_eps']


# ---------------------------------------------------------------------------------------------------
# Launch log
# ---------------------------------------------------------------------------------------------------

ANSI = re.compile(r'\x1b\[[0-9;]*m')
DIED = re.compile(r'process has died \[pid (\d+), exit code (-?\d+), cmd \'(\S+)')


def classify_launch_log(lines, expected_kill=()):
    """Shutdown classification (PREREGISTRATION.md D). expected_kill: executable substrings killed on purpose."""
    clean = [ANSI.sub('', ln) for ln in lines]
    died = []
    for ln in clean:
        m = DIED.search(ln)
        if m:
            died.append({'pid': int(m.group(1)), 'code': int(m.group(2)), 'exe': os.path.basename(m.group(3))})
    unexpected = [d for d in died if d['code'] != -2 and not any(k in d['exe'] for k in expected_kill)]
    hang = [ln.strip() for ln in clean if 'failed to terminate' in ln or 'escalating to' in ln]
    started = sum(1 for ln in clean if 'process started with pid' in ln)
    finished = sum(1 for ln in clean if 'process has finished cleanly' in ln)
    return {'started': started, 'finished_cleanly': finished, 'died': died,
            'died_sigint': sum(1 for d in died if d['code'] == -2), 'unexpected_exits': unexpected,
            'hang_lines': hang, 'ok': not unexpected and not hang}


def message_filter_warnings(lines, after_marker='lifecycle_manager_navigation]: Managed nodes are active'):
    """Count message-filter drop / TF extrapolation warnings after the navigation stack became active."""
    clean = [ANSI.sub('', ln) for ln in lines]
    start = next((i for i, ln in enumerate(clean) if after_marker in ln), None)
    if start is None:
        return {'active_marker_found': False, 'count': None, 'first': []}
    hits = [ln.strip() for ln in clean[start:] if re.search(r'Message Filter dropping|extrapolation', ln)]
    return {'active_marker_found': True, 'count': len(hits), 'first': hits[:5]}


# ---------------------------------------------------------------------------------------------------
# Evaluation
# ---------------------------------------------------------------------------------------------------

def _chk(cid, name, ok, value, limit, info=False):
    """info=True: reported, but not part of the motion gate (pre-registered checks superseded by Amendment 1)."""
    return {'id': cid, 'name': name, 'pass': bool(ok), 'value': value, 'limit': limit, 'info': info}


def gate_passes(checks):
    return bool(checks) and all(c['pass'] for c in checks if not c.get('info'))


def evaluate_stationary(m):
    t = NAV
    c = []
    lc = m['lifecycle']
    c.append(_chk('S1', 'lifecycle_all_active', all(lc.get(n) == 'active' for n in MANAGED_NODES), lc, 'active'))
    c.append(_chk('S2', 'navigate_to_pose_available', m['action_available'], m['action_available'], True))
    mp = m['map']
    c.append(_chk('S3', 'map_matches_file', mp is not None and mp['width'] == 384 and mp['height'] == 384
                  and abs(mp['resolution'] - 0.05) < 1e-6 and abs(mp['origin'][0] + 10) < 1e-6
                  and abs(mp['origin'][1] + 10) < 1e-6 and mp.get('data_matches_file', False), mp, '384x384, 0.05, -10,-10'))
    sv = m['scan_vs_map']
    c.append(_chk('S4_prereg', 'scan_matches_map_at_gt_pose', sv['median'] is not None and sv['median'] <= t['scan_median_err']
                  and sv['frac_within'] >= t['scan_within_frac'], sv,
                  [t['scan_median_err'], t['scan_within'], t['scan_within_frac']], info=True))
    sg = (m.get('diagnostics') or {}).get('scan_signed', {}).get('boundary') or {}
    c.append(_chk('S4', 'scan_matches_map_amendment1', sv['median'] is not None and sv['median'] <= t['a1_scan_median_err']
                  and sv['frac_within'] >= t['scan_within_frac'] and sg.get('median_signed', -1) >= t['a1_scan_min_signed'],
                  {'median_abs': sv['median'], 'frac_within': sv['frac_within'], 'median_signed': sg.get('median_signed')},
                  [t['a1_scan_median_err'], t['scan_within_frac'], t['a1_scan_min_signed']]))
    pe, ye = m['amcl_vs_gt_init']
    c.append(_chk('S5', 'initial_amcl_vs_gt', pe <= t['init_pos'] and abs(ye) <= t['init_yaw'], [pe, ye],
                  [t['init_pos'], t['init_yaw']]))
    tf = m['tf']
    rate = tf['child_rates'].get('base_footprint')
    c.append(_chk('S6', 'tf_lookups_unique_parents_odom_rate', all(tf['lookups'].values()) and not tf['multi_parent']
                  and rate is not None and abs(rate - t['odom_tf_rate_hz']) <= t['odom_tf_rate_rel'] * t['odom_tf_rate_hz'],
                  {'lookups': tf['lookups'], 'multi_parent': tf['multi_parent'], 'odom_rate': rate}, 'unique, ~27.8 Hz'))
    lo, hi = t['map_odom_stamp']
    c.append(_chk('S7_prereg', 'tf_stamps_vs_probe_clock', tf['odom_lag'] is not None and tf['odom_lag'] <= t['odom_tf_lag']
                  and tf['map_odom_minus_clock'] is not None and lo <= tf['map_odom_minus_clock'] <= hi,
                  {'odom_lag': tf['odom_lag'], 'map_odom_minus_clock': tf['map_odom_minus_clock']},
                  [t['odom_tf_lag'], t['map_odom_stamp']], info=True))
    d = m.get('diagnostics') or {}
    po, pm = d.get('odom_tf_stamp_in_odom_msgs', [0, 0]), d.get('map_odom_stamp_eq_scan_stamp_plus_1s', [0, 0])
    c.append(_chk('S7', 'tf_stamps_vs_source_amendment1', pm[1] > 0 and pm[0] == pm[1] and po[1] > 0 and po[0] == po[1]
                  and bool(d.get('map_base_scan_at_scan_stamp')) and tf['odom_lag'] is not None
                  and tf['odom_lag'] <= t['odom_tf_lag'],
                  {'map_odom=scan+1s': pm, 'odom_tf_in_odom': po, 'map_base_scan_at_scan_stamp': d.get('map_base_scan_at_scan_stamp'),
                   'odom_lag': tf['odom_lag']}, 'all matched, lag <= 0.1 s'))
    cv = m['cmd_vel_graph']
    c.append(_chk('S8', 'single_cmd_vel_owner', cv['publishers'] == ['collision_monitor']
                  and cv['types'] == ['geometry_msgs/msg/Twist'] and cv['subscribers'] == ['ros_gz_bridge'], cv,
                  'collision_monitor -> ros_gz_bridge, Twist'))
    q = m['scan_qos']
    c.append(_chk('S9', 'scan_qos_compatible', q['publisher'] == ['RELIABLE']
                  and all(s in ('RELIABLE', 'BEST_EFFORT') for s in q['subscribers']) and q['subscribers'], q, 'compatible'))
    mf = m['message_filter']
    c.append(_chk('S10', 'no_message_filter_drops', mf['active_marker_found'] and mf['count'] == 0, mf, 0))
    c.append(_chk('S11', 'rtf', m['rtf'] >= t['rtf_min'], m['rtf'], t['rtf_min']))
    c.append(_chk('S12', 'at_rest', m['rest_disp'] <= t['rest_disp'] and m['nonzero_cmd_vel'] == 0,
                  [m['rest_disp'], m['nonzero_cmd_vel']], [t['rest_disp'], 0]))
    return c


def evaluate_watchdog(m):
    t = NAV
    c = []
    dz = m['zero_after_last_input']
    c.append(_chk('W1', 'zero_cmd_after_stale_input', dz is not None and dz <= t['wd_zero_after'], dz, t['wd_zero_after']))
    st = m['gt_settle_after_last_input']
    c.append(_chk('W2', 'robot_stops_after_stale_input', st is not None and st <= t['wd_settle'] and m['gt_held_still'],
                  [st, m['gt_held_still']], [t['wd_settle'], t['wd_hold']]))
    c.append(_chk('W3', 'command_reached_plant', m['gt_disp_during'] >= t['wd_min_disp'], m['gt_disp_during'],
                  t['wd_min_disp']))
    c.append(_chk('W4', 'no_nonzero_after_zero', m['nonzero_after_zero'] == 0, m['nonzero_after_zero'], 0))
    v, w = m['max_cmd']
    c.append(_chk('W5', 'cmd_within_bounds', v <= V_MAX + 1e-6 and w <= W_MAX + 1e-6, [v, w], [V_MAX, W_MAX]))
    return c


def evaluate_goal(m):
    t = NAV
    c = []
    c.append(_chk('G1', 'result_succeeded', m['status'] == 'SUCCEEDED', m['status'], 'SUCCEEDED'))
    pe, ye = m['final_gt_vs_goal']
    c.append(_chk('G2', 'final_position_error', pe <= t['goal_pos'], pe, t['goal_pos']))
    c.append(_chk('G3', 'final_heading_error', abs(ye) <= t['goal_yaw'], ye, t['goal_yaw']))
    lp, ly = m['final_amcl_vs_gt']
    c.append(_chk('G4_prereg', 'last_amcl_pose_vs_final_gt', lp <= t['loc_pos'] and abs(ly) <= t['loc_yaw'], [lp, ly],
                  [t['loc_pos'], t['loc_yaw']], info=True))
    a, b = m.get('amcl_vs_gt_time_matched'), m.get('tf_estimate_vs_gt')
    ok = a is not None and b is not None and all(e[0] <= t['loc_pos'] and abs(e[1]) <= t['loc_yaw'] for e in (a, b))
    c.append(_chk('G4', 'localization_error_amendment2', ok, {'amcl_time_matched': a, 'tf_estimate_vs_gt': b},
                  [t['loc_pos'], t['loc_yaw']]))
    c.append(_chk('G5', 'time_to_goal', m['time_to_goal'] is not None and m['time_to_goal'] <= t['goal_time'],
                  m['time_to_goal'], t['goal_time']))
    c.append(_chk('G6', 'pillar_clearance', m['clearance'] >= t['clearance'], m['clearance'], t['clearance']))
    c.append(_chk('G7', 'motion_ceases_after_result', m['post_settle'] is not None and m['post_settle'] <= t['post_settle']
                  and m['last_cmd_zero'] and m['nonzero_after_quiet'] == 0,
                  [m['post_settle'], m['last_cmd_zero'], m['nonzero_after_quiet']],
                  [t['post_settle'], True, 0]))
    v, w = m['max_cmd']
    c.append(_chk('G8', 'cmd_within_bounds', v <= V_MAX + 1e-6 and w <= W_MAX + 1e-6, [v, w], [V_MAX, W_MAX]))
    c.append(_chk('G9', 'plan_and_feedback', m['plans'] > 0 and m['feedback'] > 0, [m['plans'], m['feedback']], '> 0'))
    c.append(_chk('G10', 'rtf_during_goal', m['rtf'] >= t['rtf_min'], m['rtf'], t['rtf_min']))
    return c
