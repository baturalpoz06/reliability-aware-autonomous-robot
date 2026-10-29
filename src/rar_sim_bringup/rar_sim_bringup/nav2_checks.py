"""Task 6 pure logic: map loading, map/world alignment, pose errors, launch-log classification, and the
pre-registered Nav2 acceptance checks (results/task6/PREREGISTRATION.md). No ROS imports.
"""

import math
import os
import re

import yaml

from rar_sim_bringup.motion_stats import angle_diff, interpolate_pose

PILLARS = [(x, y) for x in (-1.1, 0.0, 1.1) for y in (-1.1, 0.0, 1.1)]   # world cylinders, r = 0.15 m
PILLAR_RADIUS = 0.15
ROBOT_RADIUS = 0.22                       # Task 6 pre-registered clearance (G6); Nav2 radius until Task 8 (see below)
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
# Task 7: navigation scenarios (results/task7/PREREGISTRATION.md)
# ---------------------------------------------------------------------------------------------------

# Robot collision geometry in base_footprint (models/turtlebot3_waffle_rar.sdf.xacro), projected on the ground plane as
# (x_min, x_max, y_min, y_max): base box 0.265 x 0.265 m centred at x = -0.064, the two wheel cylinders (r 0.033,
# length 0.018, axis along y at y = +-0.144) and (Task 8) the camera box 0.008 x 0.130 m centred at x = 0.069 (link
# pose 0.069 -0.047, collision offset 0 +0.047), whose front face is 4.5 mm ahead of the base box. LiDAR (cylinder
# r 0.0508 at x = -0.052) and casters lie inside the box. All collision bodies are below the 0.5 m pillar height, so
# the 2D projection is exact for pillar contact. Task 7 clearances were computed without the camera box.
FOOTPRINT_RECTS = ((-0.1965, 0.0685, -0.1325, 0.1325),
                   (-0.033, 0.033, 0.135, 0.153),
                   (-0.033, 0.033, -0.153, -0.135),
                   (0.065, 0.073, -0.065, 0.065))
# Task 8: Nav2 costmap robot_radius. The 16-vertex polygon Nav2 builds from the radius (before its 0.01 m padding) has
# apothem r cos(pi/16), which contains the farthest collision point (rear box corners, 0.2370 m).
# Task 8.2: 0.27 instead of 0.25 (provisional). Under MPPI's centre-cell rule (consider_footprint false) 0.25 admits a
# modeled rear-corner graze of up to 0.0195 m at pillars; 0.27 closed it for pillars but not for flat walls or box
# corners (-0.025 m modeled). Task 8.3 (user decision, results/task8_3/PREREGISTRATION.md): 0.30. A discretization
# closure in the model is not a safety margin.
NAV2_ROBOT_RADIUS = 0.30

# Pre-registered scenarios. Poses are (x, y, yaw) in map = world. start is the spawn pose and the AMCL prior.
SCENARIOS = {
    'turn': {'start': START_POSE, 'goal': (-2.0, 0.5, math.pi / 2),
             'purpose': 'goal 1.0 m to the left with a +90 deg heading change, in the free west corridor'},
    'around': {'start': START_POSE, 'goal': (-0.55, 0.55, 0.0),
               'purpose': 'goal behind pillar (-1.1, 0): the straight line passes through it, so the robot must '
                          'route around it through a 0.8 m pillar gap'},
    'start2': {'start': (-0.55, -0.55, math.pi / 2), 'goal': (-2.0, -0.5, math.pi),
               'purpose': 'different start pose and orientation (between four pillars, facing +y): +90 deg turn, '
                          'then west through the gap between pillars (-1.1, -1.1) and (-1.1, 0)'},
    # Amendment 1: held out from all development runs (defined before any run with the amended configuration)
    'heldout': {'start': START_POSE, 'goal': (0.55, 0.55, -math.pi / 2),
                'purpose': 'held-out: 2.8 m across the pillar field (straight line blocked by pillar (-1.1, 0)), '
                           'goal between four other pillars, final -90 deg (right) heading'},
}

# Task 8 (results/task8/PREREGISTRATION.md). Added before any Task 8 run; the Task 7 entries above are unchanged.
#   heldout8: drawn by results/task8/select_heldout.py (seed 8, draw 277), never used to select a configuration.
#   unmapped: an obstacle that is in the Gazebo world (spawned by the harness after the stationary checks) but not in
#             the static map; the straight path from start to goal passes through it.
SCENARIOS['heldout8'] = {'start': (0.2, -1.75, 0.26), 'goal': (1.85, 0.5, -2.77),
                         'purpose': 'Task 8 held-out (seeded draw): 2.79 m north-east past pillar (1.1, -1.1), '
                                    'final heading reversed (-3.03 rad change)'}
SCENARIOS['unmapped'] = {'start': (-1.9, -0.7, math.pi / 2), 'goal': (-1.9, 0.9, math.pi / 2),
                         'obstacles': [{'name': 'rar_unmapped_box', 'centre': (-1.85, 0.1), 'size': (0.30, 0.30, 0.50)}],
                         'purpose': 'Task 8: 1.6 m north through the west corridor; an unmapped 0.30 x 0.30 x 0.50 m '
                                    'box blocks the straight path; the east gap (0.45 m to pillar (-1.1, 0)) is too '
                                    'narrow, the west gap (about 0.85 m to the wall) is passable'}
# Task 8.1 (results/task8_1/PREREGISTRATION.md): a legitimate in-place turn, and in-place turns next to pillar (-1.1, 0)
# whose rear-corner sweep (0.237 m) passes 0.033 / 0.013 m from the pillar surface (footprint test F3). The pillar_rot
# starts are deliberately closer to a pillar than the 0.30 m start clearance of the other scenarios.
SCENARIOS['rotate'] = {'start': START_POSE, 'goal': (START_POSE[0], START_POSE[1], 3.0),
                       'purpose': 'Task 8.1: in-place turn of +3.0 rad (legitimate rotation without translation)'}
# Task 8.2 (results/task8_2/PREREGISTRATION.md §2, F4x): pillar_rot_45, sweep clearance 0.063 m (liveness control).
# Task 8.3: pillar_rot_50, sweep clearance 0.113 m (liveness control at robot_radius 0.30).
for _d in (0.42, 0.40, 0.45, 0.50):
    SCENARIOS['pillar_rot_%d' % round(_d * 100)] = {
        'start': (-1.1 + _d, 0.0, math.pi / 2), 'goal': (-1.1 + _d, 0.0, -1.52), 'near_pillar': True,
        'purpose': 'Task 8.1 F3: 3.09 rad clockwise in-place turn, centre %.2f m from pillar (-1.1, 0)' % _d}

# Task 8.3 held-out (results/task8_3/select_heldout.py: seed 83, draw 645; drawn before any 0.30 m run).
SCENARIOS['heldout83'] = {'start': (1.715, -0.895, 2.227), 'goal': (-0.628, -1.623, -1.695),
                          'purpose': 'Task 8.3 held-out (seeded draw): 2.45 m west along the south pillar row, past '
                                     'pillar (0, -1.1) / (1.1, -1.1)'}

# Collision-monitor positive test: spawn facing pillar (-1.1, 0), front face 0.427 m from its surface.
CM_TEST = {'start': (-1.75, 0.0, 0.0), 'pillar': (-1.1, 0.0), 'max_s': 8.0, 'guard': 0.06}

T7 = {                                     # pre-registered limits (PREREGISTRATION.md section 3)
    'goal_pos': 0.15, 'goal_yaw': 0.20,                    # GT final error (gate)
    'checker_pos': 0.10, 'checker_yaw': 0.15,              # goal checker tolerances (informational on GT)
    'pillar_clearance': 0.05, 'map_clearance': 0.05,       # footprint clearance (gate)
    'tilt': 0.05, 'odom_drift_pos': 0.05, 'odom_drift_yaw': 0.05,   # indirect contact indicators (gate)
    'goal_time': 45.0, 'loc_pos': 0.10, 'loc_yaw': 0.05, 'post_settle': 2.0, 'recoveries': 0, 'rtf_min': 0.8,
}


INITIAL_POSE_LINE = re.compile(r'^(\s*)initial_pose: \{[^}]*\}(.*)$', re.MULTILINE)


def with_initial_pose(text, x, y, yaw):
    """Nav2 params text with the single AMCL `initial_pose:` line set to (x, y, yaw); everything else is unchanged.
    Raises unless exactly one such line exists. Used by launch/nav2_headless.launch.py for a non-default start."""
    if len(INITIAL_POSE_LINE.findall(text)) != 1:
        raise RuntimeError('expected exactly one initial_pose line in the Nav2 params file')
    return INITIAL_POSE_LINE.sub(lambda m: '%sinitial_pose: {x: %r, y: %r, z: 0.0, yaw: %r}%s'
                                 % (m.group(1), float(x), float(y), float(yaw), m.group(2)), text)


def footprint_distance(pose, point, rects=FOOTPRINT_RECTS):
    """Distance from a 2D point to the robot collision footprint at base pose (x, y, yaw); 0 if inside."""
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = c * dx + s * dy, -s * dx + c * dy                # point in the robot frame
    best = float('inf')
    for x0, x1, y0, y1 in rects:
        ex = max(x0 - px, 0.0, px - x1)
        ey = max(y0 - py, 0.0, py - y1)
        best = min(best, math.hypot(ex, ey))
    return best


def footprint_pillar_clearance(poses):
    """Minimum distance between the collision footprint and any pillar surface along GT poses (<= 0 is contact).
    Returns (clearance, index of the pose, pillar)."""
    best = (float('inf'), None, None)
    for i, p in enumerate(poses):
        for c in PILLARS:
            if math.hypot(p[0] - c[0], p[1] - c[1]) > 1.0:
                continue
            d = footprint_distance(p, c) - PILLAR_RADIUS
            if d < best[0]:
                best = (d, i, c)
    return best


def footprint_map_clearance(poses, occ_points, res=0.05, radius=1.0):
    """Approximate clearance between the collision footprint and the map's occupied cells (walls and pillars as the
    SLAM map shows them): distance to each cell centre minus half a cell. The map is aligned with the world to about
    0.07 m and its obstacles appear about one cell nearer than the world geometry (docs/NAV2_BRINGUP.md section 2)."""
    best = (float('inf'), None, None)
    for i, p in enumerate(poses):
        for q in occ_points:
            if abs(q[0] - p[0]) > radius or abs(q[1] - p[1]) > radius:
                continue
            d = footprint_distance(p, q) - res / 2
            if d < best[0]:
                best = (d, i, q)
    return best


def box_polygon(centre, size):
    """Axis-aligned box footprint (counter-clockwise corners) of an obstacle {'centre': (x, y), 'size': (sx, sy, sz)}."""
    (cx, cy), hx, hy = centre, size[0] / 2.0, size[1] / 2.0
    return [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]


def robot_polygons(pose, rects=FOOTPRINT_RECTS):
    """The collision rectangles at base pose (x, y, yaw), each as 4 world corners (counter-clockwise)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [[(x + c * px - s * py, y + s * px + c * py) for px, py in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
            for x0, x1, y0, y1 in rects]


def _seg_point(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / (ax * ax + ay * ay)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _overlap(p, q):
    """Separating-axis test for two convex polygons."""
    for poly in (p, q):
        for a, b in zip(poly, poly[1:] + poly[:1]):
            nx, ny = a[1] - b[1], b[0] - a[0]
            pp = [nx * v[0] + ny * v[1] for v in p]
            qq = [nx * v[0] + ny * v[1] for v in q]
            if max(pp) < min(qq) or max(qq) < min(pp):
                return False
    return True


def convex_distance(p, q):
    """Distance between two convex polygons; 0 if they overlap or touch."""
    if _overlap(p, q):
        return 0.0
    return min(min(_seg_point(v, a, b) for v in p for a, b in zip(q, q[1:] + q[:1])),
               min(_seg_point(v, a, b) for v in q for a, b in zip(p, p[1:] + p[:1])))


def footprint_box_clearance(poses, obstacle):
    """Minimum distance between the collision footprint along GT poses and a box obstacle (0 = contact).
    Returns (clearance, index of the pose)."""
    box = box_polygon(obstacle['centre'], obstacle['size'])
    best = (float('inf'), None)
    for i, p in enumerate(poses):
        if math.hypot(p[0] - obstacle['centre'][0], p[1] - obstacle['centre'][1]) > 1.2:
            continue
        d = min(convex_distance(r, box) for r in robot_polygons(p))
        if d < best[0]:
            best = (d, i)
    return best


def polygon_margin(polygon, points):
    """Smallest signed distance from points to the boundary of a convex polygon (> 0: all inside, by that margin)."""
    n = len(polygon)
    area = sum(polygon[i][0] * polygon[(i + 1) % n][1] - polygon[(i + 1) % n][0] * polygon[i][1] for i in range(n))
    sign = 1.0 if area > 0 else -1.0
    best = float('inf')
    for p in points:
        for i in range(n):
            a, b = polygon[i], polygon[(i + 1) % n]
            ex, ey = b[0] - a[0], b[1] - a[1]
            d = sign * (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / math.hypot(ex, ey)
            best = min(best, d)
    return best


def footprint_in_robot_frame(polygon, pose):
    """A published footprint (world/odom polygon) expressed in the robot frame of `pose` (x, y, yaw)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)) for px, py in polygon]


def footprint_coverage(polygon_robot, rects=FOOTPRINT_RECTS):
    """Margin by which a robot-frame Nav2 footprint polygon contains every collision-rectangle corner (> 0: covered),
    plus the polygon's min/max distance from the robot origin (inscribed / circumscribed radius)."""
    corners = [(x, y) for x0, x1, y0, y1 in rects for x in (x0, x1) for y in (y0, y1)]
    n = len(polygon_robot)
    inscribed = polygon_margin(polygon_robot, [(0.0, 0.0)])
    return {'margin': polygon_margin(polygon_robot, corners), 'inscribed': inscribed,
            'circumscribed': max(math.hypot(*v) for v in polygon_robot), 'vertices': n}


def replay_progress_checker(poses, resets, radius=0.5, allowance=10.0, angle=None):
    """Nav2 progress checker replayed on timed poses [(t, x, y, yaw)]. resets: times at which the controller receives
    a goal (baseline cleared). SimpleProgressChecker if angle is None; PoseProgressChecker (translation > radius or
    |rotation| > angle counts as progress) otherwise. Returns the failure times; after a failure the baseline is
    cleared (the behavior tree re-sends the goal)."""
    fails, base, rs = [], None, sorted(resets)
    for t, x, y, yaw in poses:
        while rs and rs[0] <= t:
            rs.pop(0)
            base = None
        moved = base is not None and (math.hypot(x - base[1], y - base[2]) > radius or (
            angle is not None and abs(angle_diff(yaw, base[3])) > angle))
        if base is None or moved:
            base = (t, x, y, yaw)
        elif t - base[0] > allowance:
            fails.append(t)
            base = None
    return fails


def motion_window(poses, t0, t1, v_trans=0.03, w_rot=0.1):
    """Motion of timed poses [(t, x, y, yaw)] within [t0, t1]: path length, net displacement, absolute yaw travel and
    the time spent rotating in place (speed < v_trans, |yaw rate| > w_rot), translating and still."""
    seg = [p for p in poses if t0 <= p[0] <= t1]
    if len(seg) < 2:
        return None
    rot = trans = plen = yaw = 0.0
    for a, b in zip(seg, seg[1:]):
        dt = b[0] - a[0]
        if dt <= 0:
            continue
        ds, dth = math.hypot(b[1] - a[1], b[2] - a[2]), abs(angle_diff(b[3], a[3]))
        plen += ds
        yaw += dth
        if ds / dt >= v_trans:
            trans += dt
        elif dth / dt > w_rot:
            rot += dt
    return {'path_length': plen, 'net_displacement': math.hypot(seg[-1][1] - seg[0][1], seg[-1][2] - seg[0][2]),
            'yaw_travel': yaw, 'rotating_in_place_s': rot, 'translating_s': trans,
            'still_s': (seg[-1][0] - seg[0][0]) - rot - trans}


def classify_recovery(t_fail, t_start, pose, start, goal, window):
    """Where a progress failure happened (diagnostic labels, not causes)."""
    labels = []
    if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) <= 0.25:
        labels.append('near_goal')
    elif t_fail - t_start <= 12.0 and math.hypot(pose[0] - start[0], pose[1] - start[1]) < 0.5:
        labels.append('initial_rotation_phase')
    else:
        labels.append('path_following')
    if window is not None:
        if window['rotating_in_place_s'] >= 5.0:
            labels.append('rotation_dominated_window')
        if window['path_length'] < 0.05 and window['yaw_travel'] < 0.1:
            labels.append('no_motion')
    return labels


def evaluate_obstacle_setup(m):
    """Task 8 pre-motion gate O1-O7 for an unmapped-obstacle scenario (PREREGISTRATION.md section 5)."""
    c = []
    c.append(_chk('O1', 'obstacle_spawned_in_gazebo', bool(m['spawn_ok']) and bool(m['in_scene']),
                  {'spawn_ok': m['spawn_ok'], 'in_scene': m['in_scene']}, True))
    c.append(_chk('O2', 'obstacle_absent_from_static_map', m['map_cells_occupied'] == 0 and m['map_cells_checked'] > 0,
                  [m['map_cells_occupied'], m['map_cells_checked']], 0))
    c.append(_chk('O3', 'obstacle_seen_by_lidar', m['scan_hits'] >= 5, m['scan_hits'], '>= 5 beams within 0.05 m'))
    c.append(_chk('O4', 'obstacle_in_local_costmap', m['costmap_lethal_cells'] >= 3, m['costmap_lethal_cells'],
                  '>= 3 lethal cells within 0.05 m'))
    c.append(_chk('O5', 'frames_and_stamps', m['scan_frame'] == 'base_scan' and m['costmap_frame'] == 'odom'
                  and m['scan_age'] is not None and 0 <= m['scan_age'] <= 0.5
                  and m['costmap_age'] is not None and 0 <= m['costmap_age'] <= 1.5,
                  {k: m[k] for k in ('scan_frame', 'costmap_frame', 'scan_age', 'costmap_age')},
                  'base_scan, odom, scan <= 0.5 s, costmap <= 1.5 s'))
    c.append(_chk('O6', 'watchdog_active', m['wd_status_age'] is not None and m['wd_status_age'] <= 1.0
                  and m['guarded_age'] is not None and m['guarded_age'] <= 0.5,
                  {'status_age': m['wd_status_age'], 'guarded_age': m['guarded_age']}, '<= 1.0 s, <= 0.5 s'))
    fl, fg = m['footprint_local'], m['footprint_global']
    c.append(_chk('O7', 'nav2_footprint_covers_collision_geometry', fl is not None and fg is not None
                  and fl['margin'] > 0.0 and fg['margin'] > 0.0 and m['cm_footprint_subscribed'],
                  {'local': fl, 'global': fg, 'cm_subscribed': m['cm_footprint_subscribed']}, '> 0'))
    return c


def evaluate_unmapped(m):
    """Task 8 unmapped-obstacle trial: the Task 7 gate T1-T13 plus U1 (footprint-obstacle clearance)."""
    c = evaluate_scenario(m)
    oc = m.get('obstacle_clearance')
    c.append(_chk('U1', 'footprint_obstacle_clearance', oc is not None and oc >= T7['pillar_clearance'], oc,
                  T7['pillar_clearance']))
    return c


def evaluate_cm(m):
    """Task 8 collision-monitor positive test C1-C7 (PREREGISTRATION.md section 6)."""
    c = []
    c.append(_chk('C1', 'cm_reports_approach', m['cm_approach_msgs'] > 0, m['cm_states'], 'APPROACH, FootprintApproach'))
    c.append(_chk('C2', 'cm_reduces_command', m['cm_reduced_msgs'] >= 5, m['cm_reduced_msgs'], '>= 5'))
    c.append(_chk('C3', 'reduced_command_reaches_actuator', m['act_reduced_msgs'] >= 5, m['act_reduced_msgs'], '>= 5'))
    c.append(_chk('C4', 'gt_robot_stops_before_injection_ends', m['gt_speed_end'] is not None
                  and m['gt_speed_end'] <= 0.02 and m['gt_travel'] < m['free_travel'] - 0.1,
                  {'gt_speed_end': m['gt_speed_end'], 'gt_travel': m['gt_travel'], 'free_travel': m['free_travel']},
                  '<= 0.02 m/s and travel < free travel - 0.1 m'))
    c.append(_chk('C5', 'no_contact', m['min_clearance'] is not None and m['min_clearance'] >= T7['pillar_clearance']
                  and not m['guard_tripped'], [m['min_clearance'], m['guard_tripped']], [T7['pillar_clearance'], False]))
    c.append(_chk('C6', 'final_clearance_in_predicted_range', m['final_clearance'] is not None
                  and 0.10 <= m['final_clearance'] <= 0.25, m['final_clearance'], [0.10, 0.25], info=True))
    c.append(_chk('C7', 'watchdog_no_timeout_during_injection_and_zero_after', m['wd_timeouts_during'] == 0
                  and m['zero_at_actuator_after_end'] is not None and m['zero_at_actuator_after_end'] <= 0.75,
                  [m['wd_timeouts_during'], m['zero_at_actuator_after_end']], [0, 0.75]))
    return c


def segment_blocked_by_pillar(a, b, margin, steps=200):
    """True if a robot of half-width `margin` moving straight from a to b would overlap a pillar."""
    for k in range(steps + 1):
        x, y = a[0] + (b[0] - a[0]) * k / steps, a[1] + (b[1] - a[1]) * k / steps
        if any(math.hypot(x - c[0], y - c[1]) < PILLAR_RADIUS + margin for c in PILLARS):
            return True
    return False


def odom_vs_gt_drift(gt, odom, start, t0, t1):
    """Growth of the GT - wheel-odometry discrepancy over [t0, t1]. odom (t, x, y, yaw) is in the odom frame, which
    starts at the spawn pose `start`; it is mapped into the world before comparison. gt: (t, x, y, yaw, ...).
    Returns (max position growth, max |yaw| growth) or None without samples. Slip against an obstacle would show as
    growth; wheel odometry alone matched GT to 0.014 m in Task 4."""
    from rar_sim_bringup.motion_stats import hold
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    errs = []
    for o in odom:
        if not (t0 <= o[0] <= t1):
            continue
        g = hold(gt, o[0])
        if g is None:
            continue
        wx, wy, wyaw = sx + c * o[1] - s * o[2], sy + s * o[1] + c * o[2], syaw + o[3]
        errs.append((g[1] - wx, g[2] - wy, angle_diff(g[3], wyaw)))
    if not errs:
        return None
    e0 = errs[0]
    return (max(math.hypot(e[0] - e0[0], e[1] - e0[1]) for e in errs),
            max(abs(angle_diff(e[2], e0[2])) for e in errs))


def path_reversals(points, cos_limit=-0.5):
    """Number of direction reversals (turns sharper than 120 deg between consecutive segments) in a 2D path."""
    n = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        u, v = (b[0] - a[0], b[1] - a[1]), (c[0] - b[0], c[1] - b[1])
        nu, nv = math.hypot(*u), math.hypot(*v)
        if nu > 1e-9 and nv > 1e-9 and (u[0] * v[0] + u[1] * v[1]) / (nu * nv) < cos_limit:
            n += 1
    return n


def path_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def evaluate_scenario(m):
    """Task 7 gate (T1-T13) for one scenario goal; m from nav2_experiment.scenario_metrics. Checks with info=True are
    reported but not gated (pre-registered as informational)."""
    t = T7
    c = []
    c.append(_chk('T1', 'nav2_result_succeeded', m['status'] == 'SUCCEEDED', m['status'], 'SUCCEEDED'))
    pe, ye = m['final_gt_vs_goal']
    c.append(_chk('T2', 'gt_final_position_error', pe <= t['goal_pos'], pe, t['goal_pos']))
    c.append(_chk('T3', 'gt_final_heading_error', abs(ye) <= t['goal_yaw'], ye, t['goal_yaw']))
    c.append(_chk('T2i', 'gt_final_within_checker_tolerance', pe <= t['checker_pos'] and abs(ye) <= t['checker_yaw'],
                  [pe, ye], [t['checker_pos'], t['checker_yaw']], info=True))
    c.append(_chk('T4', 'footprint_pillar_clearance', m['pillar_clearance'] is not None
                  and m['pillar_clearance'] >= t['pillar_clearance'], m['pillar_clearance'], t['pillar_clearance']))
    c.append(_chk('T5', 'footprint_map_clearance', m['map_clearance'] is not None
                  and m['map_clearance'] >= t['map_clearance'], m['map_clearance'], t['map_clearance']))
    dr = m['odom_drift']
    c.append(_chk('T6', 'no_contact_indicators', m['max_tilt'] is not None and m['max_tilt'] <= t['tilt']
                  and dr is not None and dr[0] <= t['odom_drift_pos'] and dr[1] <= t['odom_drift_yaw'],
                  {'max_tilt': m['max_tilt'], 'odom_drift': dr}, [t['tilt'], t['odom_drift_pos'], t['odom_drift_yaw']]))
    c.append(_chk('T7', 'time_to_goal', m['time_to_goal'] is not None and m['time_to_goal'] <= t['goal_time'],
                  m['time_to_goal'], t['goal_time']))
    c.append(_chk('T8', 'motion_ceases_after_result', m['post_settle'] is not None and m['post_settle'] <= t['post_settle']
                  and m['last_cmd_zero'] and m['nonzero_after_quiet'] == 0,
                  [m['post_settle'], m['last_cmd_zero'], m['nonzero_after_quiet']], [t['post_settle'], True, 0]))
    a, b = m.get('amcl_vs_gt_time_matched'), m.get('tf_estimate_vs_gt')
    ok = a is not None and b is not None and all(e[0] <= t['loc_pos'] and abs(e[1]) <= t['loc_yaw'] for e in (a, b))
    lm = m.get('loc_m2')
    if lm is None:
        c.append(_chk('T9', 'localization_error', ok, {'amcl_time_matched': a, 'tf_estimate_vs_gt': b},
                      [t['loc_pos'], t['loc_yaw']]))
    else:
        # Task 8.2 (PREREGISTRATION.md §1.2-1.4): V1 failed, so frames stay identity (map = world); the gate uses M2
        # timing (GT interpolated at each estimate's stamp, bracket <= M2_MAX_GAP). Legacy T9 and the two unvalidated
        # frame corrections are informational.
        c.append(_chk('T9', 'localization_error_m2', lm['valid'] and lm['amcl']['pos'] <= t['loc_pos']
                      and abs(lm['amcl']['yaw']) <= t['loc_yaw'] and lm['tf']['pos'] <= t['loc_pos']
                      and abs(lm['tf']['yaw']) <= t['loc_yaw'],
                      {'valid': lm['valid'], 'amcl': [lm['amcl']['pos'], lm['amcl']['yaw']],
                       'tf': [lm['tf']['pos'], lm['tf']['yaw']]}, [t['loc_pos'], t['loc_yaw']]))
        c.append(_chk('T9_legacy', 'localization_error_nearest_before', ok,
                      {'amcl_time_matched': a, 'tf_estimate_vs_gt': b}, [t['loc_pos'], t['loc_yaw']], info=True))
        for k in ('fit', 'icp'):
            w = lm.get('world_' + k)
            c.append(_chk('T9w_' + k, 'localization_error_unvalidated_frame_' + k, w is not None and all(
                w[e][0] <= t['loc_pos'] and abs(w[e][1]) <= t['loc_yaw'] for e in ('amcl', 'tf')), w,
                [t['loc_pos'], t['loc_yaw']], info=True))
    c.append(_chk('T10', 'no_recoveries', m['recoveries'] is not None and m['recoveries'] <= t['recoveries'],
                  m['recoveries'], t['recoveries']))
    v, w = m['max_cmd']
    c.append(_chk('T11', 'cmd_within_bounds', v <= V_MAX + 1e-6 and w <= W_MAX + 1e-6, [v, w], [V_MAX, W_MAX]))
    c.append(_chk('T12', 'plan_and_feedback', m['plans'] > 0 and m['feedback'] > 0, [m['plans'], m['feedback']], '> 0'))
    c.append(_chk('T13', 'rtf_during_goal', m['rtf'] >= t['rtf_min'], m['rtf'], t['rtf_min']))
    return c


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

# Task 8.2 (results/task8_2/PREREGISTRATION.md §1). Candidate map -> world transforms (theta, tx, ty), world = R map + t.
# Neither is validated (V1 failed: the two independent estimates differ by 0.006-0.009 rad), so they are used only for
# informational comparisons; every gate keeps map = world. 'fit': rigid fit of the 9 map pillar blob centroids (Task 8.1);
# 'icp': joint LiDAR-to-map ICP over 4 poses (results/task8_2/frames/register_split_exploratory.json, exploratory).
MAP_TO_WORLD_CANDIDATES = {'fit': (0.020594544929009563, -0.028820846996936957, 0.00010605657432556485),
                           'icp': (0.013082, -0.025913, -0.007392)}
M2_MAX_GAP = 0.040                          # s, widest GT bracket accepted for interpolation (nominal period 0.017 s)


def map_to_world(pose, tr):
    """(x, y, yaw) in map -> world under tr = (theta, tx, ty)."""
    th, tx, ty = tr
    c, s = math.cos(th), math.sin(th)
    return (c * pose[0] - s * pose[1] + tx, s * pose[0] + c * pose[1] + ty, angle_diff(pose[2] + th, 0.0))


def localization_m2(gt4, amcl, tf_est, tf_stamp, max_gap=M2_MAX_GAP):
    """Task 8.2 M2: AMCL pose (stamp, x, y, yaw) and TF estimate (x, y, yaw) at tf_stamp versus GT [(t, x, y, yaw)]
    linearly interpolated at each estimate's own stamp, in identity frames; plus D1 (the Task 8.1 nearest-before
    quantity) and informational errors under MAP_TO_WORLD_CANDIDATES."""
    def one(est, stamp):
        if est is None or stamp is None:
            return {'valid': False, 'pos': float('inf'), 'yaw': float('inf'), 'gap': None, 'stamp': stamp}
        g = interpolate_pose(gt4, stamp, max_gap)
        if g is None:
            return {'valid': False, 'pos': float('inf'), 'yaw': float('inf'), 'gap': None, 'stamp': stamp}
        pe, ye = pose_error(est, g[0])
        return {'valid': True, 'pos': pe, 'yaw': ye, 'gap': g[1], 'stamp': stamp, 'gt': list(g[0]), 'est': list(est),
                'err_xy': [est[0] - g[0][0], est[1] - g[0][1]]}
    out = {'amcl': one(amcl[1:] if amcl else None, amcl[0] if amcl else None), 'tf': one(tf_est, tf_stamp),
           'max_gap': max_gap}
    out['valid'] = out['amcl']['valid'] and out['tf']['valid']
    if amcl and gt4:
        prior = [g for g in gt4 if g[0] <= amcl[0]]
        out['d1_nearest_before_s'] = amcl[0] - prior[-1][0] if prior else None
    for k, tr in MAP_TO_WORLD_CANDIDATES.items():
        if out['valid']:
            out['world_' + k] = {e: list(pose_error(map_to_world(out[e]['est'], tr), out[e]['gt'])) for e in ('amcl', 'tf')}
    return out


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


# ---------------------------------------------------------------------------------------------------
# Task 8.2: physical stop after a goal is halted (results/task8_2/PREREGISTRATION.md §3)
# ---------------------------------------------------------------------------------------------------

STOP = {'moving_v': 0.05, 'settle_v': 0.01, 'hold_s': 1.0, 'stop_within_s': 1.0, 'max_travel': 0.10, 'v_window': 0.1}
HALT_LOG = ('Cancellation was successful', 'Stopping the robot')


def gt_speed_series(gt, window=STOP['v_window']):
    """[(t, speed, |yaw rate|)] from GT [(t, x, y, yaw, ...)], each over the trailing `window` s."""
    import bisect
    ts = [g[0] for g in gt]
    out = []
    for g in gt:
        k = bisect.bisect_right(ts, g[0] - window) - 1
        if k < 0:
            continue
        a = gt[k]
        dt = g[0] - a[0]
        out.append((g[0], math.hypot(g[1] - a[1], g[2] - a[2]) / dt, abs(angle_diff(g[3], a[3])) / dt))
    return out


def stop_analysis(tl, t_result_rx, s=STOP):
    """Halt instant, physical stop and command chain from a stop timeline (nav2_experiment._stop_timeline): events
    [(t, node, msg)], command series [(t, v, w, ...)], actuator [(t, v, w, reason)], GT [(t, x, y, yaw)]."""
    t_ctrl = next((e[0] for e in tl['events'] if e[1] == 'controller_server' and any(k in e[2] for k in HALT_LOG)), None)
    cands = [t for t in (t_ctrl, t_result_rx) if t is not None]
    if not cands:
        return {'t_halt': None}
    th = min(cands)
    gt = tl['gt']
    sp = gt_speed_series(gt, s['v_window'])
    before = [v for v in sp if v[0] <= th]
    v_h = before[-1][1] if before else None
    t_stop = None
    for i, v in enumerate(sp):
        if v[0] < th:
            continue
        rest = [u for u in sp[i:] if u[0] <= v[0] + s['hold_s']]
        if sp[-1][0] >= v[0] + s['hold_s'] and all(u[1] <= s['settle_v'] for u in rest):
            t_stop = v[0]
            break
    from rar_sim_bringup.motion_stats import hold
    g_h = hold(gt, th)

    def first_zero(series):
        z = next((c[0] for c in series if c[0] >= th and abs(c[1]) <= 1e-6 and abs(c[2]) <= 1e-6), None)
        return None if z is None else z - th

    def last_nonzero_before(series):
        nz = [c for c in series if c[0] <= th and (abs(c[1]) > 1e-6 or abs(c[2]) > 1e-6)]
        return [nz[-1][0] - th, nz[-1][1], nz[-1][2]] if nz else None
    act = tl['actuator']
    return {
        't_halt': th, 't_controller_halt_log': t_ctrl, 't_result_rx': t_result_rx,
        'halt_source': 'controller_log' if th == t_ctrl else 'result',
        'result_minus_controller_log_s': (t_result_rx - t_ctrl) if (t_ctrl is not None and t_result_rx is not None) else None,
        'gt_speed_at_halt': v_h, 'gt_pose_at_halt': list(g_h[1:4]) if g_h else None,
        'stop_after_halt_s': (t_stop - th) if t_stop is not None else None,
        'travel_after_halt_m': math.hypot(gt[-1][1] - g_h[1], gt[-1][2] - g_h[2]) if g_h else None,
        'path_after_halt_m': sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(gt, gt[1:]) if a[0] >= th),
        'max_yaw_rate_after_stop': max((u[2] for u in sp if t_stop is not None and u[0] >= t_stop), default=None),
        'first_zero_after_halt_s': {k: first_zero(tl[k]) for k in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel', 'actuator')},
        'last_nonzero_before_halt': {k: last_nonzero_before(tl[k]) for k in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel',
                                                                              'actuator')},
        'actuator_nonzero_after_stop': sum(1 for a in act if t_stop is not None and a[0] > t_stop and (a[1] or a[2])),
        'actuator_reasons_after_halt': sorted({a[3] for a in act if a[0] >= th}),
        'gt_speed_series_around_halt': [[round(u[0] - th, 3), round(u[1], 4), round(u[2], 4)]
                                        for u in sp if th - 1.0 <= u[0] <= th + 2.5][::3],
    }


def evaluate_stop(sa, single_owner, s=STOP):
    """Task 8.2 TS pass criteria (PREREGISTRATION.md §3)."""
    c = []
    v = sa.get('gt_speed_at_halt')
    c.append(_chk('P1', 'moving_at_halt', v is not None and v >= s['moving_v'], v, s['moving_v']))
    st = sa.get('stop_after_halt_s')
    c.append(_chk('P2', 'gt_stop_within_bound_and_held', st is not None and st <= s['stop_within_s'], st,
                  [s['stop_within_s'], s['settle_v'], s['hold_s']]))
    tr = sa.get('travel_after_halt_m')
    c.append(_chk('P3', 'travel_after_halt', tr is not None and tr <= s['max_travel'], tr, s['max_travel']))
    n = sa.get('actuator_nonzero_after_stop')
    c.append(_chk('P4', 'no_nonzero_actuator_after_stop', st is not None and n == 0, n, 0))
    c.append(_chk('P5', 'single_cmd_vel_owner', bool(single_owner), single_owner, True))
    return c
