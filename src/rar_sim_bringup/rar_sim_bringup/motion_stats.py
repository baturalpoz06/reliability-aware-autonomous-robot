"""Pure helpers for analysing recorded motion and sensor series (no ROS dependency)."""

import math


def yaw_from_quaternion(x, y, z, w):
    """Yaw (rad, about +z) of a unit quaternion, ZYX convention."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def roll_pitch_from_quaternion(x, y, z, w):
    """Roll and pitch (rad) of a unit quaternion, ZYX convention."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


def expected_specific_force(roll, pitch, g):
    """Body-frame specific force of a resting body: R^T (0, 0, g) for ZYX roll/pitch (yaw-independent)."""
    return (-g * math.sin(pitch), g * math.cos(pitch) * math.sin(roll), g * math.cos(pitch) * math.cos(roll))


def unwrap(angles):
    """Remove 2*pi jumps so consecutive differences lie in (-pi, pi]."""
    out = []
    offset = 0.0
    prev = None
    for a in angles:
        if prev is not None:
            d = a - prev
            if d > math.pi:
                offset -= 2.0 * math.pi
            elif d < -math.pi:
                offset += 2.0 * math.pi
        out.append(a + offset)
        prev = a
    return out


def slope(t, y):
    """Least-squares slope dy/dt. Requires >= 2 points with distinct t."""
    n = len(t)
    if n < 2 or n != len(y):
        raise ValueError('need >= 2 paired samples')
    mt = sum(t) / n
    my = sum(y) / n
    den = sum((ti - mt) ** 2 for ti in t)
    if den == 0.0:
        raise ValueError('timestamps are identical')
    return sum((ti - mt) * (yi - my) for ti, yi in zip(t, y)) / den


def window(samples, t0, t1):
    """Samples (t, ...) with t0 <= t <= t1."""
    return [s for s in samples if t0 <= s[0] <= t1]


def mean_std(values):
    """Population mean and standard deviation."""
    n = len(values)
    if n == 0:
        raise ValueError('empty series')
    m = sum(values) / n
    return m, math.sqrt(sum((v - m) ** 2 for v in values) / n)


def is_strictly_increasing(values):
    return all(b > a for a, b in zip(values, values[1:]))


# --- Task 4 helpers --------------------------------------------------------------------------------

def wrap_angle(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def angle_diff(a, b):
    """Smallest signed difference a - b in (-pi, pi]."""
    return wrap_angle(a - b)


def rotate_xy(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


def unicycle_path(x, y, yaw, segments, dt=0.01):
    """Idealised kinematic path for [(v, w, duration_s), ...]; ignores acceleration ramps."""
    pts = [(x, y)]
    for v, w, dur in segments:
        for _ in range(int(round(dur / dt))):
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += w * dt
            pts.append((x, y))
    return pts


def min_clearance(path, obstacles, radius):
    """Smallest distance from the path to any (cx, cy, r) obstacle surface, minus the robot radius."""
    return min(math.hypot(px - cx, py - cy) - r - radius for px, py in path for cx, cy, r in obstacles)


def path_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def hold(samples, t):
    """Last sample with time <= t (step-hold), or the first sample if t precedes the data."""
    best = samples[0]
    for s in samples:
        if s[0] > t:
            break
        best = s
    return best


def settle_time(samples, t_cmd, v_tol, w_tol, window_s=0.1, timeout_s=2.0, t_end=None):
    """Seconds after t_cmd from which speed and yaw rate stay below tolerance until the data ends.

    samples: (t, x, y, yaw) ground-truth tuples sorted by time. For each sample at t >= t_cmd, the rates are
    finite differences against the latest earlier sample at least `window_s` older (so a ~56 Hz series is
    smoothed over ~0.1 s). Returns 0.0 if it was never moving, None if the robot is still above tolerance at
    the end of the data or needed longer than timeout_s, or if there is too little data.

    Gazebo's dynamic_pose stream only carries poses that changed, so it falls silent when the robot is at rest.
    If t_end is given, a sentinel sample (t_end, last pose) is appended: silence means "not moving".
    """
    samples = list(samples)
    if t_end is not None and samples and samples[-1][0] < t_end:
        samples.append((t_end,) + tuple(samples[-1][1:]))
    rates = []
    k = 0
    for i, cur in enumerate(samples):
        while k + 1 < i and cur[0] - samples[k + 1][0] >= window_s:
            k += 1
        ref = samples[k]
        dt = cur[0] - ref[0]
        if dt < window_s or cur[0] < t_cmd:
            continue
        v = math.hypot(cur[1] - ref[1], cur[2] - ref[2]) / dt
        w = abs(angle_diff(cur[3], ref[3])) / dt
        rates.append((cur[0], v, w))
    if len(rates) < 3:
        return None
    last_bad = None
    for t, v, w in rates:
        if v > v_tol or w > w_tol:
            last_bad = t
    if last_bad is None:
        return 0.0
    if last_bad == rates[-1][0]:
        return None
    settle = last_bad - t_cmd
    return settle if settle <= timeout_s else None


def steady_rate(samples, t0, t1):
    """Least-squares (speed, yaw rate) from (t, x, y, yaw) samples in [t0, t1]; speed from arc length."""
    w = [s for s in samples if t0 <= s[0] <= t1]
    if len(w) < 3:
        raise ValueError('need >= 3 samples in the window')
    t = [s[0] for s in w]
    arc = [0.0]
    for a, b in zip(w, w[1:]):
        arc.append(arc[-1] + math.hypot(b[1] - a[1], b[2] - a[2]))
    yaw = unwrap([s[3] for s in w])
    return slope(t, arc), slope(t, yaw)


def align_odom_to_world(odom_xy, odom_yaw0, gt_start_xy, gt_yaw0):
    """Map odom-frame points (odom starts at the spawn pose) into the world frame."""
    dyaw = angle_diff(gt_yaw0, odom_yaw0)
    out = []
    for x, y in odom_xy:
        rx, ry = rotate_xy(x, y, dyaw)
        out.append((gt_start_xy[0] + rx, gt_start_xy[1] + ry))
    return out


def max_path_error(a, b_times, b_points, a_times):
    """Max distance between points `a` (at a_times) and the time-interpolated polyline (b_times, b_points)."""
    worst = 0.0
    j = 0
    for t, (ax, ay) in zip(a_times, a):
        while j + 2 < len(b_times) and b_times[j + 1] < t:
            j += 1
        t0, t1 = b_times[j], b_times[j + 1]
        f = 0.0 if t1 == t0 else max(0.0, min(1.0, (t - t0) / (t1 - t0)))
        bx = b_points[j][0] + f * (b_points[j + 1][0] - b_points[j][0])
        by = b_points[j][1] + f * (b_points[j + 1][1] - b_points[j][1])
        worst = max(worst, math.hypot(ax - bx, ay - by))
    return worst


# Static pillars of the tb3_sandbox world (cx, cy, radius) and the waffle's approximate footprint radius.
PILLARS = tuple((x, y, 0.15) for x in (-1.1, 0.0, 1.1) for y in (-1.1, 0.0, 1.1))
ROBOT_RADIUS = 0.22


def classify_imu_convention(imu_yaw, gt_yaw, odom_yaw, tol=0.03):
    """Which reference the IMU orientation yaw uses at start: 'ambiguous', 'world', 'odom' or 'other'.

    'odom' means the IMU yaw starts near the odometry yaw (spawn-relative). When the world yaw itself is within
    `tol` of the odometry yaw (spawn yaw ~ 0) the two cannot be told apart, which is reported as 'ambiguous'.
    """
    if abs(angle_diff(gt_yaw, odom_yaw)) <= tol:
        return 'ambiguous' if abs(angle_diff(imu_yaw, gt_yaw)) <= tol else 'other'
    if abs(angle_diff(imu_yaw, gt_yaw)) <= tol:
        return 'world'
    if abs(angle_diff(imu_yaw, odom_yaw)) <= tol:
        return 'odom'
    return 'other'


def received_order_clock(rx_ns, clock_rx):
    """Task 8.2: for each DDS received timestamp in rx_ns, the latest /clock value among the /clock messages received at
    or before it (running maximum in received order); None before the first /clock. clock_rx: [(received_ns, sim)].
    Unlike the clock value a single-threaded probe last *processed*, this does not depend on executor scheduling."""
    import bisect
    rows = sorted(clock_rx)
    ts, best, m = [], [], None
    for r, c in rows:
        m = c if m is None else max(m, c)
        ts.append(r)
        best.append(m)
    out = []
    for r in rx_ns:
        i = bisect.bisect_right(ts, r) - 1
        out.append(best[i] if i >= 0 else None)
    return out


def interpolate_pose(samples, t, max_gap):
    """Task 8.2 M2: pose (x, y, yaw) linearly interpolated at time t between the bracketing samples [(t, x, y, yaw, ...)]
    (time-ordered); yaw along the shorter arc. Returns (pose, bracket_gap) or None if t is outside the samples or the
    bracket is wider than max_gap. An exact sample time returns that sample (gap 0)."""
    import bisect
    ts = [s[0] for s in samples]
    i = bisect.bisect_left(ts, t)
    if i < len(ts) and ts[i] == t:
        s = samples[i]
        return (s[1], s[2], wrap_angle(s[3])), 0.0
    if i == 0 or i == len(ts):
        return None
    a, b = samples[i - 1], samples[i]
    gap = b[0] - a[0]
    if gap > max_gap:
        return None
    f = (t - a[0]) / gap
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap_angle(a[3] + f * angle_diff(b[3], a[3]))), gap
