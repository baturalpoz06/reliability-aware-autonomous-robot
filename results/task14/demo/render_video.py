#!/usr/bin/env python3
"""Task 14: render the demonstration video (and README preview assets) from exported recorded evidence.

  python3 render_video.py [--fps 12] [--out ../video/rar_demo.mp4]

Input: demo/data/demo_data.json (export_demo_data.py; values from sealed runs and generated summaries only).
Output: H.264 MP4 via OpenCV (no ffmpeg needed), a PNG key frame and a short GIF for the README.
Every animated panel replays recorded ground truth, velocities and state streams on the simulation-time axis;
the playback speed-up factor is printed on screen.
"""
import argparse
import json
import os
import textwrap

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BG, PANEL, LINE, TEXT, TEXT2 = '#14171c', '#1c2027', '#2f3540', '#e9ecf1', '#9aa3b2'
ARM = {'baseline': '#338ced', 'proposed': '#e76624', 'v2': '#00a888', 'retry': '#d28e05', 'v2fixed': '#e24d8b',
       'v2legacy': '#9887ef'}
ST = {'NO_DATA': '#4b5563', 'HEALTHY': '#0aac23', 'NORMAL': '#0aac23', 'CONSISTENT': '#0aac23', 'ACTIVE': '#00a888', 'SUCCEEDED': '#0aac23',
      'SUBMITTING': '#9887ef', 'DEGRADED': '#fbb315', 'WAITING': '#fbb315', 'RECOVERY_PENDING': '#f18a59',
      'STALE': '#dc3c3d', 'INVALID': '#dc3c3d', 'STOP_REQUIRED': '#dc3c3d', 'FAILED': '#dc3c3d'}
W, H, DPI = 1280, 720, 100
SEVERITY = {'HEALTHY': 0, 'NORMAL': 0, 'UNKNOWN': 1, 'DEGRADED': 2, 'RECOVERY_PENDING': 2, 'STALE': 3, 'INVALID': 3,
            'STOP_REQUIRED': 3}


def segments(series, t_end):
    """[(a, b, state)] from a change list [(t, state, ...)]."""
    out = []
    rows = [r for r in series if r[0] is not None]
    for k, r in enumerate(rows):
        b = rows[k + 1][0] if k + 1 < len(rows) else t_end
        out.append((r[0], b, r[1]))
    return out


def worst_segments(a, b, t_end):
    """Interval-wise worst state of two change lists (LiDAR and odometry share one band)."""
    times = sorted({r[0] for r in a + b if r[0] is not None})
    out = []
    for k, t0 in enumerate(times):
        t1 = times[k + 1] if k + 1 < len(times) else t_end
        sa = [r[1] for r in a if r[0] is not None and r[0] <= t0]
        sb = [r[1] for r in b if r[0] is not None and r[0] <= t0]
        cand = [x[-1] for x in (sa, sb) if x]
        if cand:
            out.append((t0, t1, max(cand, key=lambda s_: SEVERITY.get(s_, 1))))
    return out
plt.rcParams.update({'font.family': 'DejaVu Sans', 'text.color': TEXT, 'axes.labelcolor': TEXT2,
                     'xtick.color': TEXT2, 'ytick.color': TEXT2, 'axes.edgecolor': LINE})


def fig():
    f = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor=BG)
    return f


def to_frame(f):
    f.canvas.draw()
    a = np.asarray(f.canvas.buffer_rgba())[:, :, :3].copy()
    return a


def text_slide(title, lines, foot=None, size=17):
    f = fig()
    f.text(0.06, 0.82, title, fontsize=30, weight='bold')
    y = 0.68
    for ln in lines:
        wrapped = textwrap.wrap(ln, 92 if size >= 17 else 108, subsequent_indent='    ') or ['']
        for w_ in wrapped:
            f.text(0.06, y, w_, fontsize=size, color=TEXT2 if ln.startswith('  ') else TEXT)
            y -= 0.062 if size < 17 else 0.07
    if foot:
        f.text(0.06, 0.06, foot, fontsize=11, color='#c9a35e')
    fr = to_frame(f)
    plt.close(f)
    return fr


def architecture_slide():
    f = fig()
    f.text(0.05, 0.9, 'Architecture (simulation: ROS 2 Jazzy, Nav2, Gazebo Harmonic)', fontsize=22, weight='bold')
    ax = f.add_axes([0.03, 0.12, 0.94, 0.72])
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 60)
    ax.axis('off')

    def box(x, y, w, h, t, c, sub=''):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.6', fc=PANEL, ec=c, lw=2))
        ax.text(x + w / 2, y + h / 2 + (1.6 if sub else 0), t, ha='center', va='center', fontsize=12, weight='bold')
        if sub:
            ax.text(x + w / 2, y + h / 2 - 2.4, sub, ha='center', va='center', fontsize=9, color=TEXT2)

    def arrow(x0, y0, x1, y1, c=TEXT2):
        ax.annotate('', (x1, y1), (x0, y0), arrowprops=dict(arrowstyle='->', color=c, lw=1.8))
    box(26, 46, 15, 9, 'Sensors', '#566173', 'LiDAR · odometry · IMU')
    box(48, 46, 17, 9, 'Health monitor', '#0aac23', 'staleness · validity')
    box(72, 46, 20, 9, 'Safety supervisor', '#dc3c3d', 'NORMAL / DEGRADED / STOP')
    box(2, 28, 19, 9, 'Mission manager (V2)', '#00a888', 'keeps target · resubmits')
    box(2, 9, 19, 9, 'Nav2', '#338ced', 'planner · controller · BT')
    box(28, 9, 18, 9, 'Velocity limiter (V1)', '#e76624', 'speed envelope')
    box(53, 9, 16, 9, 'Collision Monitor', '#338ced', 'unchanged')
    box(76, 9, 16, 9, 'Actuator watchdog', '#fbb315', '0.25 s fail-safe')
    arrow(41, 50.5, 48, 50.5)
    arrow(65, 50.5, 72, 50.5)
    arrow(82, 46, 37, 18.6, '#dc3c3d')
    arrow(72, 48, 21.6, 33.5, '#dc3c3d')
    arrow(11.5, 28, 11.5, 18.6, '#00a888')
    arrow(21, 13.5, 28, 13.5)
    arrow(46, 13.5, 53, 13.5)
    arrow(69, 13.5, 76, 13.5)
    ax.text(48, 34.5, 'decisions', color='#dc3c3d', fontsize=9, rotation=-16)
    ax.text(12.5, 22.5, 'goals only', color='#00a888', fontsize=9)
    ax.text(50, 3, 'V1: detect sensor faults and enforce stop/slow-down.  V2: restore the mission after recoverable '
            'faults, only on fresh evidence.\nThe mission manager sends Nav2 goals only; it never commands velocity.',
            ha='center', fontsize=11, color=TEXT2)
    fr = to_frame(f)
    plt.close(f)
    return fr


def at(rows, t):
    i = -1
    for k, r in enumerate(rows):
        if r[0] <= t:
            i = k
        else:
            break
    return i


def comparison_frames(c, world, fps, seconds, t_lo=-3.0):
    runs = c['runs']
    t_hi = max([r.get('t_end') or 0 for r in runs] + [r['gt'][-1][0] for r in runs if r['gt']])
    t_hi = min(t_hi, 55.0)
    speedup = (t_hi - t_lo) / seconds
    f = fig()
    f.text(0.03, 0.945, c['title'], fontsize=19, weight='bold')
    cap = c['caption'] + (' ' + c['cohort'] if c.get('cohort') else '')     # Task 15: cohort (historical or not)
    f.text(0.03, 0.905, '\n'.join(textwrap.wrap(cap, 150)), fontsize=10.5, color=TEXT2, va='top')
    f.text(0.03, 0.02, 'Recorded simulation runs (sealed evidence) · exposure is not harm · warehouse floor styling is '
           'a visual skin over the TurtleBot3 sandbox geometry', fontsize=9.5, color='#c9a35e')
    tlab = f.text(0.97, 0.945, '', fontsize=12, ha='right', color=TEXT2)
    axm = f.add_axes([0.02, 0.12, 0.40, 0.72], facecolor='#1b1f25')
    x0, x1, y0, y1 = world['bounds']
    axm.set_xlim(x0, x1)
    axm.set_ylim(y0, y1)
    axm.set_aspect('equal')
    axm.set_xticks([])
    axm.set_yticks([])
    for g in np.arange(-2.5, 2.6, 0.5):
        axm.axvline(g, color='#242a32', lw=0.8)
        axm.axhline(g, color='#242a32', lw=0.8)
    for yy in (-1.65, 1.65):
        axm.plot([x0 + 0.15, x1 - 0.15], [yy, yy], color='#f2a600', alpha=0.35, lw=2, ls=(0, (5, 4)))
    for px, py in world['pillars']:
        axm.add_patch(Circle((px, py), world['pillar_radius'], fc='#566173', ec='#8b97aa', lw=1.5))
    goals = []
    for r in runs:                                   # each run's goal (they differ when missions differ)
        if r['goal'][:2] not in goals:
            goals.append(r['goal'][:2])
    for k_, g in enumerate(goals):
        axm.plot(g[0], g[1], marker='+', ms=16, mew=2, color=TEXT)
        axm.add_patch(Circle((g[0], g[1]), 0.12, fc='none', ec=TEXT, lw=1.5))
        if len(goals) > 1:
            axm.text(g[0] + 0.15, g[1] + 0.15, 'goal %s' % 'AB'[k_], color=TEXT, fontsize=9)
    tr, rob, lab = [], [], []
    for k, r in enumerate(runs):
        col = ARM[r['arm']]
        tr.append(axm.plot([], [], color=col, lw=2.6)[0])
        tr.append(axm.plot([], [], color='#dc3c3d', lw=3.2)[0])
        rob.append(axm.add_patch(Circle((0, 0), 0.2, fc=col, alpha=0.3, ec=col, lw=2)))
        lab.append(axm.text(0, 0, 'AB'[k], color=col, fontsize=12, weight='bold'))
    tls = []
    for k, r in enumerate(runs):
        y = 0.47 - k * 0.405
        ax = f.add_axes([0.47, y + 0.13, 0.50, 0.21], facecolor=PANEL)
        ax.set_xlim(t_lo, t_hi)
        ax.set_ylim(-0.005, 0.2)                     # Task 15: headroom for the metrics line inside the panel
        ax.tick_params(labelsize=8, labelbottom=False)
        ax.set_ylabel('m/s', fontsize=8)
        for w in r['fault_windows']:
            ax.axvspan(w[0], w[1], color='#dc3c3d', alpha=0.15, lw=0)
        ax.axvline(0, color=TEXT2, lw=0.8)
        head = '%s: %s   %s%s' % ('AB'[k], r['arm_label'], r['outcome'],
                                   ' (%s)' % r['outcome_reason'] if r['outcome'] == 'FAILED' and r['outcome_reason']
                                   else '')
        ax.set_title(head, loc='left', fontsize=11, color=ARM[r['arm']], weight='bold')
        lines = {}
        for key, col, ls, lw in (('smoothed', '#9887ef', '-', 1.3), ('limited', '#e76624', '-', 1.4),
                                 ('cmd_vel', '#00a888', '--', 1.2)):
            lines[key] = ax.plot([], [], color=col, ls=ls, lw=lw)[0]
        lines['gt'] = ax.plot([], [], color=TEXT, lw=1.8)[0]
        cur = ax.axvline(t_lo, color='white', lw=1)
        axb = f.add_axes([0.47, y + 0.03, 0.50, 0.085], facecolor=PANEL)
        axb.set_xlim(t_lo, t_hi)
        axb.set_ylim(0, 3)
        axb.set_yticks([0.5, 1.5, 2.5])
        axb.set_yticklabels(['mission', 'supervisor', 'LiDAR/odom'], fontsize=7.5)
        axb.tick_params(labelsize=7)
        cb = axb.axvline(t_lo, color='white', lw=1)
        m = r['metrics']
        txt = 'exposure %s · stop %s · goals %s · mission time %s' % (
            '–' if m['exposure_m'] is None else '%.3f m' % m['exposure_m'],
            ('no stop' if m['exposure_m'] is not None else '–') if m['stop_time_s'] is None
            else '%.2f s' % m['stop_time_s'], m['attempts'],
            '–' if m['completion_s'] is None else '%.1f s' % m['completion_s'])
        # Task 15: metrics inside the panel (top left) and run identity as the right title, so a long outcome
        # such as FAILED (RETRY_BUDGET_EXHAUSTED) can no longer overlap them
        box = dict(fc=PANEL, ec='none', alpha=0.85, pad=1.5)
        ax.text(0.006, 0.94, txt, fontsize=8.5, color=TEXT2, va='top', transform=ax.transAxes, bbox=box)
        ax.text(0.994, 0.94, '%s · src %s' % (r['run_id'], r['source_fingerprint']), fontsize=7.5, ha='right',
                va='top', color='#6f7a8c', transform=ax.transAxes, bbox=box)
        segs = [(0, [s_ for s_ in segments(r['mission_states'], t_hi)]), (1, segments(r['decision'], t_hi)),
                (2, worst_segments(r['monitor'].get('lidar') or [], r['monitor'].get('odom') or [], t_hi))]
        tls.append((ax, axb, lines, cur, cb, segs, []))
    # Task 15: three shorter legend lines that stay left of the timeline axes (no overlap with tick labels)
    f.text(0.02, 0.098, 'lines: — requested (Nav2)  — limiter output  - - final /cmd_vel  — actual speed',
           fontsize=7.5, color=TEXT2)
    f.text(0.02, 0.077, 'red shading / red path = confirmed fault window · bands: teal ACTIVE · grey no data',
           fontsize=7.5, color=TEXT2)
    f.text(0.02, 0.056, 'bands: green ok/NORMAL · orange RECOVERY_PENDING · red STALE/STOP · yellow WAITING',
           fontsize=7.5, color=TEXT2)
    frames = []
    n = int(seconds * fps)
    bands_drawn = [0.0] * len(runs)
    for i in range(n):
        t = t_lo + (t_hi - t_lo) * i / max(1, n - 1)
        tlab.set_text('t = %+.1f s from %s   (×%.1f)' % (t, runs[0]['t0_kind'], speedup))
        for k, r in enumerate(runs):
            pts = [p for p in r['gt'] if p[0] <= t]
            if pts:
                xs, ys = [p[1] for p in pts], [p[2] for p in pts]
                tr[2 * k].set_data(xs, ys)
                fx = [p[1] if any(w[0] <= p[0] <= w[1] for w in r['fault_windows']) else np.nan for p in pts]
                fy = [p[2] if any(w[0] <= p[0] <= w[1] for w in r['fault_windows']) else np.nan for p in pts]
                tr[2 * k + 1].set_data(fx, fy)
                rob[k].center = (xs[-1], ys[-1])
                lab[k].set_position((xs[-1] + 0.2, ys[-1] + 0.2))
            ax, axb, lines, cur, cb, segs, patches = tls[k]
            for key in ('smoothed', 'limited', 'cmd_vel'):
                rows = [p for p in r['twist'].get(key, []) if p[0] <= t]
                lines[key].set_data([p[0] for p in rows], [p[1] for p in rows])
            rows = [p for p in r['speed'] if p[0] <= t]
            lines['gt'].set_data([p[0] for p in rows], [p[1] for p in rows])
            cur.set_xdata([t, t])
            cb.set_xdata([t, t])
            # state bands: exact recorded segments, clipped at the current time
            for pt in patches:
                pt.remove()
            patches.clear()
            for row, sg in segs:
                for a_, b_, st in sg:
                    a_, b_ = max(a_, t_lo), min(b_, t)
                    if b_ > a_:
                        patches.append(axb.add_patch(Rectangle((a_, row + 0.15), b_ - a_, 0.7,
                                                               fc=ST.get(st, '#6b7280'), lw=0)))
            if not r['mission_states']:
                if not any(getattr(p_, '_nomm', False) for p_ in axb.texts):
                    tx = axb.text(t_lo + 0.3, 0.3, 'no mission manager (single Nav2 goal)', fontsize=7, color=TEXT2)
                    tx._nomm = True
        frames.append(to_frame(f))
    plt.close(f)
    return frames


def results_slide(S):
    fa = S['v2_fault_awareness']
    sub = lambda k: sum((fa[s][k].get('submit_nn') or 0) for s in ('R1', 'R2', 'R4'))
    c = S['v2_continuity']
    lines = [
        'V1 (150-run campaign, Task 12D): odometry-topic loss, fault-exposed travel %.3f m → %.3f m (median)'
        % (S['v1_exposure_R5']['B'], S['v1_exposure_R5']['P']),
        '  0 false stops in %.1f healthy minutes (upper 95 %% bound %.3f /min, this setup only)'
        % (S['v1_false_stops']['exposure'], S['v1_false_stops']['ci95'][1]),
        'V2 (48-run benchmark, Task 13): temporary LiDAR / odom+TF loss missions completed',
        '  V2 %d/%d · plain retry %d/%d · historical (Task 12D): V1 %d/%d, standard Nav2 %d/%d'
        % tuple(c['V'] + c['G'] + c['P_hist'] + c['B_hist']),
        '  V2 does NOT outperform plain retries in mission success',
        'Goals sent while the supervisor was not NORMAL: V2 %d vs retry %d (R1, R2, R4)' % (sub('V'), sub('G')),
        'Adaptive vs fixed recovery hold, clearance → NORMAL: R5 %+.2f s, R3 %+.2f s (Task 13, n = 4 per arm)'
        % (S['adaptive_R5']['diff'], S['adaptive_R3']['diff']),
    ]
    t14 = S.get('task14') or {}
    if t14.get('line'):
        lines.append('Task 14 final source: ' + t14['line'].replace('V-L ', 'V−L\u00a0').replace('V-P ', 'V−P\u00a0')
                     .replace(' -', ' −'))
    return text_slide('Measured results', lines, 'Small samples (n = 1–4 per cell in V2 studies); confidence '
                      'intervals and all raw runs are in the repository reports.', size=14.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fps', type=int, default=12)
    ap.add_argument('--out', default=os.path.join(HERE, '..', 'video', 'rar_demo.mp4'))
    a = ap.parse_args()
    D = json.load(open(os.path.join(HERE, 'data', 'demo_data.json')))
    comps = {c['id']: c for c in D['comparisons']}
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    vw = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*'avc1'), a.fps, (W, H))
    if not vw.isOpened():
        raise SystemExit('OpenCV H.264 writer unavailable')
    total = [0]
    keyframes = {}

    def put(frame, secs=None):
        bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        for _ in range(int((secs or 0) * a.fps) or 1):
            vw.write(bgr)
            total[0] += 1
    put(text_slide('Reliability-Aware Autonomous Robot',
                   ['Sensor fault detection, reliability-aware velocity enforcement',
                    'and fault-aware mission restoration for Nav2',
                    '', '  Recorded simulation evidence · ROS 2 Jazzy · Nav2 · Gazebo Harmonic'],
                   'Simulation only. No real-world safety claim; harm prevention was not tested.'), 5)
    put(text_slide('The problem',
                   ['A navigation stack consumes LiDAR and odometry it cannot verify.',
                    '  Odometry-topic loss: standard Nav2 keeps driving on stale data.',
                    '  Short LiDAR loss: localisation TF goes stale and Nav2 aborts the goal.',
                    'V1 detects and enforces; V2 restores the mission on fresh evidence.']), 7)
    put(architecture_slide(), 9)
    plan = [('clean', 8), ('odom_loss', 18), ('lidar_loss', 24), ('permanent', 16), ('recovery', 18),
            ('supervisor_loss', 10)]
    for cid, secs in plan:
        if cid not in comps:
            continue
        frames = comparison_frames(comps[cid], D['world'], a.fps, secs)
        keyframes[cid] = frames[int(len(frames) * 0.62)]
        for fr in frames:
            put(fr)
        put(frames[-1], 1.5)
    put(results_slide(D['summary']), 16)
    put(text_slide('Limitations',
                   ['Simulation only: one world, one robot, two missions; small samples for V2 studies.',
                    'Fault-exposed travel is exposure, not harm: no obstacle was placed in the path.',
                    'Plain retries completed the same missions; V2 adds fault awareness, not successes.',
                    'Thresholds and the adaptive hold parameters are engineering choices, not fitted.',
                    'Wall-time latencies use an uncalibrated guest clock (about 9 % slow).']), 9)
    vw.release()
    pv = os.path.join(os.path.dirname(os.path.abspath(a.out)), 'preview')
    os.makedirs(pv, exist_ok=True)
    for cid, fr in keyframes.items():
        Image.fromarray(fr).save(os.path.join(pv, 'keyframe_%s.png' % cid))
    if 'lidar_loss' in comps:
        frames = comparison_frames(comps['lidar_loss'], D['world'], 6, 12)
        imgs = [Image.fromarray(fr).resize((800, 450), Image.LANCZOS) for fr in frames[::1]]
        imgs[0].save(os.path.join(pv, 'lidar_loss_v1_vs_v2.gif'), save_all=True, append_images=imgs[1:],
                     duration=int(1000 / 6), loop=0, optimize=True)
    print('frames', total[0], 'seconds %.1f' % (total[0] / a.fps), a.out)


if __name__ == '__main__':
    main()
