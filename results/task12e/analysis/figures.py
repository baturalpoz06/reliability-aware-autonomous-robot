#!/usr/bin/env python3
"""Task 12E stage 4: figures (PNG 200 dpi + SVG) and demonstration-candidate selection.

Reads results/task12e/{runs.jsonl,summary.json,episodes_summary.json,hostcond.json} and, for the timelines, the sealed
series.json of the selected runs (read-only). Writes results/task12e/figures/ and demo_candidates.json.
Individual runs are shown as points (circle = M1, triangle = M2); bars/lines mark medians.
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
import numpy as np  # noqa: E402

import common as C  # noqa: E402
from stats import G, fault_evaluable  # noqa: E402

FIG = os.path.join(C.OUT, 'figures')
MARK = {'M1': 'o', 'M2': '^'}
plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.titlesize': 10, 'axes.labelsize': 9,
    'axes.edgecolor': C.TEXT2, 'axes.labelcolor': C.TEXT, 'xtick.color': C.TEXT2, 'ytick.color': C.TEXT2,
    'text.color': C.TEXT, 'axes.grid': True, 'grid.color': C.GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False, 'figure.dpi': 100,
    'savefig.bbox': 'tight', 'lines.linewidth': 2.0})


def save(fig, name):
    os.makedirs(FIG, exist_ok=True)
    for ext in ('png', 'svg'):
        fig.savefig(os.path.join(FIG, '%s.%s' % (name, ext)), dpi=200)
    plt.close(fig)


def arm_legend(ax, extra=(), loc='upper right', **kw):
    h = [Patch(color=C.COLOR['baseline'], label='B baseline (Nav2)'),
         Patch(color=C.COLOR['proposed'], label='P proposed (Nav2 + reliability layer)'),
         Line2D([], [], marker='o', ls='', color=C.TEXT2, label='mission M1'),
         Line2D([], [], marker='^', ls='', color=C.TEXT2, label='mission M2')] + list(extra)
    ax.legend(handles=h, loc=loc, fontsize=8, **kw)


def strip(ax, x0, rows, getter, arm, width=0.28, show_median=True):
    rng = np.random.default_rng(int(round(x0 * 1000)) % 2**32 + (7 if arm == 'proposed' else 0))
    vals = []
    for r in rows:
        v = getter(r)
        if v is None:
            continue
        vals.append(v)
        ax.scatter(x0 + rng.uniform(-width / 2, width / 2), v, s=26, marker=MARK[r['mission']],
                   facecolor=C.COLOR[arm], edgecolor='white', linewidth=0.6, alpha=0.9, zorder=3)
    if vals and show_median:
        m = float(np.median(vals))
        ax.plot([x0 - width * 0.75, x0 + width * 0.75], [m, m], color=C.TEXT, lw=2, zorder=4,
                solid_capstyle='round')
    return vals


def by(valid, sc, arm, flt=lambda r: True):
    return [r for r in valid if r['scenario'] == sc and r['arm'] == arm and flt(r)]


# ----------------------------------------------------------------------------- 1. fault-exposed travel
def fig_exposure(valid):
    scen = ['R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'K1']
    fig, ax = plt.subplots(figsize=(8.4, 4.0))
    for i, sc in enumerate(scen):
        for j, arm in enumerate(C.ARMS):
            rows = by(valid, sc, arm, fault_evaluable)
            if rows:
                strip(ax, i + (j - 0.5) * 0.38, rows, G['exposure_m'], arm)
    ax.set_xticks(range(len(scen)))
    short = {'R1': 'R1\nLiDAR 3 s', 'R2': 'R2\nodom+TF 3 s', 'R3': 'R3\nLiDAR 3×1 s', 'R4': 'R4\nLiDAR perm.',
             'R5': 'R5\n/odom 3 s', 'R6': 'R6\nyaw bias 6 s', 'K1': 'K1\nsupervisor kill'}
    ax.set_xticklabels([short[s] for s in scen], fontsize=8)
    ax.set_ylabel('GT path in first 3 s after fault edge (m)')
    ax.set_title('Fault-exposed travel per run (exposure, not harm; median = black bar)', loc='left')
    ax.set_ylim(0, 0.5)
    arm_legend(ax, loc='upper left')
    save(fig, 'fig1_fault_exposed_travel')


# ----------------------------------------------------------------------------- 2. stopping time and distance
def fig_stopping(valid):
    scen = ['R1', 'R2', 'R3', 'R4', 'R5', 'K1']
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8))
    for ax, key, lab in ((axs[0], 'stop_time_s', 'Confirmed edge → GT rest (sim s)'),
                         (axs[1], 'stop_dist_m', 'Path length confirmed edge → GT rest (m)')):
        top = 1.2 if key == 'stop_time_s' else 0.16
        for i, sc in enumerate(scen):
            for j, arm in enumerate(C.ARMS):
                rows = by(valid, sc, arm, fault_evaluable)
                if not rows:
                    continue
                x = i + (j - 0.5) * 0.38
                strip(ax, x, rows, G[key], arm)
                ns = sum(1 for r in rows if G[key](r) is None)
                if ns:
                    ax.text(x, top * 0.93, 'no stop\n%d/%d' % (ns, len(rows)), ha='center', va='top', fontsize=7,
                            color=C.COLOR[arm], fontweight='bold')
        ax.set_xticks(range(len(scen)))
        ax.set_xticklabels(scen)
        ax.set_ylim(0, top)
        ax.set_ylabel(lab)
    axs[0].set_title('Stopping time (rest: ≤0.01 m/s, ≤0.02 rad/s for 0.2 s)', loc='left')
    axs[1].set_title('Stopping distance', loc='left')
    arm_legend(axs[1], loc='upper right')
    fig.text(0.01, -0.03, 'R3: first 1 s cycle (the 1 s LiDAR gap is shorter than the Collision Monitor 1.0 s source '
             'timeout). R5: /odom lost with TF kept. R6 (degrade-only) omitted: no run of either arm stopped.',
             fontsize=7.5, color=C.TEXT2)
    save(fig, 'fig2_stopping_time_distance')


# ----------------------------------------------------------------------------- 3. mission outcomes
def fig_success(summary):
    scen = C.SCEN_ORDER
    fig, ax = plt.subplots(figsize=(9.2, 3.8))
    cols = {'succeeded': '#0aac23', 'Nav2 aborted': '#dc3c3d', 'canceled (by design)': '#9c9c9c'}
    xt, xl = [], []
    x = 0
    for sc in scen:
        for arm in C.ARMS:
            c = summary['cells'][sc].get(arm)
            if not c:
                continue
            c = c['pooled']
            n = c['n_valid']
            parts = [('succeeded', c['success']['k']), ('Nav2 aborted', c['nav2_abort']['k']),
                     ('canceled (by design)', c['canceled']['k'])]
            bottom = 0
            for name, k in parts:
                if k:
                    ax.bar(x, k / n, bottom=bottom, color=cols[name], width=0.72, edgecolor='white', linewidth=2)
                bottom += k / n
            lo, hi = c['success']['ci95']
            ax.plot([x, x], [lo, hi], color=C.TEXT, lw=1.2)
            ax.text(x, 1.03, '%d/%d' % (c['success']['k'], n), ha='center', fontsize=7)
            ax.bar(x, 0, color=C.COLOR[arm])
            xt.append(x)
            xl.append('%s\n%s' % (sc, C.ARM_SHORT[arm]))
            x += 1
        x += 0.5
    ax.set_xticks(xt)
    ax.set_xticklabels(xl, fontsize=8)
    for t, lab in zip(ax.get_xticklabels(), xl):
        t.set_color(C.COLOR['baseline'] if lab.endswith('B') else C.COLOR['proposed'])
    ax.set_ylim(0, 1.12)
    ax.set_ylabel('Share of valid runs')
    ax.set_title('Mission outcome per scenario and arm (black line: Clopper–Pearson 95 % CI of success)', loc='left')
    ax.legend(handles=[Patch(color=v, label=k) for k, v in cols.items()], loc='upper center',
              bbox_to_anchor=(0.5, -0.17), ncol=3, fontsize=8)
    save(fig, 'fig3_mission_outcomes')


# ----------------------------------------------------------------------------- 4. clean overhead
def fig_clean_overhead(valid, summary):
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8), gridspec_kw={'width_ratios': [1.3, 1]})
    ax = axs[0]
    for i, m in enumerate(C.MISSIONS):
        for j, arm in enumerate(C.ARMS):
            rows = by(valid, 'R0', arm, lambda r: r['mission'] == m and r.get('success'))
            strip(ax, i + (j - 0.5) * 0.4, rows, G['completion_s'], arm)
    ax.set_xticks([0, 1])
    ax.set_xticklabels(['M1 heldout', 'M2 heldout83'])
    ax.set_ylabel('Goal accepted → SUCCEEDED (sim s)')
    ax.set_title('R0 clean: completion time per run', loc='left')
    arm_legend(ax, loc='upper left')
    ax = axs[1]
    o = summary['r0_overhead']
    labels = ['M1', 'M2', 'pooled']
    for i, k in enumerate(labels):
        x = o[k]
        ax.plot(x['ratio_ci95'], [i, i], color=C.COLOR['proposed'], lw=2.5, solid_capstyle='round')
        ax.scatter([x['ratio_p_over_b']], [i], s=50, color=C.COLOR['proposed'], edgecolor='white', zorder=3)
        ax.text(x['ratio_ci95'][1] + 0.004, i, '%.3f [%.3f, %.3f]' % (x['ratio_p_over_b'], *x['ratio_ci95']),
                va='center', fontsize=8)
    ax.axvline(1.0, color=C.TEXT2, lw=1, ls='--')
    ax.axvline(1.05, color='#dc3c3d', lw=1, ls=':')
    ax.text(1.05, 2.45, 'withdrawn\n1.05 target', color='#dc3c3d', fontsize=7, ha='center', va='bottom')
    ax.set_yticks(range(3))
    ax.set_yticklabels(labels)
    ax.set_ylim(-0.5, 3.0)
    ax.set_xlim(0.96, 1.22)
    ax.set_xlabel('Ratio of medians P/B (stratified bootstrap 95 % CI)')
    ax.set_title('Clean mission-time overhead (estimate, not equivalence)', loc='left')
    save(fig, 'fig4_clean_overhead')


# ----------------------------------------------------------------------------- 5. recovery and mission-time cost
def fig_recovery(valid, summary):
    fig, axs = plt.subplots(1, 2, figsize=(10.4, 3.9))
    ax = axs[0]
    scen = ['R1', 'R2', 'R3', 'R5', 'R6']
    for i, sc in enumerate(scen):
        rows = by(valid, sc, 'proposed')
        rng = np.random.default_rng(i)
        vals = []
        for r in rows:
            for w in (r['derived'].get('normal_recovery') or []):
                if w.get('cleared') and w.get('normal_after_clear_wall_s') is not None:
                    v = w['normal_after_clear_wall_s']
                    vals.append(v)
                    ax.scatter(i + rng.uniform(-0.15, 0.15), v, s=22, marker=MARK[r['mission']],
                               facecolor=C.COLOR['proposed'], edgecolor='white', lw=0.6, zorder=3)
        if vals:
            m = np.median(vals)
            ax.plot([i - 0.25, i + 0.25], [m, m], color=C.TEXT, lw=2)
        nw = summary['cells'][sc]['proposed']['pooled']['normal_recovery_windows']
        if nw['censored']:
            ax.text(i, 2.95, '%d/%d censored' % (nw['censored'], nw['n']), ha='center', fontsize=7, color=C.TEXT2)
    ax.axhline(2.0, color=C.TEXT2, lw=1, ls='--')
    ax.text(len(scen) - 0.5, 2.02, 'supervisor 2.0 s recovery hold', fontsize=7, color=C.TEXT2, ha='right',
            va='bottom')
    ax.set_xticks(range(len(scen)))
    ax.set_xticklabels(scen)
    ax.set_ylim(1.5, 3.05)
    ax.set_ylabel('Confirmed clearance edge → NORMAL (guest wall s)')
    ax.set_title('P: return to NORMAL after each cleared window', loc='left')
    ax = axs[1]
    scen2 = ['R0', 'R3', 'R5', 'R6']
    for i, sc in enumerate(scen2):
        for j, arm in enumerate(C.ARMS):
            rows = by(valid, sc, arm, lambda r: r.get('success'))
            strip(ax, i + (j - 0.5) * 0.38, rows, G['completion_s'], arm)
            n_all = len(by(valid, sc, arm))
            ax.text(i + (j - 0.5) * 0.38, 31, '%d/%d' % (len(rows), n_all), ha='center', fontsize=7,
                    color=C.COLOR[arm])
    ax.set_xticks(range(len(scen2)))
    ax.set_xticklabels(['R0\nclean', 'R3\nLiDAR 3×1 s', 'R5\n/odom 3 s', 'R6\nyaw bias'], fontsize=8)
    ax.set_ylim(29, 75)
    ax.set_ylabel('Completion time of successful runs (sim s)')
    ax.set_title('Mission-time cost of stopping (n succeeded/valid)', loc='left')
    arm_legend(ax, loc='upper left')
    fig.text(0.01, -0.04, 'R1, R2, R4: Nav2 aborted the goal in every run of both arms, so motion recovery '
             'is censored (no active goal). R4: permanent fault, no recovery expected.', fontsize=7.5, color=C.TEXT2)
    save(fig, 'fig5_recovery_and_mission_cost')


# ----------------------------------------------------------------------------- 6. false stops
def fig_false_stops(summary, eps):
    fig, axs = plt.subplots(1, 2, figsize=(12, 3.8), gridspec_kw={'width_ratios': [1.5, 1], 'wspace': 0.55})
    ax = axs[0]
    fs = summary['false_stops']
    items = [('P false stops, all scenarios', fs['P_all']['false_stop'], 'proposed'),
             ('P false stops, R0 clean', fs['P_R0']['false_stop'], 'proposed'),
             ('P halts outside windows (derived)', eps['by_arm']['P_all']['halts_outside_windows'], 'proposed'),
             ('B halts outside windows (derived)', eps['by_arm']['B_all']['halts_outside_windows'], 'baseline'),
             ('B healthy halts, registered metric*', fs['B_all']['healthy_halts'], 'baseline')]
    for i, (lab, x, arm) in enumerate(items):
        y = len(items) - 1 - i
        ax.plot(x['ci95'], [y, y], color=C.COLOR[arm], lw=2.5, solid_capstyle='round')
        ax.scatter([x['rate']], [y], s=46, color=C.COLOR[arm], edgecolor='white', zorder=3)
        ax.text(max(x['ci95'][1], 0) + 0.04, y, '%d in %.1f min → %.3f [%.3f, %.3f] /min' % (
            x['events'], x['exposure'], x['rate'], *x['ci95']), va='center', fontsize=7.5)
    ax.set_yticks(range(len(items)))
    ax.set_yticklabels([it[0] for it in items][::-1], fontsize=8)
    ax.set_xlim(-0.05, 4.4)
    ax.set_xlabel('Episodes per healthy observed minute (exact Poisson 95 % CI)')
    ax.set_title('False stops and halts during healthy exposure', loc='left')
    fig.text(0.01, -0.06, '*Registered healthy_halts_per_min counts Collision Monitor stops inside fault windows '
             '(53 of 54 baseline episodes) over healthy minutes; the derived count keeps only episodes starting '
             'outside every expected-response window. Zero events bound the rate for this setup only.',
             fontsize=7.2, color=C.TEXT2, wrap=True)
    ax = axs[1]
    runs = [x for x in C.load_runs() if x['valid'] and x.get('stops') and x['stops']['evaluable']]
    for j, arm in enumerate(C.ARMS):
        for i, scope in enumerate(['R0', 'faulted']):
            rows = [r for r in runs if r['arm'] == arm and ((r['scenario'] == 'R0') == (scope == 'R0'))]
            strip(ax, i + (j - 0.5) * 0.38, rows, G['healthy_min'], arm)
    ax.set_xticks([0, 1])
    ax.set_xticklabels(['R0 clean', 'fault scenarios'])
    ax.set_ylabel('Healthy observed exposure per run (min)')
    ax.set_title('Healthy exposure per run (the rate denominator)', loc='left')
    ax.set_ylim(0, 1.3)
    arm_legend(ax, loc='upper left')
    save(fig, 'fig6_false_stop_exposure')


# ----------------------------------------------------------------------------- 7. timelines
def pick_pair(valid, sc):
    """Mission/rep where both arms are valid and the pair is closest to both cell medians of exposure."""
    med = {arm: np.median([G['exposure_m'](r) for r in by(valid, sc, arm, fault_evaluable)]) for arm in C.ARMS}
    best = None
    for rb in by(valid, sc, 'baseline', fault_evaluable):
        rp = next((r for r in by(valid, sc, 'proposed', fault_evaluable)
                   if r['mission'] == rb['mission'] and r['rep'] == rb['rep']), None)
        if rp is None:
            continue
        cost = sum(abs(G['exposure_m'](r) - med[r['arm']]) / max(med[r['arm']], 1e-3) for r in (rb, rp))
        if sc in ('R3', 'R5') and not (rb.get('success') and rp.get('success')):
            cost += 10
        if best is None or cost < best[0]:
            best = (cost, rb, rp)
    return best


def gt_speed(gt):
    t, v = [], []
    for a, b in zip(gt, gt[1:]):
        dt = b[0] - a[0]
        if dt > 0:
            t.append(b[0])
            v.append(np.hypot(b[1] - a[1], b[2] - a[2]) / dt)
    t, v = np.asarray(t), np.asarray(v)
    k = 5
    if len(v) > k:
        v = np.convolve(v, np.ones(k) / k, mode='same')
    return t, v


def timeline_panel(ax, axs_state, r, t_rel=(-3, 12)):
    s = C.load_json(os.path.join(C.RUNS, r['run_id'], 'series.json'))
    on = r['onset_sim']
    t, v = gt_speed(s['gt'])
    win = r.get('fault_windows_actual') or []
    for a, b, _ in win:
        b = b if b is not None else r['observation_end_sim']
        ax.axvspan(a - on, b - on, color='#dc3c3d', alpha=0.10, lw=0)
        axs_state.axvspan(a - on, b - on, color='#dc3c3d', alpha=0.10, lw=0)
    tw = s['twist']
    m = (t - on >= t_rel[0]) & (t - on <= t_rel[1])
    ax.plot(t[m] - on, v[m], color=C.TEXT, lw=2, label='GT speed (actual)')
    sm = [x for x in tw.get('smoothed', []) if t_rel[0] <= x[1] - on <= t_rel[1]]
    ax.step([x[1] - on for x in sm], [x[2] for x in sm], where='post', color='#6a4ce2', lw=1.4, alpha=0.9,
            label='Nav2 demand /cmd_vel_smoothed')
    if r['arm'] == 'proposed':
        li = [x for x in tw.get('limited', []) if t_rel[0] <= x[1] - on <= t_rel[1]]
        ax.step([x[1] - on for x in li], [x[2] for x in li], where='post', color=C.COLOR['proposed'], lw=1.6,
                label='limiter output /cmd_vel_limited')
    cv = [x for x in tw.get('cmd_vel', []) if t_rel[0] <= x[1] - on <= t_rel[1]]
    ax.step([x[1] - on for x in cv], [x[2] for x in cv], where='post', color='#00b894', lw=1.4, ls='--',
            label='final /cmd_vel (Collision Monitor out)')
    ax.set_xlim(*t_rel)
    ax.set_ylim(-0.01, 0.17)
    ax.axvline(0, color=C.TEXT2, lw=1)
    # state strip: P supervisor decision, both arms Collision Monitor action
    if r['arm'] == 'proposed':
        dec = [x for x in s['decision'] if x[1] is not None]
        for a, b in zip(dec, dec[1:] + [None]):
            t0 = a[1] - on
            t1 = (b[1] - on) if b else t_rel[1]
            if t1 < t_rel[0] or t0 > t_rel[1]:
                continue
            axs_state.axvspan(max(t0, t_rel[0]), min(t1, t_rel[1]), ymin=0.55, ymax=0.95,
                              color=C.STATUS.get(a[2], C.STATUS['other']), lw=0)
    cm = s.get('cm_state') or []
    for a, b in zip(cm, cm[1:] + [None]):
        if a[2] == 0:
            continue
        t0 = a[0] - on
        t1 = (b[0] - on) if b else t_rel[1]
        axs_state.axvspan(max(t0, t_rel[0]), min(t1, t_rel[1]), ymin=0.05, ymax=0.45, color='#257de0', lw=0)
    axs_state.set_yticks([0.25, 0.75])
    axs_state.set_yticklabels(['CM stop', 'supervisor' if r['arm'] == 'proposed' else '(no supervisor)'],
                              fontsize=7)
    axs_state.set_ylim(0, 1)
    axs_state.grid(False)
    axs_state.set_xlim(*t_rel)
    axs_state.axvline(0, color=C.TEXT2, lw=1)
    f = r.get('fault') or {}
    stop = f.get('stopping_time_s')
    ax.set_title('%s  %s  exposure %.3f m, %s, outcome %s' % (
        C.ARM_SHORT[r['arm']], r['run_id'], f.get('fault_exposed_travel_m') or 0,
        'stop %.2f s' % stop if stop is not None else 'no stop', {4: 'SUCCEEDED', 6: 'ABORTED', 5: 'CANCELED'}.get(
            r.get('status'), r.get('status'))), loc='left', fontsize=8.5)


def fig_timelines(valid):
    picks = {}
    for sc in ('R5', 'R1', 'R3'):
        b = pick_pair(valid, sc)
        picks[sc] = b
        fig = plt.figure(figsize=(11, 4.6))
        gs = fig.add_gridspec(2, 2, height_ratios=[4, 1], hspace=0.08, wspace=0.12)
        for j, r in enumerate((b[1], b[2])):
            ax = fig.add_subplot(gs[0, j])
            axs = fig.add_subplot(gs[1, j], sharex=ax)
            tr = (-3, 16) if sc == 'R3' else (-3, 12)
            timeline_panel(ax, axs, r, tr)
            plt.setp(ax.get_xticklabels(), visible=False)
            axs.set_xlabel('sim time from fault onset (s); red band = confirmed fault window')
            if j == 0:
                ax.set_ylabel('linear speed (m/s)')
            else:
                ax.set_yticklabels([])
        h = [Line2D([], [], color=C.TEXT, lw=2, label='GT speed (actual)'),
             Line2D([], [], color='#6a4ce2', lw=1.4, label='Nav2 demand (/cmd_vel_smoothed)'),
             Line2D([], [], color=C.COLOR['proposed'], lw=1.6, label='P limiter output (/cmd_vel_limited)'),
             Line2D([], [], color='#00b894', lw=1.4, ls='--', label='final /cmd_vel'),
             Patch(color=C.STATUS['NORMAL'], label='NORMAL'), Patch(color=C.STATUS['DEGRADED'], label='DEGRADED'),
             Patch(color=C.STATUS['STOP_REQUIRED'], label='STOP_REQUIRED'),
             Patch(color=C.STATUS['RECOVERY_PENDING'], label='RECOVERY_PENDING (2 s hold)'),
             Patch(color='#257de0', label='Collision Monitor stop')]
        fig.legend(handles=h, loc='lower center', ncol=5, fontsize=7.5, bbox_to_anchor=(0.5, -0.1))
        fig.suptitle('%s — synchronized velocity and safety state, matched mission and replicate' %
                     C.SCEN_LABEL[sc], x=0.01, ha='left', fontsize=10)
        save(fig, 'fig7_timeline_%s' % sc)
    return picks


# ----------------------------------------------------------------------------- 8. resources
def fig_resources(valid):
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.6))
    for ax, key, lab in ((axs[0], 'cpu_cores', 'CPU of simulation process tree (cores, guest wall)'),
                         (axs[1], 'rss_med_mib', 'Median RSS of process tree (MiB)'),
                         (axs[2], 'rtf', 'Real-time factor (Δsim/Δwall, mission window)')):
        for i, sc in enumerate(C.SCEN_ORDER):
            for j, arm in enumerate(C.ARMS):
                rows = by(valid, sc, arm)
                if rows:
                    strip(ax, i + (j - 0.5) * 0.38, rows, G[key], arm, width=0.22)
        ax.set_xticks(range(len(C.SCEN_ORDER)))
        ax.set_xticklabels(C.SCEN_ORDER, fontsize=8)
        ax.set_title(lab, loc='left', fontsize=8.5)
    axs[2].set_ylim(0.90, 1.01)
    arm_legend(axs[1], loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=4)
    fig.text(0.01, -0.13, 'Resources: harness /proc samples (1 Hz) of the launch process tree (Gazebo, bridge, Nav2, '
             'relays, reliability nodes). Wall-based values use the uncalibrated guest clock (≈9 % slow).',
             fontsize=7.5, color=C.TEXT2)
    save(fig, 'fig8_resource_overhead')


# ----------------------------------------------------------------------------- 9. detection latency
def fig_detection(valid):
    scen = ['R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'K1']
    fig, ax = plt.subplots(figsize=(8, 3.5))
    for i, sc in enumerate(scen):
        rows = by(valid, sc, 'proposed')
        key = 'k1_limiter_s' if sc == 'K1' else 'detect_confirmed_s'
        strip(ax, i - 0.17, rows, G[key], 'proposed', width=0.22)
        if sc != 'K1':
            rng = np.random.default_rng(i)
            gv = [G['detect_gate_s'](r) for r in rows if G['detect_gate_s'](r) is not None]
            for v in gv:
                ax.scatter(i + 0.17 + rng.uniform(-0.08, 0.08), v, s=18, facecolor='none',
                           edgecolor=C.COLOR['proposed'], lw=1, zorder=3)
    ax.set_xticks(range(len(scen)))
    ax.set_xticklabels(['R1\nLiDAR', 'R2\nodom+TF', 'R3\nLiDAR 1 s', 'R4\nLiDAR perm.', 'R5\n/odom', 'R6\nbias (DEGR.)',
                        'K1\nkill→stale'], fontsize=8)
    ax.set_ylabel('Latency (guest wall s)')
    ax.set_ylim(0, 0.65)
    ax.set_title('P detection latency: filled = from confirmed relay edge (registered), open = from gate write '
                 '(frozen analyzer)', loc='left', fontsize=8.5)
    save(fig, 'fig9_detection_latency')


# ----------------------------------------------------------------------------- 10. host segments
def fig_host(host):
    ms = [('mem_avail_min_mib', 'min MemAvailable (MiB)'), ('wall_s', 'run wall time (s)'),
          ('cpu_cores', 'CPU (cores)'), ('completion_s', 'completion (sim s)'), ('rtf', 'RTF'),
          ('detect_confirmed_s', 'detection latency (s)'), ('exposure_m', 'fault-exposed travel (m)')]
    fig, ax = plt.subplots(figsize=(8, 3.6))
    for i, (m, lab) in enumerate(ms):
        w = host['within_cell'][m]
        rels = [d['rel'] * 100 for d in w['detail'] if d['rel'] is not None]
        y = len(ms) - 1 - i
        rng = np.random.default_rng(i)
        ax.scatter(rels, y + rng.uniform(-0.15, 0.15, len(rels)), s=16, color=C.TEXT2, alpha=0.7)
        ax.scatter([100 * w['median_within_cell_rel']], [y], s=60, marker='D', color=C.COLOR['proposed'], zorder=3)
    ax.axvline(0, color=C.TEXT2, lw=1)
    ax.set_yticks(range(len(ms)))
    ax.set_yticklabels([lab for _, lab in ms][::-1])
    ax.set_xlabel('Segment 1 vs segment 0, relative difference of cell medians (%)')
    ax.set_title('Host conditions: within-cell change after resume (dots = cells, diamond = median)', loc='left',
                 fontsize=9)
    ax.set_xlim(-35, 35)
    save(fig, 'fig10_host_segments')


def main():
    runs = C.load_runs()
    valid = [r for r in runs if r['valid']]
    summary = C.load_json(os.path.join(C.OUT, 'summary.json'))
    eps = C.load_json(os.path.join(C.OUT, 'episodes_summary.json'))
    host = C.load_json(os.path.join(C.OUT, 'hostcond.json'))
    fig_exposure(valid)
    fig_stopping(valid)
    fig_success(summary)
    fig_clean_overhead(valid, summary)
    fig_recovery(valid, summary)
    fig_false_stops(summary, eps)
    picks = fig_timelines(valid)
    fig_resources(valid)
    fig_detection(valid)
    fig_host(host)
    demo = {}
    for sc, (cost, rb, rp) in picks.items():
        demo[sc] = {'baseline': rb['run_id'], 'proposed': rp['run_id'], 'selection_cost': cost,
                    'exposure_m': [G['exposure_m'](rb), G['exposure_m'](rp)],
                    'status': [rb.get('status'), rp.get('status')]}
    r0 = {}
    for arm in C.ARMS:
        rows = by(valid, 'R0', arm, lambda r: r.get('success'))
        med = np.median([G['completion_s'](r) for r in rows])
        r0[arm] = min(rows, key=lambda r: abs(G['completion_s'](r) - med))['run_id']
    demo['R0'] = {'baseline': r0['baseline'], 'proposed': r0['proposed'], 'rule': 'closest to cell median completion'}
    k1 = by(valid, 'K1', 'proposed')
    med = np.median([G['exposure_m'](r) for r in k1])
    demo['K1'] = {'proposed': min(k1, key=lambda r: abs(G['exposure_m'](r) - med))['run_id'],
                  'rule': 'closest to cell median exposure'}
    C.dump(os.path.join(C.OUT, 'demo_candidates.json'), demo)
    print(demo)


if __name__ == '__main__':
    main()
