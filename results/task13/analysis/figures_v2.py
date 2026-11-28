#!/usr/bin/env python3
"""Task 13 Phase H: figures (PNG 200 dpi + SVG) for the V2 benchmark.

  python3 figures_v2.py <runs.jsonl> <summary.json> <campaign_dir> <fig_dir> [--historical results/task12e/runs.jsonl]

Points are individual runs (circle = M1, triangle = M2); black bars are medians; historical Task 12D V1 values are
drawn as hollow markers and labelled 'hist' (not pooled).
"""
import argparse
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

# reference palette, fixed slot order: B blue, P orange, V aqua, G yellow, F magenta (identity also by x position)
COL = {'baseline': '#257de0', 'proposed': '#f47230', 'v2': '#00b894', 'retry': '#f2a600', 'v2fixed': '#ee7fac'}
LAB = {'baseline': 'B Nav2', 'proposed': 'P V1', 'v2': 'V V2', 'retry': 'G retry', 'v2fixed': 'F V2 fixed hold'}
STATUS = {'NORMAL': '#0aac23', 'DEGRADED': '#fbb315', 'RECOVERY_PENDING': '#f18a59', 'STOP_REQUIRED': '#dc3c3d'}
MSTATE = {'ACTIVE': '#00b894', 'SUBMITTING': '#6a4ce2', 'WAITING': '#f2a600', 'SUCCEEDED': '#0aac23',
          'FAILED': '#dc3c3d', 'CANCELED': '#9c9c9c', 'IDLE': '#e6e6e6'}
MARK = {'M1': 'o', 'M2': '^'}
TEXT, TEXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.size': 9, 'axes.titlesize': 10, 'axes.edgecolor': TEXT2, 'text.color': TEXT,
                     'axes.labelcolor': TEXT, 'xtick.color': TEXT2, 'ytick.color': TEXT2, 'axes.grid': True,
                     'grid.color': GRID, 'axes.axisbelow': True, 'axes.spines.top': False,
                     'axes.spines.right': False, 'legend.frameon': False, 'savefig.bbox': 'tight'})


def save(fig, d, name):
    for ext in ('png', 'svg'):
        fig.savefig(os.path.join(d, '%s.%s' % (name, ext)), dpi=200)
    plt.close(fig)


def strip(ax, x, rows, get, arm, hollow=False, w=0.26):
    rng = np.random.default_rng(int(round((x + 10) * 100)) + len(arm))
    vals = []
    for r in rows:
        v = get(r)
        if v is None:
            continue
        vals.append(v)
        ax.scatter(x + rng.uniform(-w / 2, w / 2), v, s=26, marker=MARK.get(r['mission'], 'o'),
                   facecolor='none' if hollow else COL[arm], edgecolor=COL[arm] if hollow else 'white', lw=0.9,
                   zorder=3)
    if vals:
        m = float(np.median(vals))
        ax.plot([x - w * 0.7, x + w * 0.7], [m, m], color=TEXT if not hollow else TEXT2, lw=2,
                ls='-' if not hollow else ':', zorder=4)
    return vals


def legend(ax, arms, hist=False, **kw):
    h = [Patch(color=COL[a], label=LAB[a]) for a in arms]
    h += [Line2D([], [], marker='o', ls='', color=TEXT2, label='M1'),
          Line2D([], [], marker='^', ls='', color=TEXT2, label='M2')]
    if hist:
        h.append(Line2D([], [], marker='o', ls=':', mfc='none', color=TEXT2, label='Task 12D historical'))
    ax.legend(handles=h, fontsize=7.5, **kw)


def rows_of(R, sc, arm):
    return [r for r in R if r['scenario'] == sc and r['arm'] == arm]


def fig_outcomes(R, H, d):
    order = [('R1', ['proposed_hist', 'retry', 'v2']), ('R2', ['proposed_hist', 'retry', 'v2']),
             ('R3', ['proposed_hist', 'proposed', 'v2fixed', 'v2']), ('R5', ['proposed_hist', 'proposed', 'v2fixed', 'v2']),
             ('R0', ['baseline', 'proposed', 'v2']), ('R4', ['proposed_hist', 'retry', 'v2'])]
    cols = {'succeeded': '#0aac23', 'Nav2 aborted (no retry)': '#dc3c3d', 'failed: retry budget': '#f18a59',
            'failed: permanent fault': '#6a4ce2', 'canceled': '#9c9c9c'}
    fig, ax = plt.subplots(figsize=(11, 3.9))
    x, xt, xl = 0, [], []
    for sc, arms in order:
        for arm in arms:
            src = H if arm.endswith('_hist') else R
            rr = rows_of(src, sc, arm)
            if not rr:
                continue
            n = len(rr)
            k = {c: 0 for c in cols}
            for r in rr:
                if r.get('success'):
                    k['succeeded'] += 1
                elif (r.get('mission_reason') or '') == 'RETRY_BUDGET_EXHAUSTED':
                    k['failed: retry budget'] += 1
                elif (r.get('mission_reason') or '') == 'PERMANENT_FAULT':
                    k['failed: permanent fault'] += 1
                elif r.get('status') == 5:
                    k['canceled'] += 1
                else:
                    k['Nav2 aborted (no retry)'] += 1
            b = 0
            for c, v in k.items():
                if v:
                    ax.bar(x, v / n, bottom=b, color=cols[c], width=0.72, edgecolor='white', lw=2,
                           hatch='///' if arm.endswith('_hist') else None)
                b += v / n
            ax.text(x, 1.03, '%d/%d' % (k['succeeded'], n), ha='center', fontsize=7)
            xt.append(x)
            base = arm.replace('_hist', '')
            xl.append('%s\n%s%s' % (sc, LAB[base].split()[0], ' hist' if arm.endswith('_hist') else ''))
            x += 1
        x += 0.6
    ax.set_xticks(xt)
    ax.set_xticklabels(xl, fontsize=7.5)
    ax.set_ylim(0, 1.12)
    ax.set_ylabel('Share of valid runs')
    ax.set_title('Mission outcome by scenario and arm (hatched = Task 12D historical V1, n = 6–12)', loc='left')
    ax.legend(handles=[Patch(color=v, label=k) for k, v in cols.items()], loc='upper center',
              bbox_to_anchor=(0.5, -0.2), ncol=5, fontsize=8)
    save(fig, d, 'v2_fig1_mission_outcomes')


def fig_attempts(R, d):
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.6))
    for ax, key, lab in ((axs[0], lambda r: r.get('attempts'), 'Nav2 goals sent per mission'),
                         (axs[1], lambda r: r.get('submit_non_normal'), 'Goals sent while supervisor not NORMAL')):
        for i, sc in enumerate(('R1', 'R2', 'R4')):
            for j, arm in enumerate(('retry', 'v2')):
                strip(ax, i + (j - 0.5) * 0.4, rows_of(R, sc, arm), key, arm)
        ax.set_xticks(range(3))
        ax.set_xticklabels(['R1\nLiDAR 3 s', 'R2\nodom+TF 3 s', 'R4\nLiDAR permanent'])
        ax.set_title(lab, loc='left')
        ax.set_ylim(-0.3, 4.6)
    legend(axs[0], ['retry', 'v2'], loc='upper left')
    fig.text(0.01, -0.04, 'Same budget (4 goals), cooldown (3 s) and deadline for both arms; V2 resubmits only after a '
             'safety-related abort and fresh NORMAL / limiter / TF / AMCL evidence.', fontsize=7.5, color=TEXT2)
    save(fig, d, 'v2_fig2_attempts_fault_awareness')


def fig_exposure(R, H, d):
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.7))
    get = lambda r: (r.get('fault') or {}).get('fault_exposed_travel_m')
    gst = lambda r: (r.get('fault') or {}).get('stopping_time_s')
    for ax, g, lab in ((axs[0], get, 'Fault-exposed travel (m, first 3 s)'), (axs[1], gst, 'Stopping time (sim s)')):
        for i, sc in enumerate(('R1', 'R2', 'R3', 'R5', 'R4')):
            arms = ['proposed', 'retry', 'v2fixed', 'v2']
            strip(ax, i - 0.4, rows_of(H, sc, 'proposed_hist'), g, 'proposed', hollow=True, w=0.12)
            for j, arm in enumerate(arms):
                strip(ax, i - 0.2 + j * 0.15, rows_of(R, sc, arm), g, arm, w=0.1)
        ax.set_xticks(range(5))
        ax.set_xticklabels(['R1', 'R2', 'R3', 'R5', 'R4'])
        ax.set_title(lab, loc='left')
    axs[0].set_ylim(0, 0.12)
    axs[1].set_ylim(0, 0.8)
    legend(axs[1], ['proposed', 'retry', 'v2fixed', 'v2'], hist=True, loc='upper right', ncol=2)
    fig.text(0.01, -0.04, 'Safety non-regression: exposure and stopping are produced by the unchanged V1 chain in every '
             'enforced arm. Baseline (no limiter) is not shown: 0.13–0.45 m in Task 12D.', fontsize=7.5, color=TEXT2)
    save(fig, d, 'v2_fig3_exposure_stopping')


def fig_recovery(R, H, d):
    fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.7))
    first = lambda r: (r.get('normal_after_clear_s') or [None])[0]
    ax = axs[0]
    for i, sc in enumerate(('R1', 'R2', 'R3', 'R5')):
        strip(ax, i - 0.3, rows_of(H, sc, 'proposed_hist'), first, 'proposed', hollow=True, w=0.14)
        for j, arm in enumerate(('proposed', 'retry', 'v2fixed', 'v2')):
            strip(ax, i - 0.12 + j * 0.13, rows_of(R, sc, arm), first, arm, w=0.09)
    ax.axhline(2.0, color=TEXT2, ls='--', lw=1)
    ax.text(3.5, 2.02, 'V1 fixed hold 2.0 s', fontsize=7, color=TEXT2, ha='right', va='bottom')
    ax.axhline(1.0, color=TEXT2, ls=':', lw=1)
    ax.text(1.6, 1.02, 'adaptive floor 1.0 s', fontsize=7, color=TEXT2, ha='left', va='bottom')
    ax.set_xticks(range(4))
    ax.set_xticklabels(['R1', 'R2', 'R3 (1st window)', 'R5'])
    ax.set_ylim(0.8, 3.0)
    ax.set_ylabel('Clearance edge → NORMAL (guest wall s)')
    ax.set_title('Return to NORMAL after the first cleared window', loc='left')
    ax = axs[1]
    later = lambda r: r
    for j, arm in enumerate(('proposed', 'v2fixed', 'v2')):
        rr = rows_of(R, 'R3', arm)
        vals = [(r['mission'], x) for r in rr for x in (r.get('normal_after_clear_s') or [])[1:] if x is not None]
        strip(ax, j, [{'mission': m, 'v': v} for m, v in vals], lambda q: q['v'], arm)
    ax.axhline(2.0, color=TEXT2, ls='--', lw=1)
    ax.set_xticks(range(3))
    ax.set_xticklabels([LAB[a] for a in ('proposed', 'v2fixed', 'v2')])
    ax.set_ylim(0.8, 3.0)
    ax.set_title('R3 windows 2–3 (recurring: conservative fallback)', loc='left')
    legend(axs[0], ['proposed', 'retry', 'v2fixed', 'v2'], hist=True, loc='upper center', bbox_to_anchor=(0.5, -0.12),
           ncol=4)
    save(fig, d, 'v2_fig4_recovery')


def fig_completion(R, H, d):
    fig, ax = plt.subplots(figsize=(10.5, 3.8))
    comp = lambda r: r.get('completion_s')
    for i, sc in enumerate(('R0', 'R1', 'R2', 'R3', 'R5')):
        strip(ax, i - 0.38, rows_of(H, sc, 'baseline_hist'), comp, 'baseline', hollow=True, w=0.1)
        strip(ax, i - 0.26, rows_of(H, sc, 'proposed_hist'), comp, 'proposed', hollow=True, w=0.1)
        for j, arm in enumerate(('baseline', 'proposed', 'retry', 'v2fixed', 'v2')):
            strip(ax, i - 0.12 + j * 0.12, rows_of(R, sc, arm), comp, arm, w=0.08)
    ax.set_xticks(range(5))
    ax.set_xticklabels(['R0 clean', 'R1 LiDAR 3 s', 'R2 odom+TF', 'R3 LiDAR 3×1 s', 'R5 /odom 3 s'])
    ax.set_ylabel('Completion of successful missions (sim s)')
    ax.set_title('Mission completion time (first goal accepted → success); R1/R2 V1 and B never completed', loc='left')
    legend(ax, ['baseline', 'proposed', 'retry', 'v2fixed', 'v2'], hist=True, loc='upper left', ncol=4)
    save(fig, d, 'v2_fig5_completion')


def fig_resources(R, d):
    fig, axs = plt.subplots(1, 3, figsize=(10.5, 3.2))
    for ax, key, lab in ((axs[0], 'cpu_cores', 'CPU (cores, guest wall)'), (axs[1], 'rss_med_mib', 'RSS median (MiB)'),
                         (axs[2], 'rtf', 'RTF')):
        for j, arm in enumerate(('baseline', 'proposed', 'v2')):
            strip(ax, j, rows_of(R, 'R0', arm), lambda r: r.get(key), arm)
        ax.set_xticks(range(3))
        ax.set_xticklabels(['B', 'P', 'V'])
        ax.set_title('R0 ' + lab, loc='left', fontsize=9)
    save(fig, d, 'v2_fig7_resources')


def timeline(ax, axs, run_dir, title):
    res = json.load(open(os.path.join(run_dir, 'result.json')))
    s = json.load(open(os.path.join(run_dir, 'series.json')))
    on = res['onset_sim']
    a = json.load(open(os.path.join(run_dir, 'analysis.json')))
    gt = s['gt']
    t = np.array([g[0] for g in gt[1:]])
    v = np.array([np.hypot(b[1] - a_[1], b[2] - a_[2]) / max(b[0] - a_[0], 1e-6) for a_, b in zip(gt, gt[1:])])
    v = np.convolve(v, np.ones(5) / 5, mode='same')
    m = (t - on > -3) & (t - on < 40)
    for x, y, _ in a.get('fault_windows_actual') or []:
        y = y if y is not None else a.get('observation_end_sim')
        for axx in (ax, axs):
            axx.axvspan(x - on, y - on, color='#dc3c3d', alpha=0.1, lw=0)
    ax.plot(t[m] - on, v[m], color=TEXT, lw=1.8, label='GT speed')
    sm = [r for r in s['twist'].get('smoothed', []) if -3 < r[1] - on < 40]
    ax.step([r[1] - on for r in sm], [r[2] for r in sm], where='post', color='#6a4ce2', lw=1.1, label='Nav2 demand')
    li = [r for r in s['twist'].get('limited', []) if -3 < r[1] - on < 40]
    ax.step([r[1] - on for r in li], [r[2] for r in li], where='post', color='#f47230', lw=1.2, label='limiter output')
    for g in s.get('goals') or []:
        if g[3] in (2, 4, 6) and -3 < g[1] - on < 40:
            ax.axvline(g[1] - on, color={2: '#00b894', 4: '#0aac23', 6: '#dc3c3d'}[g[3]], lw=1, ls='--')
    dec = [r for r in s['decision'] if r[1] is not None]
    for r0, r1 in zip(dec, dec[1:] + [None]):
        t0, t1 = r0[1] - on, (r1[1] - on) if r1 else 40
        if t1 > -3 and t0 < 40:
            axs.axvspan(max(t0, -3), min(t1, 40), ymin=0.55, ymax=0.95, color=STATUS.get(r0[2], '#9c9c9c'), lw=0)
    ms = [r for r in s.get('mission') or [] if r[1] is not None]
    for r0, r1 in zip(ms, ms[1:] + [None]):
        t0, t1 = r0[1] - on, (r1[1] - on) if r1 else 40
        if t1 > -3 and t0 < 40:
            axs.axvspan(max(t0, -3), min(t1, 40), ymin=0.05, ymax=0.45, color=MSTATE.get(r0[2], '#9c9c9c'), lw=0)
    axs.set_yticks([0.25, 0.75])
    axs.set_yticklabels(['mission mgr', 'supervisor'], fontsize=7)
    axs.set_ylim(0, 1)
    axs.grid(False)
    ax.set_xlim(-3, 40)
    axs.set_xlim(-3, 40)
    ax.set_ylim(-0.01, 0.17)
    ax.set_title(title, loc='left', fontsize=8.5)


def fig_timeline(campaign, hist_dir, d, R=None):
    cand = [r for r in (R or []) if r['scenario'] == 'R1' and r['mission'] == 'M1' and r['arm'] == 'v2'
            and r.get('completion_s')]
    if cand:                                   # representative: closest to the R1 V2 median completion
        med = float(np.median([r['completion_s'] for r in rows_of(R, 'R1', 'v2') if r.get('completion_s')]))
        vid = min(cand, key=lambda r: abs(r['completion_s'] - med))['run_id']
    else:
        vid = 'R1_M1_V_r00'
    vr = os.path.join(campaign, 'runs', vid)
    hr = os.path.join(hist_dir, 'R1_M1_P_r03')
    if not (os.path.isdir(vr) and os.path.isdir(hr)):
        return
    fig = plt.figure(figsize=(11, 4.8))
    gs = fig.add_gridspec(2, 2, height_ratios=[4, 1], hspace=0.08, wspace=0.1)
    for j, (rd, title) in enumerate(((hr, 'V1 (12D R1_M1_P_r03): goal ABORTED +1.2 s (recording ends +7 s)'),
                                     (vr, 'V2 (%s): abort → wait → resubmit → SUCCEEDED' % os.path.basename(vr)))):
        ax = fig.add_subplot(gs[0, j])
        axs = fig.add_subplot(gs[1, j], sharex=ax)
        timeline(ax, axs, rd, title)
        plt.setp(ax.get_xticklabels(), visible=False)
        axs.set_xlabel('sim time from fault onset (s); red = confirmed LiDAR loss')
        if j == 0:
            ax.set_ylabel('linear speed (m/s)')
    h = [Line2D([], [], color=TEXT, lw=1.8, label='GT speed'), Line2D([], [], color='#6a4ce2', label='Nav2 demand'),
         Line2D([], [], color='#f47230', label='limiter output'),
         Line2D([], [], color='#00b894', ls='--', label='goal accepted'),
         Line2D([], [], color='#dc3c3d', ls='--', label='goal aborted'),
         Line2D([], [], color='#0aac23', ls='--', label='goal succeeded')]
    h += [Patch(color=c, label='sup ' + k) for k, c in STATUS.items() if k != 'DEGRADED']
    h += [Patch(color=MSTATE[k], label='mgr ' + k) for k in ('ACTIVE', 'WAITING', 'SUCCEEDED')]
    fig.legend(handles=h, loc='lower center', ncol=6, fontsize=7, bbox_to_anchor=(0.5, -0.12))
    fig.suptitle('R1 LiDAR loss 3 s, mission M1: V1 vs V2 (simulation)', x=0.01, ha='left', fontsize=10)
    save(fig, d, 'v2_fig6_timeline_R1')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs')
    ap.add_argument('summary')
    ap.add_argument('campaign')
    ap.add_argument('figdir')
    ap.add_argument('--historical', default=None)
    ap.add_argument('--historical-runs-dir', default=None)
    a = ap.parse_args()
    os.makedirs(a.figdir, exist_ok=True)
    R = [json.loads(l) for l in open(a.runs) if json.loads(l).get('valid')]
    import stats_v2
    H = stats_v2.hist_rows(a.historical)
    fig_outcomes(R, H, a.figdir)
    fig_attempts(R, a.figdir)
    fig_exposure(R, H, a.figdir)
    fig_recovery(R, H, a.figdir)
    fig_completion(R, H, a.figdir)
    fig_resources(R, a.figdir)
    if a.historical_runs_dir:
        fig_timeline(a.campaign, a.historical_runs_dir, a.figdir, R)


if __name__ == '__main__':
    main()
