# Release Readiness (Task 15, 2026-11-28)

**Verdict: READY FOR USER REVIEW.** No release blocker was found in code, evidence or tests. Publication still needs
the user decisions in §10.

This is a final audit performed by the main developer. **It is a self-review, not an independent review.**

Scope:
- simulation only;
- no Gazebo session or benchmark was run in this task;
- no sealed evidence was modified;
- no Git staging, commit or push was performed.

## 1. Source identity

| Identity | Fingerprint (`provenance.tree_fingerprint`, all files under `src/`) | Files | Used by |
|---|---|---|---|
| V1 benchmark | `64daa024…` | 96 | Task 12D, all 150 runs |
| Task 13 validation | `a0cf935b…` | 102 | Task 13 validation, 12 runs |
| Task 13 benchmark | `2987dd5d…` | 102 | Task 13 benchmark, 48 runs |
| **Final (Task 14)** | **`26b09326…`** | 103 | Task 14, 20 runs. The current tree recomputes to this value. |

How the identities relate:
- Each identity evolved from the previous one; no cohort is pooled with another.
- Today's tree differs from the V1 freeze in 6 frozen files and from the Task 13 freeze in 10. These are the
  intentional V2 and Task 14 changes.
- All 35 Task 14 frozen files are unchanged.
- Git HEAD was `0dcb6f0` (pre-publication ID, published as `639ddd5`), and most of the final source was still
  uncommitted (§9).

## 2. Architecture (final)

```
sensors → [relay: benchmark fault injection only] → Nav2 (AMCL, planner, MPPI, BT) → velocity smoother
  → rar_velocity_limiter → Collision Monitor → /cmd_vel → ros_gz bridge → CmdVelWatchdog (gz plugin) → DiffDrive
sensor health monitor + yaw-rate consistency → /diagnostics → rar_safety_supervisor → decisions
  → limiter (enforcement)
  → rar_mission_manager (V2, opt-in) → NavigateToPose send/cancel only
```

## 3. Technical audit findings (code-level)

**Command ownership.**
- Only `rar_velocity_limiter` publishes into the chain, on `/cmd_vel_limited` (node-targeted remap of the Collision
  Monitor input).
- The mission manager imports no `Twist` and subscribes to no command topic.
- The benchmark harness only subscribes to the twist stages.
- `rar_move`, `scenario_probe` and the experiment injectors publish `/cmd_vel` or `/cmd_vel_nav`. These are
  documented experiment and manual tools, not part of the enforced launch.
- **No mission-management path bypasses the limiter, Collision Monitor or watchdog.**

**Supervisor** (`safety_supervisor.py`):
- STOP is the initial state.
- Stale diagnostics (> 0.5 s on reception time) mean STOP.
- Monitor restarts and clock discontinuities restart recovery.
- Out-of-order reports are dropped. Duplicate stamps do not refresh freshness.
- An UNKNOWN state escalates after a grace period or a duty-cycle limit.
- De-escalation always passes RECOVERY_PENDING.
- The adaptive hold applies only to sensor-only, non-recurrent episodes with positive valid-count evidence; otherwise
  it falls back to the fixed 2.0 s.
- The code matches `docs/SAFETY_SUPERVISOR.md` and V2 §4.

**Limiter** (`velocity_limiter.py`):
- It can only scale commands down (common factor in [0, 1]).
- Output is zero on STOP, on stop_required, on no, stale or malformed decisions, on a future-stamped decision, on a
  publisher count ≠ 1 and on non-finite input.
- The upward ramp has hard ceilings.
- `ReceptionClock` returns the oldest consistent candidate across CLOCK_REALTIME steps, so ages are never
  underestimated; an inconsistent stamp counts as stale.

**Mission manager** (`mission_manager.py`, checked by reading and by deterministic scenarios run in this task):
- *Priorities:* an e-stop overrides a pending cancel, while a cancel never downgrades an e-stop. Terminal states
  ignore later input. The mission e-stop is mission-level only: it cancels the Nav2 goal and blocks resubmission. The
  robot is stopped by the existing chain, not by this command.
- *Duplicate goals:* a submission is blocked while any goal on the server is active (status topic) or the mission's
  own attempt is open. A late acceptance of a timed-out or cancelled attempt is cancelled at once.
- *Budget and cooldown:* at most 4 goals, at least 3 s apart. Permanent fault: no readiness for 10 s gives
  `PERMANENT_FAULT`.
- *Task 14 delayed attribution, verified:*

  | Abort (progress hold 2 s inside the goal unless noted) | Classification | Mission outcome |
  |---|---|---|
  | code 105, 8 s after the hold | safety (`delayed`) | WAITING for readiness |
  | code 105, 22 s after the hold | unrelated | `FAILED(NAV_ABORT_UNRELATED)` |
  | code 105, no hold in this goal | unrelated | `FAILED(NAV_ABORT_UNRELATED)` |
  | code 206 (planner), 8 s after | unrelated | `FAILED(NAV_ABORT_UNRELATED)` |
  | code 103, 8 s after | unrelated | `FAILED(NAV_ABORT_UNRELATED)` |

  An earlier safety stop therefore does **not** make an unrelated failure retryable. Two caveats remain:
  - A progress-type abort (104, 105 or 107) within 20 s of a hold in the same goal is retried even if its real cause
    was unrelated. That ambiguity is inherent to the error codes, and the retry is still bounded by readiness, budget
    and deadline.
  - With an unobservable supervisor and an unknown code, the abort counts as safety-related. No resubmission can
    follow without fresh NORMAL, so the mission ends in `PERMANENT_FAULT`.
- *Clock jumps:* a backward sample cancels the goal and fails the mission. A forward jump resets the settle timer.
  When samples stop, the sim deadline extrapolates at wall rate.

**Finding L1 (non-blocking, newly documented).**
- **Mechanism:** sampled sim time comes from the supervisor's `monitor_stamp_s`. When the *monitor* stops while the
  supervisor runs, decisions stay fresh but carry a frozen stamp, so the simulation-time deadline stops advancing.
- **Reproduced:** a deterministic scenario with a 29 s outage and a 20 s deadline left the mission ACTIVE. Only the
  220 s wall backstop bounds it.
- **Impact:** safety is unaffected, because the supervisor is in STOP_REQUIRED (diagnostics stale) and the limiter
  outputs zero. This is a liveness and deadline-accuracy limitation.
- **Docs:** the V2 document's statement "conservative when samples stop (supervisor loss)" is correct only for
  supervisor loss. That document is a Task 13 frozen file and was not edited; the limitation is recorded here and in
  the README.
- **Behaviour:** frozen production behaviour was not changed.

**Other observations (non-blocking):**
- The manager judges decision freshness on callback time, not DDS reception time. A queued decision can therefore only
  look older, which is conservative.
- In the `none` policy, a goal rejection is labelled `GOAL_NOT_ACCEPTED`.

**Missing and orphan processes.**
- The conflict guard is argv-based.
- `SimSession.stop` waits until gz has fully exited.
- The profiler kills whole process groups (Task 14 orphan lesson).
- The known upstream gz teardown hang (about 4–5 % of probes, `docs/SHUTDOWN_TASK9.md`) remains.

**Evidence persistence.**
- The mission event log uses append + fsync.
- Per-run manifests are written by the campaign runner and verified below.

**Safety claims.** Every safety statement remains simulation-only. Harm avoidance was never tested.

## 4. Regression

| Check | Result |
|---|---|
| Clean build in an isolated copy of `src/` (no reuse of `build/`/`install/`) | OK, about 30 s |
| `RAR_SKIP_SIM=1 colcon test` + `colcon test-result` (isolated copy) | **669 tests, 0 errors, 0 failures, 31 skipped**: 27 simulation tests by design, 4 that need the local evidence under `results/` |
| Those evidence-dependent test files in the full repository | 66 passed, 0 skipped |
| Watchdog gtests (included above) | 30 passed |
| Entry points (`ros2 pkg executables`) | 13, including every documented executable |
| README commands | `rar_benchmark run` options, `rar_benchmark_campaign start --plan-file`, `nav2_enforced.launch.py` arguments (`--show-args`) all resolve |
| Full simulation suite | **not run** (no Gazebo authorized) |

Counts compared with Task 14 (639 tests, 27 skipped):
- The Task 14 figure excluded the 30 watchdog gtests.
- The 4 extra skips come from the isolated copy, which has no `results/`.

Hidden dependencies:
- Active source and analysis code has no absolute-path, temporary-directory or machine dependency;
  `/tmp` and `/home/u` strings occur only as test fixtures.
- Historical Task 11B.1 and 11B.2 evidence scripts reference an external local directory. They are not needed for
  any headline claim.

## 5. Scientific evidence verification

**Seals and manifests:**
- Sealed V1 evidence matches the Task 12E hash list: 1060 files OK.
- Per-run manifests verify: 150/150 (12D), 12/12 (13 validation), 48/48 (13 benchmark), 20/20 (14).
- The Task 13 and 14 freeze files verify. The only freeze discrepancy is the documented one
  (`docs/V2_FAULT_TOLERANT_NAVIGATION.md`, Task 13).

**Run counts and source fingerprints:**
- Task 12D: 150 attempted, 149 valid. R3_M1_P_r02 is excluded; its diagnostic re-analysis is kept separately and
  labelled.
- Task 13: 12 validation runs (all `a0cf935b…`) and 48 benchmark runs (all `2987dd5d…`), all valid.
- Task 14: 20 runs, all valid, all `26b09326…`.

**Reproducibility (outputs regenerated into scratch directories and compared byte for byte):**

| Analysis | Result |
|---|---|
| Task 12E `run_all.sh` (4 min 52 s) | runs, summary, episodes, host conditions, diagnostic re-analysis, demo candidates and all 4 tables **identical** |
| Task 13 `extract_v2` + `stats_v2` | runs.jsonl, summary.json, tables.md **identical** |
| Task 14 `extract_t14` + `stats_t14` | runs.jsonl, summary.json, tables.md **identical** |
| Dashboard export (pre-Task-15 script) | demo_data.json and data.js **identical** |

Two `audit.json` fields differ, both expected:
- the working-tree identity, which is now `26b09326…` with the files changed since the V1 freeze listed;
- the re-analysis error of the excluded run under *current* code. The original `TypeError` no longer occurs because
  the Task 13 scorer fix removed it.

Registered results use each run's sealed `analysis.json` from the historical scorer and are unchanged.

**Headline claims checked against the generated summaries:**

| Claim | Value | Check |
|---|---|---|
| R5 exposure, V1 | 0.450 → 0.043 m, −90 % (n = 12 + 12) | ✓ |
| R3 exposure, V1 | 0.344 → 0.071 m, −79 % | ✓ |
| False stops, V1 | 0 in 38.6 healthy min, upper 95 % 0.096 /min | ✓ |
| Clean overhead, V1 | ratio 1.013 [0.990, 1.051], not equivalence | ✓ |
| Mission continuity, Task 13 | V 8/8, G 8/8 vs historical P 0/14, B 0/14 | ✓ |
| Goals sent while not NORMAL, Task 13 | V 0 vs G 22 | ✓ |
| Adaptive hold: R5 clearance → NORMAL | −0.454 s [−0.470, −0.424] | ✓ |
| Adaptive hold: R3 clearance → NORMAL | −0.844 s [−0.870, −0.819] | ✓ |
| Task 14 targeted runs | 20/20 valid, 0 unsafe | ✓ |
| Task 14 CPU | live V − L −0.92 cores (n = 2 per arm, descriptive); offline 0.357 → 0.070 cores | ✓ |

**Wording corrected in unsealed documentation:**
- The README now says "launch-tree CPU", where it previously said "mission-manager CPU".
- Zero counts are stated as observations, not probabilities.
- Diagnosis is stated as naming a stream, not identifying the failed physical sensor.
- Stale development-history statements were qualified.
- Dashboard and video comparisons pairing different campaigns are labelled as historical pairings.

## 6. Dashboard

Verified in headless Chrome (an existing Windows installation, throwaway profile):
- viewports 1440×2050, 1920×1080, 1280×800 and 820×2400;
- all six comparisons rendered to the end of playback with no JavaScript error;
- play/pause, speed, the stop at the end of the range and the restart were checked with synthetic timestamps;
- missing streams show "not recorded"; supervisor loss shows `NO_DATA` (grey); runs without a mission manager are
  marked;
- the replay badge is shown, and live mode is badged separately and never mixed with recorded runs;
- the warehouse visual-skin disclaimer appears on the map, in the caption and in the footer.

Fixes made:
- cohort notes on each comparison;
- the historical label on V1 0/14;
- an ambiguous caption ("V2 sends none") reworded;
- no header wrap at 1440 px;
- long state names break only after underscores;
- the live-mode goal count no longer shows `undefined`;
- the stale live-bridge name in a comment.

Not verified:
- real-time animation smoothness, because headless Chrome does not advance animation frames in real time;
- the Node smoke test, because Node.js is not installed on this host.

## 7. Video

The original video decoded fully (1788 frames, 149 s, 1280×720, avc1). Frame sampling every 5 s showed concrete
defects:
- long outcome titles overlapped the metrics line;
- the legend text ran into axis tick labels;
- the results slide gave V1 0/14 without "historical".

The fix and re-render (about 2.5 min) addressed these:
- metrics and run identity moved inside the panel, on a background box;
- the legend split into three lines;
- cohort notes and historical labels added.

The new `rar_demo.mp4` decodes fully: 1788 frames, 149.0 s, 1280×720, H.264, 1.35 MB. The key frames and the README GIF
(2.3 MB, 800×450) were regenerated by the same script, and all values still come from the exported data. The
pre-Task-15 asset hashes were recorded in the session scratch area only. The old video is reproducible from the
previous script version, not from Git, because these assets are uncommitted.

## 8. README

Changes:
- "How it works" now lists each mechanism with its thresholds, all checked against the code.
- The limitations are completed.
- The CPU row is corrected.
- The dashboard visual skin and historical pairings are stated.
- Reproduction depends on the evidence archive, and that is now stated.
- Stale development-history statements were qualified, and a Task 12 summary was added.
- The verification status was updated.

All relative links and image paths in the README resolve to existing files.

## 9. Publication manifest (measured apparent sizes)

| Class | Content | Files | Size | Publish |
|---|---|---|---|---|
| A | `src/` (2 packages, tests) | 103 | 1.4 MB | Git |
| B | `README.md`, `docs/`, `.gitignore`, `.gitattributes`, `results/COLCON_IGNORE` | 32 | 0.5 MB | Git |
| C | analysis, tool, demo and profiling scripts of Tasks 12–14 | 20 | 0.7 MB | Git |
| D | compact evidence: RESULTS, summaries, tables, figures, runs.jsonl, plans, FROZEN_SOURCE, freeze hashes, checkpoints; per-run `MANIFEST.sha256` + `result.json` | 583 | 34.8 MB | Git |
| E | video, GIF, key frames, dashboard + data.js | 11 | 5.1 MB | Git |
| H | already-tracked history (Tasks 3–8.3 evidence) | 1826 | 68.1 MB | already in Git; keep |
| F1 | raw campaign run directories (12D, 13, 14: series, events, launch logs) | 1219 | 379 MB | external evidence archive with SHA-256 list (or Git LFS) |
| F2 | other untracked raw evidence (Tasks 6.x–12C) | 1881 | 92 MB | user choice: archive with F1, or Git |
| G | never: local development configuration, `.vscode/`, `build/`, `install/`, `log/`, caches and private working notes | – | 49 MB | no (ignored or excluded locally) |

Notes on the manifest:
- **Estimated repository size:** about 110 MB of working tree with A–E + H, or about 200 MB with F2. The current
  `.git` is 43 MB.
- **File limits:** the largest candidate file is 8.1 MB, far below GitHub's 50 MB warning and 100 MB limit.
- **LFS or archive:** LFS is not needed for A–E. An external archive (for example a release asset or a DOI archive)
  is the simplest way to publish F1. Neither has been configured.
- **Discarded profiling run:** `results/task14/profiling/profile_results_DISCARDED_orphan_contaminated.json` is
  cited in the Task 14 report. Publish it with D.
- **What the published set supports:** D supports every published number through runs.jsonl and the generated
  summaries. Re-running extraction needs F1.

## 10. Privacy and Git hygiene

- No credentials, tokens or private keys were found.
- Local development configuration is excluded through local Git mechanisms only.
- Already-published history and its handling are recorded in the publication record
  ([PUBLICATION.md](PUBLICATION.md)).
- Local user paths, the machine name and private addresses in recorded logs were replaced with placeholders
  throughout the published history ([PUBLICATION.md](PUBLICATION.md) §5).
- Maintainer e-mail in `package.xml` and `setup.py` is standard ROS metadata.

## 11. Remaining findings

| Finding | Class |
|---|---|
| Release blockers | **none** |
| L1: sampled sim deadline frozen during a monitor outage (wall backstop only) | non-blocking limitation |
| Delayed rule never exercised live; its no-retry rule for unrelated aborts rests on deterministic and ROS-only tests | non-blocking limitation |
| Simulation only; one world; small V2 samples; harm avoidance untested; plain retries match V2 in success | non-blocking limitation |
| Guest wall clock uncalibrated (about 9 %) | non-blocking limitation |
| Upstream gz teardown hang (about 4–5 %) | non-blocking limitation |
| Full simulation suite not re-run in Task 15 | non-blocking limitation |
| Dashboard animation smoothness and Node smoke test not re-verified | non-blocking limitation |
| Fold the L1 note into the V2 document at its next authorized revision | optional future improvement |
| Add `*.mp4`/`*.gif` LFS only if assets grow | optional future improvement |

## 12. Manual review before publication

1. Open the README in a Markdown viewer, then `results/task14/demo/dashboard/index.html` in a browser.
2. Watch `results/task14/video/rar_demo.mp4`.
3. Decide on F1/F2 publication (archive or LFS) and on the privacy items in §10.

## 13. Recommended commit and publication sequence (not executed)

1. **Review the index first:**

   ```
   git status
   git diff --cached --name-status
   ```

   Stage only explicit paths, never `git add -A`.
2. **Commit 1, source:** `src/` (new modules, launches, tests, `setup.py`, `package.xml`).
3. **Commit 2, documentation:** `README.md`, `docs/*.md` (including this file), `.gitattributes`.
4. **Commit 3, compact evidence:** class D and C files of Tasks 9–14, plus E. Check every path against class G
   before staging.
5. **Before pushing:** confirm that the pre-commit hooks pass without bypassing them.
6. **Raw evidence:** package F1 (and F2 if chosen) as a compressed archive with a SHA-256 list; link it from the
   README and RESULTS files.
7. **Tag** the final commit only after your review.
