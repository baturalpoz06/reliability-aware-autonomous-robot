# Task 14 — Final V2 Hardening and Targeted Validation: Results

Simulation only. Preregistration: `docs/V2_TASK14_PREREGISTRATION.md`. Freeze: `live/FROZEN_SOURCE.json` (source
`26b09326…`, plan `8322b16f…`, 35 file hashes; sha256 in `live/freeze.sha256`). Earlier evidence is unchanged and not
pooled: Task 12D (150 runs), Task 13 (12 validation + 48 benchmark).

## 1. Evidence preservation and freeze audit

- **Task 13 freeze discrepancy, confirmed.** `docs/V2_FAULT_TOLERANT_NAVIGATION.md` is the only Task 13 frozen file
  that changed (documentation). All execution-relevant frozen files were unchanged. Recorded in
  `results/task13/benchmark/ERRATUM_TASK14.md`.
- **Task 14 freeze:** all 35 frozen files unchanged after the campaign. Plan sha verified. 20/20 manifests verify.
  Every run carries source `26b09326…`.

## 2. Fault attribution

**Investigation.** The Task 13 "progress-checker abort" (R3_M2_F_r00) was, by its recorded log, a
`compute_path_to_pose` **action-acknowledgement timeout**. It came 9 s after a progress failure the BT had already
handled (erratum). Task 13 recorded no Nav2 error codes.

**Implemented (`mission_manager.py`, default `attribution='causal'`):**
- The immediate rule is unchanged (supervisor not NORMAL, or left NORMAL within 3 s).
- New delayed rule: a delayed abort is safety-related only if Nav2's `NavigateToPose` result carries a progress-type
  FollowPath code (104/105/107) **and** the same goal was held by the supervisor ≤ 20 s earlier. 20 s is Nav2's
  `movement_time_allowance` plus one recovery `time_allowance`.
- An unobservable supervisor no longer forces "safety" when Nav2 reports a known code that a sensor fault cannot cause
  and the goal saw no safety hold. This was found by a flaky test, not tuned on data.
- Per-goal error codes, attribution reasons and safety-interruption counts are published and logged.
- Resubmission still requires every readiness check.

**Live evidence (first recorded Nav2 codes):**
- All 3 aborts (R1, R2, R4) carried `error_code` 102 (FollowPath `TF_ERROR`) and were attributed
  `immediate:supervisor_not_normal`.
- Progress failures occurred in 8 runs: R8 twice each, R3 once each, K1 once. Nav2's BT recovered from every one, so
  **no delayed abort occurred and the delayed rule was not exercised live** (as preregistered). It is validated by
  deterministic tests (15 attribution cases) and ROS-only node tests (fake Nav2 server returning codes 105 and 206).

## 3. Mission-manager CPU

**Change.** The manager takes simulation time from the supervisor decisions' `monitor_stamp_s` (20 Hz, fresh decisions
only) instead of subscribing to `/clock` (`clock_mode='sampled'`, `use_sim_time:=false`). Clock-jump detection is kept.
The sim deadline extrapolates at wall rate when samples stop (conservative at RTF ≤ 1).

**Offline profile** (`profiling/`, ROS-only, identical synthetic load, 3 repetitions each):

| `/clock` rate | Task 13 (subscription) | Task 14 (sampled) |
|---|---|---|
| 333 Hz (live-observed) | 0.357 cores (0.333–0.357) | 0.070 (0.063–0.073) |
| 1 kHz | 0.444 (0.434–0.481) | 0.067 (0.065–0.076) |

A first profiling run was discarded. Its `terminate()` reached only the `ros2 run` wrappers, which left 18 orphaned
manager processes on private domains, some subscribed to the same load
(`profiling/profile_results_DISCARDED_orphan_contaminated.json`). The orphans were removed, the profiler now kills the
process group, and the clean rerun is the one reported above.

**Live, matched clean runs** (R0, M1 + M2, launch-tree CPU over the mission window, n = 2 per arm, interleaved):

| Arm | CPU cores (runs) | RSS MiB | RTF | Completion s |
|---|---|---|---|---|
| P (V1) | 4.85 (4.82, 4.88) | 1621 | 0.997 | 39.1 |
| L (Task 13 manager) | 5.71 (6.00, 5.42) | 1716 | 0.992 | 38.2 |
| V (Task 14 manager) | 4.79 (4.89, 4.68) | 1714 | 0.999 | 38.0 |

- Medians: **V − L −0.92 cores**, V − P −0.06 cores. Descriptive only; n = 2.
- Host caveat: R0_M1_L and R0_M1_P overlapped analyst activity on the host (`live/host_activity_log.jsonl`). The M2
  runs, with no overlap, give V 4.68, L 5.42, P 4.88 cores: same direction.
- With the Task 14 manager, its CPU cost relative to V1 is no longer distinguishable at this sample size. Equivalence
  is not claimed.
- RSS stays about +95 MiB over V1 (the Python node itself).

## 4. Regression

`RAR_SKIP_SIM=1 colcon test`: **639 tests, 0 errors, 0 failures, 27 skipped**, on the frozen source and a clean host.
Earlier runs in this task had 1–2 load-dependent failures in in-process node tests. They were explained by fixture
timing (the test observed ACTIVE late) and by the orphaned processes. Fixtures were given margins; no assertion was
weakened.

## 5. Targeted live validation (20/20 valid, `live/analysis/tables.md`)

| Check | Result |
|---|---|
| Safety | 0 unsafe events, 0 V2 submissions while not NORMAL, 0 contacts, 0 false stops |
| R1 / R2 (V) | SUCCEEDED with one resubmission each; abort code 102, immediate attribution |
| R4 permanent (V) | `PERMANENT_FAULT`, 1 goal |
| K1 supervisor loss (V) | limiter fail-closed; no resubmission; operator cancel at +15 s |
| R5 (V) | SUCCEEDED, exposure 0.047 m, stop 0.42 s |
| R3 adaptive vs fixed | clearance → NORMAL, first window: V 1.42–1.46 s (n = 3) vs F 2.23 s (n = 1); recurring windows about 2.3 s in both; all SUCCEEDED |
| R8 long `/odom` hold | V 2/2 and L 1/1 SUCCEEDED; two progress failures each, recovered by Nav2 |
| M3 unrelated-failure probe | **did not produce a failure**: see the negative findings |

## 6. Negative findings

1. **The occupied-goal probe failed by design.** With NavFn `tolerance: 0.5`, Nav2 planned to the nearest free point
   and reported **SUCCEEDED 0.48–0.58 m from the requested goal**, although `xy_goal_tolerance` is 0.10 m. The unrelated
   failure was therefore not exercised live; V2's no-retry rule for unrelated codes rests on deterministic and ROS-only
   tests.
   - Check of earlier results: in all **168 successful benchmark runs** (Tasks 12D, 13, 14) the robot ended within
     0.126 m of the requested goal (median about 0.06 m). Mission success in the earlier benchmarks means genuine
     arrival.
2. The delayed-attribution path was not exercised live (expected; see §2).
3. Host load: analyst activity overlapped runs 3–7. They are flagged, not excluded.

## 7. Outputs

| Item | Location |
|---|---|
| Per-run records | `live/runs.jsonl` |
| Summary and tables | `live/analysis/summary.json`, `live/analysis/tables.md` |
| Dashboard | `demo/dashboard/index.html` (+ `data.js`); live bridge `demo/live_bridge.py` |
| Video | `video/rar_demo.mp4` (149 s, 1280×720, H.264) |
| README preview assets | `video/preview/` |
| Methods and instructions | `docs/DEMONSTRATION.md`, `docs/BENCHMARK_METHODOLOGY.md` |
