# Task 12E — Final Benchmark Analysis (150-run registered campaign)

Status: **analysis complete**. No Gazebo run, no new experiment, and no change to production code or sealed evidence.
Scope: simulation only, on a single host, world and robot. **Nothing here is a real-world safety claim.**

- Evidence analysed: `results/task12d/campaign/`. Frozen source `64daa024…`, plan sha256 `941a8fcebb70fcdf…`.
  Campaign finished 27 Nov 2026 11:03.
- Registration: `docs/BENCHMARK_PREREGISTRATION.md`, with definitions from `docs/BENCHMARK_DESIGN.md` §§4.5, 5, 10–16.
- Arms:
  - **B** = `nav2_headless`, the baseline: Nav2, Collision Monitor (CM), actuator watchdog;
  - **P** = `nav2_enforced`, the proposed system: B plus the sensor-health monitor, safety supervisor and velocity
    limiter.
- Missions: **M1** `heldout`, **M2** `heldout83`.
- Analysis code and outputs live in `results/task12e/`. The sealed campaign directory is not written. Its file hashes
  are identical before and after this task (§8).

Time bases:
- **sim** = simulation time;
- **wall** = guest `time.monotonic()`, uncalibrated and about 9 % slow against NTP. All latencies and RTF use wall
  time.

Notation: `median [IQR]`; CIs are 95 %. Comparisons use a stratified bootstrap (10 000 resamples, seed 12, runs
resampled within arm × mission). Proportions use Clopper–Pearson; rates use an exact Poisson interval.

## 1. Evidence audit

| Check | Result |
|---|---|
| Plan sha256: recorded, recomputed and frozen | identical (`941a8fce…`), 150 runs; matrix R0 10, R5 6, R3 6, R1 4, R6 4, R4 3, R2 3, K1 3 per arm per mission |
| `state.json` | `finished`, 150/150 completed, valid 149, infrastructure_failure 1 |
| Checkpoint | 150 rows, orders 0–149 in sequence, one row per run directory; no run directory outside the plan |
| Manifests | 150/150 `MANIFEST.sha256` verify (no missing, changed or unlisted file) |
| Scenario assignment | 150/150 result specs (scenario, mission, arm, rep, run_id, seed) and domain IDs match `plan.json` |
| Source identity | 150/150 `src_fingerprint 64daa024…` (Git HEAD `0dcb6f0`, dirty); one watchdog plugin hash (`29b3378b…`); one package-version set. The working tree still matches all 20 frozen file hashes, so the analysis imports the frozen analyzer |
| Analyzer reproducibility | Frozen `benchmark_core.analyze`, re-run in memory on the sealed `result.json`/`series.json`, reproduces **149/149** sealed `analysis.json` exactly (to 1e-9) |
| Overlap | No run started before the previous run ended |
| Evidence and cleanup | every run `evidence_status complete`, `cleanup.ok true`, no recorded failures, no pre-existing gz process |
| Teardown escalations | 11/150 runs, in both segments (6/84 and 5/66): `ros2 launch` escalated SIGINT→SIGTERM/SIGKILL for gz or a Nav2 node after the evidence was written. Known C7 class (`docs/SHUTDOWN_TASK9.md`); no effect on recorded data |
| Masking and leakage | 0 runs with `masking_ok false`; 0 runs with `fault_ended_before_schedule`; every fault confirmed by relay edges |
| Pre-fault failures | 0 (the onset trigger fired in every fault run) |

### 1.1 Invalid run R3_M1_P_r02 (order 81): exact mechanism, supported by evidence

The run itself was **experimentally complete**: graph gate passed (all 11 checks true), goal accepted, the three
1 s LiDAR windows applied (relay edges), Nav2 SUCCEEDED, `evidence_status complete`, cleanup ok. It was classified
`infrastructure_failure` through this chain:

1. **Startup race in the recorder.** `benchmark_harness` stamps each `/scan`, `/odom` and odom-TF reception with the
   recorder's latest `/clock` value, which is `None` until the first `/clock` message arrives
   (`benchmark_harness.py:68–89`). In this run the first `/scan`, `/odom` and TF receptions (wall 22491.834–22491.840)
   arrived before the first `/clock`, so each got sim stamp `None`.
2. **Analyzer crash.** `benchmark_core.masking()` compares every reception stamp with the drop windows
   (`a + 0.1 <= t`) and raised `TypeError: '<=' not supported between instances of 'float' and 'NoneType'`. The read-only
   reproduction gives the same traceback (`benchmark_core.py:511 → 364`). The harness recorded `analysis_error` and
   wrote no `analysis.json`.
3. **Misclassification.** `benchmark_campaign.classify` reads `graph_ok` from `analysis.json`. A missing file gives
   `graph_ok = None`, which falls into the `infrastructure_failure` branch (`benchmark_campaign.py:76–80`). The
   registered definition of that class ("no accepted goal, or graph gate failed") was **not** met.

Four runs contain pre-`/clock` reception rows (R0_M1_P_r01, R0_M2_B_r04, R0_M2_P_r00, R3_M1_P_r02). Only
R3_M1_P_r02 evaluates masking on an affected stream (the LiDAR group, with drop windows). The R0 runs have no windows,
so their analysis is unaffected and is reproduced exactly.

- **Primary analysis:** the run stays **excluded**. Rule: no silent reclassification; replacement needs a new
  authorized campaign.
- **Diagnostic re-analysis:** frozen analyzer, with the four `None`-stamped rows removed
  (`reanalysis_R3_M1_P_r02_DIAGNOSTIC.json`). Result: SUCCEEDED in 50.46 s, exposure 0.069 m, stop 0.55 s, masking ok,
  0 false stops, RTF 1.000. Including it changes no conclusion (§3.3).
- **Defects (reported, not fixed):**
  - the recorder emits `None` sim stamps before `/clock`;
  - the masking routine does not tolerate them;
  - the campaign classifier labels an analysis error as an infrastructure failure instead of reading the graph gate
    from `result.json`.

### 1.2 Orphan harness (PID 183817, Task 12C.3 R1_M1_P, domain 147)

| Evidence | Assessment |
|---|---|
| Its `launch.log` ends with every launch child "finished cleanly" | Only the harness Python process (recorder node and action client) remained. No Gazebo, bridge, relay or Nav2 node from it was alive |
| Alive from Task 12C.3 until SIGKILL at the 16:11 checkpoint on 26 Nov | It overlapped segment 0 (orders 0–83) only |
| ROS isolation | It was on `ROS_DOMAIN_ID` 147. Only order 47 (`R1_M2_B_r01`) used domain 147 |
| Order 47 graph | Same publisher counts as its three R1_M2_B siblings (domains 118, 170, 202). Sole relay, bridge and CM publishers; no foreign publishers. Subscriber set identical to the siblings. Exposure 0.131 m, CM stop and Nav2 abort, like the siblings |
| Host load | Its CPU and RSS were not sampled (the harness samples only its own launch tree) |

Conclusion: no evidence of ROS-graph interference. Any residual host-load effect cannot be quantified, and it is
confounded with the segment comparison (§3).

## 2. Registered results (149 valid runs)

Exclusions: 1 (R3_M1_P_r02, §1.1). R3 P therefore has n = 11 (M1 5, M2 6). Every other cell is complete. No
primary-metric cell has more than 20 % NOT EVALUABLE runs. Full per-cell and per-mission values are in
`tables/cells.csv` and `tables/comparisons.csv`. Generated key tables are in `tables/key_tables.md`.

### 2.1 Mission outcome, fault exposure and stopping (missions pooled)

| Scenario | Arm | n | Succeeded [CP 95 %] | Nav2 abort | Fault-exposed travel m | Stopped | Stop time s (sim) | Stop distance m |
|---|---|---|---|---|---|---|---|---|
| R0 clean | B | 20 | 20/20 [83, 100 %] | 0 | – | – | – | – |
| R0 clean | P | 20 | 20/20 [83, 100 %] | 0 | – | – | – | – |
| R1 LiDAR drop 3 s | B | 8 | 0/8 [0, 37 %] | 8 | 0.131 [0.130, 0.131] | 8/8 | 0.963 [0.951, 0.970] | 0.130 |
| R1 LiDAR drop 3 s | P | 8 | 0/8 [0, 37 %] | 8 | 0.069 [0.068, 0.070] | 8/8 | 0.549 [0.542, 0.555] | 0.069 |
| R2 odom+TF drop 3 s | B | 6 | 0/6 [0, 46 %] | 6 | 0.040 [0.039, 0.041] | 6/6 | 0.355 | 0.039 |
| R2 odom+TF drop 3 s | P | 6 | 0/6 [0, 46 %] | 6 | 0.040 [0.038, 0.041] | 6/6 | 0.351 | 0.039 |
| R3 LiDAR 3 × 1 s | B | 12 | 10/12 [52, 98 %] | 2 | 0.344 [0.319, 0.375] | 0/12 | no stop | no stop |
| R3 LiDAR 3 × 1 s | P | 11 | 10/11 [59, 100 %] | 1 | 0.071 [0.064, 0.073] | 11/11 | 0.569 [0.522, 0.575] | 0.071 |
| R4 LiDAR permanent | B | 6 | 0/6 (abort) | 6 | 0.129 [0.128, 0.132] | 6/6 | 0.956 | 0.128 |
| R4 LiDAR permanent | P | 6 | 0/6 (abort) | 6 | 0.070 [0.069, 0.072] | 6/6 | 0.545 | 0.069 |
| R5 `/odom` drop, TF kept | B | 12 | 12/12 [74, 100 %] | 0 | 0.450 [0.450, 0.451] | 0/12 | no stop | no stop |
| R5 `/odom` drop, TF kept | P | 12 | 12/12 [74, 100 %] | 0 | 0.043 [0.038, 0.045] | 12/12 | 0.375 [0.346, 0.390] | 0.043 |
| R6 `/odom` yaw bias 6 s | B | 8 | 8/8 [63, 100 %] | 0 | 0.237 [0.190, 0.278] | 0/8 | (degrade case) | – |
| R6 `/odom` yaw bias 6 s | P | 8 | 8/8 [63, 100 %] | 0 | 0.157 [0.138, 0.179] | 0/8 | (degrade case) | – |
| K1 supervisor kill | P | 6 | cancel at +15 s by design (6/6) | 0 | 0.054 [0.052, 0.055] | 6/6 | 0.441 [0.432, 0.450] | 0.053 |

Notes on the table:
- R3 stopping uses the first 1 s cycle.
- R4 and K1 goals are not a success metric (cancel rule). All R4 goals were aborted by Nav2 before the cancel.

Fault-exposed travel, P − B (difference of medians, stratified bootstrap 95 % CI):

| Scenario | P − B m [95 % CI] | relative | Registered status | Per mission (P − B) |
|---|---|---|---|---|
| R5 | **−0.407 [−0.412, −0.405]** | −90 % | registered | M1 −0.409, M2 −0.406 |
| R3 | **−0.273 [−0.285, −0.269]** | −79 % | registered | M1 −0.246 [−0.264, −0.140], M2 −0.308 [−0.326, −0.293] |
| R6 | −0.080 [−0.097, −0.064] | −34 % | registered (degrade case) | M1 −0.052, M2 −0.104 |
| R1 | −0.062 (median 0.131 → 0.069) | −47 % | magnitudes only (CI exploratory: [−0.064, −0.060]) | consistent |
| R4 | −0.059 (0.129 → 0.070) | −46 % | magnitudes only | consistent |
| R2 | 0.000 (0.040 → 0.040) | +1 % | magnitudes only | no difference observed (not equivalence) |

Stopping-time differences are compared only where neither arm is censored:
- R1: P − B −0.415 s (−43 %); R4: −0.411 s (−43 %); stopping distance about −0.06 m in both. Magnitudes only.
- R2: −0.005 s.
- R3 and R5: B never stopped (12/12 censored), so no difference of medians is computed. P stopped 23/23.

Bootstrap CIs of medians at n = 6–12 per arm are narrow because the runs are nearly deterministic. They describe
resampling variability for this setup, not the variability of other hosts or worlds.

### 2.2 Detection latency (P) and component loss

Two onset definitions are reported:
- the **registered** one: the relay's confirmed fault edge to the first STOP_REQUIRED (or DEGRADED for R6) decision;
- the frozen analyzer's value, which starts at the harness gate write.

The gate write precedes the confirmed edge by up to about 0.1 s for LiDAR, because the relay confirms at the next
message. The frozen `analysis.json` values therefore overstate latency.

| Scenario | Detected | Latency from confirmed edge s (wall) | Latency from gate write s (frozen analyzer) |
|---|---|---|---|
| R1 | 8/8 STOP_REQUIRED | 0.347 [0.341, 0.352] | 0.405 [0.384, 0.424] |
| R2 | 6/6 | 0.185 [0.170, 0.191] | 0.200 [0.178, 0.219] |
| R3 | 11/11 | 0.341 [0.333, 0.373] | 0.446 [0.397, 0.495] |
| R4 | 6/6 | 0.355 [0.353, 0.366] | 0.436 [0.412, 0.478] |
| R5 | 12/12 | 0.174 [0.161, 0.189] | 0.191 [0.175, 0.210] |
| R6 | 8/8 DEGRADED | 0.522 [0.512, 0.532] | 0.540 [0.533, 0.556] |
| K1 | kill → limiter `DECISION_STALE` | 0.271 [0.243, 0.280] (n = 6) | – |

K1: the limiter failed closed in 6/6 runs. Rest followed 0.44 s (sim) after the kill, with 0.053 m travel.

### 2.3 Recovery

| Scenario | Arm | Motion recovery after clearance (sim s) | P: clearance → NORMAL (wall s) |
|---|---|---|---|
| R1, R2 | both | censored 14/14 per arm: Nav2 aborted the goal before clearance (no active goal) | R1 2.267 [2.258, 2.285] (1/8 censored at observation end); R2 2.603 [2.590, 2.626] |
| R4 | both | permanent fault; censored | censored 6/6 (no recovery expected) |
| R3 | B | did not stop (nothing to recover) | – |
| R3 | P | 2.968 [2.803, 3.067] after cycle 1 | 2.294 [2.251, 2.323]; NORMAL reached before the next drop in 33/33 cleared windows |
| R5 | B | did not stop | – |
| R5 | P | 3.349 [3.095, 3.594] | 2.613 [2.603, 2.621] |
| R6 | P | (no stop) | 2.567 [2.540, 2.593] |

Return to NORMAL is dominated by the supervisor's 2.0 s recovery hold (`RECOVERY_PENDING`, motion held at zero). With the
limiter ramp, motion (≥ 0.05 m/s) resumes about 3.0–3.3 s sim after clearance (Fig. 7).

### 2.4 Mission completion time (successful runs only; aborted runs are never counted as completions)

| Scenario | median B s | median P s | P − B s [95 % CI] | relative | Per mission |
|---|---|---|---|---|---|
| R0 | 37.50 (20/20) | 38.00 (20/20) | +0.50 [−0.38, +1.91] | +1.3 % | M1 +0.99 [−0.71, 4.88]; M2 +0.20 [−0.83, 4.55] |
| R3 | 40.06 (10/12) | 50.15 (10/11) | **+10.1 [+7.5, +21.7]** | +25 % | M1 +14.5 [+0.4, 22.8]; M2 +9.0 [+7.5, 23.1] |
| R5 | 38.73 (12/12) | 46.54 (12/12) | **+7.8 [+2.5, +15.0]** | +20 % | M1 +7.8 [−0.4, 15.0]; M2 +6.4 [−0.2, 17.0] |
| R6 | 50.74 (8/8) | 49.77 (8/8) | −1.0 [−1.4, +3.0] | −2 % | M1 +4.0; M2 −1.8 (inconsistent signs) |

**Registered clean-overhead estimand (R0, ratio of medians P/B):**
- pooled **1.013 [0.990, 1.051]**;
- M1 1.027 [0.981, 1.130];
- M2 1.005 [0.978, 1.119].

The CI includes 1.0. This is **not** evidence of equivalence. An overhead of up to about 5 % (pooled), or 12–13 %
(per mission), is compatible with the data. The withdrawn 1.05 non-inferiority target is not evaluated.

### 2.5 Clearance and contact

- Contact (footprint clearance ≤ 0): **0/149**. Near-contact (≤ 0.03 m): **0/149**.
- Minimum clearance per run is similar between arms in every scenario. The P − B medians are within ±0.003 m, except
  R6: B 0.129, P 0.146, +0.017 [−0.000, +0.020], descriptive.
- The campaign's closest approach was **R6 B, 0.088 m**. In R6 the biased `/odom` yaw rate feeds the controller in
  both arms. P slows down (DEGRADED) and stayed ≥ 0.127 m.
- The clearance proxy is geometric. No scenario places an obstacle in the path during a fault, so **harm avoidance
  was not tested**.

### 2.6 False stops and healthy exposure

| Set | Evaluable runs | Healthy observed min | False stops | Rate /min [exact Poisson 95 %] | Runs with ≥ 1 [CP 95 %] |
|---|---|---|---|---|---|
| P, all scenarios (registered) | 77 | 38.58 | **0** | 0 [0, **0.096**] | 0/77 [0, 4.7 %] |
| P, R0 only | 20 | 13.44 | 0 | 0 [0, 0.275] | 0/20 [0, 16.8 %] |

- **Healthy exposure per run:** R0 0.63 min (both arms); fault runs B 0.40, P 0.53 min (median).
- **Registered B outcome:** false stops are structurally 0. The registered arm-equivalent `healthy_halts_per_min` is
  B 54 events / 33.1 min = 1.63 [1.23, 2.13] /min, against P 2 / 38.6 min = 0.052 [0.006, 0.187] /min.
- **Scorer property found in this analysis:** the frozen scorer labels every Collision-Monitor-caused halt `cm_stop`
  *before* the window test (`benchmark_scoring.py:282–284`). 53 of B's 54 "healthy halts" are CM stops *inside*
  LiDAR/TF fault windows, counted over healthy minutes. P's 2 are single-sample `unattributed_halt` episodes inside R6
  degrade windows.
- **Derived window-restricted count** (episodes starting outside every expected-response window):
  - B: 1 in 33.1 min = 0.030 [0.001, 0.168] /min. This is one 0.20 s CM stop in clean run R0_M1_B_r03.
  - P: 0 in 38.6 min = 0 [0, 0.096] /min.

  The registered value is reported unchanged; the derived value is labelled as derived (`episodes_summary.json`).
- **Over-response:** 0 enforcement stops inside R6 degrade-only windows.
- **Validity of the bounds:** the false-stop bounds assume independent events at a constant rate, and apply to this
  host and relay configuration only. Load, other worlds and longer missions are untested.

### 2.7 Resources and real-time factor

Resources are sampled 1 Hz from `/proc` for the launch process tree over the mission window. CPU uses guest wall time.

| R0 clean, missions pooled | median B | median P | P − B [95 % CI] | relative |
|---|---|---|---|---|
| CPU (cores) | 3.96 | 4.62 | **+0.66 [+0.45, +0.93]** | +17 % |
| RSS median (MiB) | 1381 | 1627 | **+246 [+233, +253]** | +18 % |
| RSS peak (MiB) | 1519 | 1758 | +239 [+231, +249] | +16 % |
| RTF (Δsim/Δwall) | 1.000 | 1.000 | −0.000 [−0.001, 0.000] | 0 % |
| Path length (m) | 3.195 | 3.192 | −0.003 [−0.017, +0.020] | 0 % |

- Across all scenarios the arm difference is the same: about +0.6–0.7 cores and about +245 MiB in every cell
  (Fig. 8).
- RTF: median 1.000 in both arms; minimum 0.923 (B) and 0.910 (P), all above the 0.8 validity gate.
- Run wall time, median: R0 B 54.0 s, P 55.8 s; R3 57 → 69 s; R5 56 → 68 s.
- CM interventions occurred in every LiDAR-fault and R2 run of both arms. In P, the limiter had already zeroed the
  command, so those halts are classed as enforcement.

## 3. Host conditions: orders 0–83 vs 84–149

### 3.1 Composition

The segment boundary falls inside block 2, and the matrix composition differs between segments:
- **Segment 0 (26 Nov, 84 runs):** all K1, R2 and nearly all R4 runs, and blocks 0–1 of every cell.
- **Segment 1 (27 Nov, 66 runs):** R0 14 + 14, R5 7 + 7, R3 6 + 6, R1 2 + 4, R6 2 + 3, R4 1 + 0.

Raw segment medians are therefore confounded. The comparison is made **within cell** (scenario × mission × arm, 21
cells with runs in both segments): `tables/host_segments.md`, Fig. 10.

### 3.2 Within-cell change (segment 1 − segment 0)

| Metric | Median within-cell difference [95 % CI over cells] | Relative |
|---|---|---|
| Minimum MemAvailable during a run | **−316 MiB [−363, −291]** | −15 % |
| Run wall time | +1.5 s [0.0, +4.0] | +3.7 % |
| CPU of the sim tree | +0.06 cores [+0.01, +0.11] | +1.3 % |
| Completion time (successful) | +1.03 s [+0.11, +1.83] (16 cells) | +2.2 % |
| RTF | −0.0003 [−0.0006, +0.0001] | 0 % |
| Detection latency (P) | +0.009 s [−0.011, +0.032] (8 cells) | +3.9 % |
| Fault-exposed travel | −0.001 m [−0.006, +0.001] | −0.7 % |
| Stopping time | +0.001 s [−0.044, +0.042] | 0 % |
| NORMAL recovery | +0.007 s [−0.013, +0.030] | 0 % |
| Peak RSS of sim tree | −0.9 MiB [−11.5, +3.7] | 0 % |

Other segment facts:
- Invalid runs: 1/84 vs 0/66. Teardown escalations: 6/84 vs 5/66.
- The resume host sampler covers order 84 only (avail 1.33–1.50 GiB, swap 531–623 MiB).

Interpretation:
- The resumed segment ran with clearly less memory headroom and light swapping.
- Simulation timing was unchanged (RTF). Safety-response timing (detection, stopping, exposure, recovery) shows no
  detectable change.
- A small increase in mission completion (about 1 s, about 2 %) and run wall time is detectable within cells. It
  cannot be attributed: the host change, the absent orphan process and replicate-order drift are all confounded with
  the segment.

### 3.3 Pooling and sensitivity

Within each cell, segment membership is balanced across arms for R0 (6/14 in each arm), R3 (6/6) and R5 (5/7).
Segment effects therefore largely cancel in the registered B vs P comparisons. They are less balanced for R1, R6 and
R4, where only magnitudes are registered. Pooling is justified for the arm comparisons.

| Key outcome | All 149 (primary) | Orders 0–83 only | Orders 84–149 only | + R3_M1_P_r02 diagnostic |
|---|---|---|---|---|
| R0 completion ratio P/B | 1.013 [0.990, 1.051] | 1.008 [0.994, 1.022] | 1.026 [0.983, 1.163] | 1.013 [0.990, 1.051] |
| R0 CPU P − B (cores) | +0.66 [0.45, 0.93] | +0.63 [0.41, 0.81] | +0.74 [0.12, 1.46] | same |
| R0 RSS P − B (MiB) | +246 | +244 | +242 | same |
| R5 exposure P − B (m) | −0.407 | −0.407 | −0.407 | −0.407 |
| R3 exposure P − B (m) | −0.273 | −0.274 | −0.273 | −0.274 |
| R3 completion P − B (s) | +10.1 [7.5, 21.7] | +10.3 [7.9, 22.8] | +17.4 [5.3, 22.8] | +10.4 [7.7, 21.7] |
| R5 completion P − B (s) | +7.8 [2.5, 15.0] | +8.5 [6.7, 17.4] | +6.1 [−1.8, 14.3] | +7.8 |
| P false stops (upper 95 % /min) | 0 (0.096) | 0 (0.208) | 0 (0.177) | 0 (0.094) |

No conclusion changes between the subsets. The guest-clock limitation applies equally to both segments: wall-based
values (latencies, RTF, CPU per wall second, run durations) are about 9 % optimistic against NTP. Any comparison with
external wall-clock figures must account for this.

## 4. Figures and data products

All figures are in `figures/` (PNG 200 dpi + SVG), generated by `analysis/figures.py`. Points are individual runs
(circle = M1, triangle = M2); black bars are medians.

| Figure | Content |
|---|---|
| `fig1_fault_exposed_travel` | Exposure per run, B vs P, all fault scenarios |
| `fig2_stopping_time_distance` | Stopping time and distance, with "no stop" counts |
| `fig3_mission_outcomes` | Succeeded / Nav2-aborted / canceled shares, with Clopper–Pearson CIs |
| `fig4_clean_overhead` | R0 completion times per run, and the P/B ratio forest plot |
| `fig5_recovery_and_mission_cost` | P return to NORMAL per window; completion-time cost in R3/R5 |
| `fig6_false_stop_exposure` | False-stop and halt rates with exact CIs; healthy exposure per run |
| `fig7_timeline_R5` / `_R1` / `_R3` | Synchronized GT speed, Nav2 demand, limiter output, final `/cmd_vel`, supervisor state and CM stop, matched B/P runs |
| `fig8_resource_overhead` | CPU, RSS and RTF per run and scenario |
| `fig9_detection_latency` | Registered and gate-based detection latency, K1 limiter latency |
| `fig10_host_segments` | Within-cell segment differences |

| Output | Content |
|---|---|
| `analysis/run_all.sh` | Regenerates everything (about 3 min; no ROS/Gazebo needed) |
| `audit.json` | Per-run audit checks and identity |
| `runs.jsonl` | One record per run: sealed metrics plus derived metrics |
| `summary.json` | All registered statistics |
| `episodes.jsonl`, `episodes_summary.json` | Halt episodes with window placement (derived) |
| `hostcond.json` | Segment analysis |
| `demo_candidates.json` | Demonstration run selection |
| `reanalysis_R3_M1_P_r02_DIAGNOSTIC.json` | Diagnostic re-analysis of the excluded run |
| `tables/*.csv`, `tables/*.md` | Numerical tables |
| `evidence_sha256_{before,after}.txt` | Seal check of `results/task12d/` |

## 5. Critical engineering evaluation

**Measurable benefits** (safety *response*, in simulation):
- **`/odom` message loss with TF intact (R5)** is the clearest case. Standard Nav2 has no protection there: B drove
  0.45 m blind in every run and never stopped. P stopped in 0.375 s sim after 0.043 m (−90 %).
- **Intermittent short LiDAR gaps (R3)** are a second gap in standard Nav2. The CM's 1.0 s source timeout is as long
  as the 1 s gap, so B never came to rest (0.344 m exposure per first cycle). P stopped every cycle (0.071 m, −79 %).
- **LiDAR loss ≥ 3 s (R1, R4):** P stops about 0.41 s earlier and in about half the distance (0.069 vs 0.130 m).
- **Yaw-rate bias (R6):** P degrades speed, with −34 % exposure and a larger closest approach (0.127 vs 0.088 m;
  descriptive, n = 8).
- **Supervisor loss (K1):** fails closed (0.27 s to limiter stale, 0.053 m).

**Where standard Nav2 already provides comparable protection:**
- **R2** (odometry + TF loss): the CM's TF failure stops B identically (0.040 m in both arms; no difference observed).
- **R1 and R4** (sustained LiDAR loss): B's CM stops within about 0.96 s, and the residual P advantage is about
  0.06 m.
- In every LiDAR ≥ 1 s and odom+TF case, **Nav2 itself aborted the goal in both arms**. The proposed layer neither
  causes nor prevents these aborts.

**Costs and worse outcomes:**
- **Mission time:** P's stop-and-hold recovery (2.0 s hold plus ramp, about 3.0–3.3 s to motion) costs about +7.8 s
  (+20 %) in R5 and +10.1 s (+25 %) in R3. In R5 the baseline also succeeded 12/12, so the cost bought only lower
  exposure.
- **Clean overhead:** +1.3 % [−1.0, +5.1 %] mission time.
- **Resources:** +0.66 cores (+17 %) and +246 MiB (+18 %) RSS, on a host where memory headroom was already the
  binding constraint (§3).
- **Mission success:** not worsened (R3 10/11 vs 10/12; all others equal).

**Failures that remain undetected or unaddressed:**
- Nav2 goal aborts during LiDAR loss: the dominant mission failure (40/40 R1/R2/R4 goals across both arms; 3 R3 aborts).
- Faults the monitor cannot see:
  - frozen-but-fresh LiDAR (R7 was deferred from the matrix);
  - `/odom` corruption below the consistency thresholds;
  - IMU-only faults (IMU unused by Nav2).
- Relay death: a single point of failure in both arms.
- Obstacles appearing during blindness: not exercised.
- The 0.088 m R6 baseline approach shows that biased odometry can degrade path tracking with no detector in standard
  Nav2. P detects it only as DEGRADED after 0.52 s.

**Does the evidence support more algorithmic development?** Partly:
- The measured gains come from **fast staleness detection and a fail-closed command gate**, not from sophisticated
  reliability estimation.
- The largest remaining cost is **recovery policy** (a fixed 2.0 s hold) and **Nav2's own abort-on-LiDAR-loss**. Both
  are navigation-behaviour problems.

| Candidate (not implemented) | Expected value from this evidence |
|---|---|
| Adaptive sensor reliability estimation | Moderate. Could shorten the hold after brief clean gaps (R3/R5 time cost) and set graded envelopes instead of binary stop. Needs false-stop measurement under load first (the 0.096 /min bound is from about 39 healthy minutes) |
| Fault isolation | Low–moderate here. Detection is already per stream (LiDAR vs odom); value appears only with correlated/multi-sensor faults, which were not tested |
| Adaptive EKF covariance | Not supported by this evidence. No EKF is in the loop (AMCL plus wheel odometry), and the R6 bias case already degrades; would need a localization-error benchmark (map = world assumption is unvalidated) |
| Fault-tolerant navigation (hold the goal through short perception gaps instead of aborting) | **Highest.** It addresses the dominant failure (0/40 R1/R2/R4 goals completed in either arm), which the current layer cannot fix |

**Measured response vs harm prevention:** every benefit above is a *measured reduction in motion while a stream was
declared faulted*. No scenario placed an obstacle in the path during a fault, contact was 0/149 in both arms, and the
clearance proxy is geometric. **Harm prevention was not tested and is not claimed.**

## 6. Demonstration planning (selection only; nothing built)

Pairs share mission and replicate, and are chosen closest to both cell medians of exposure
(`demo_candidates.json`):

| Priority | Scenario | Runs | Why |
|---|---|---|---|
| 1 | R5 `/odom` loss | `R5_M1_B_r00` vs `R5_M1_P_r00` | Strongest contrast (0.450 vs 0.043 m), both SUCCEEDED; shows the cost too (stop, 2 s hold, ramp) |
| 2 | R3 intermittent LiDAR | `R3_M2_B_r00` vs `R3_M2_P_r00` | B dips but keeps driving through each gap; P stops three times; both SUCCEEDED; shows the +25 % time cost honestly |
| 3 | R1 LiDAR loss | `R1_M1_B_r03` vs `R1_M1_P_r03` | Both stop (CM vs supervisor) and both are aborted by Nav2: the "comparable protection" and shared-limitation story |
| 4 | K1 supervisor kill | `K1_M2_P_r00` | Fail-closed behaviour |
| ref | R0 clean | `R0_M2_B_r04` vs `R0_M2_P_r07` | Transparency in clean driving (closest to median completion) |

Recommended telemetry views:
- the Fig. 7 layout aligned on fault onset: GT speed, Nav2 demand, limiter output, final command, supervisor-state
  band, CM band, fault window;
- a top-down GT trajectory with the fault segment highlighted;
- the cumulative exposed distance counter.

Every view needs an on-screen caption: "simulation; exposure, not harm; no obstacle in path".

## 7. Limitations

- Single host, world, robot and two missions; simulation only; Gazebo/Nav2 thread timing is nondeterministic.
- `robot_radius` 0.30 is unaccepted; map frame = world frame (unvalidated).
- The Python relay hop is present in both arms.
- n is small for R1, R2, R4 and K1, so those report magnitudes only.
- The guest clock is uncalibrated (about 9 % slow); this task's own monotonic elapsed time also ran behind the host
  clock (16.2 min monotonic vs 18.1 min by `date` at one check).
- The false-stop rate under CPU or memory load is untested beyond the segment-1 conditions.
- Defects found and reported, not fixed:
  - pre-`/clock` `None` stamps, masking crash and misclassification (§1.1);
  - `cm_stop` precedence makes the registered `healthy_halts_per_min` count fault-window CM stops (§2.6);
  - frozen detection latency starts at the gate write, not the confirmed edge (§2.2);
  - the conflict guard misses `rar_benchmark` itself (orphan, §1.2).

## 8. Seal check

`evidence_sha256_before.txt` and `evidence_sha256_after.txt` (1060 files under `results/task12d/`) are identical.
