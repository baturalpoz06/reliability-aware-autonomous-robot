# Task 13 — V2 Targeted Comparative Benchmark: Results

48/48 planned runs, **48 valid**, 0 invalid, 0 contacts. Campaign on 27 Nov 2026, 14:12–15:09 local. Source
`2987dd5d…`, plan `db340968…`, frozen in `FROZEN_SOURCE.json` (sha256 in `freeze.sha256`). Preregistration:
`docs/V2_BENCHMARK_PREREGISTRATION.md`. Analysis: `results/task13/analysis/{extract_v2,stats_v2,figures_v2}.py`
(analysis-script hashes recorded at 1/48 runs, `ANALYSIS_SCRIPT_HASH.txt`). Generated tables:
`analysis/tables.md`, `analysis/summary.json`; per-run records: `runs.jsonl`; figures: `figures/`.

Arm codes:
- **B**: standard Nav2;
- **P**: V1;
- **V**: V2 (fault-aware mission manager plus adaptive hold);
- **G**: generic retry control (same budget, cooldown and deadline);
- **F**: V2 with the fixed 2.0 s hold.

"hist" = Task 12D values, labelled and not pooled. Notation: median [IQR] or k/n [Clopper–Pearson 95 %]. Differences
are stratified-bootstrap 95 % CIs (seed 13). n = 1–4 per cell. **Simulation only. Harm avoidance not tested.**

## Integrity

- Every manifest verifies.
- Every run carries the frozen source fingerprint, matches its plan spec, and used `analysis_rules='v2'`.
- The plan sha matches. Frozen source, harness, scorer, preregistration and extraction files are unchanged.
- **Disclosure:** `docs/V2_FAULT_TOLERANT_NAVIGATION.md`, listed in the freeze, was extended during the campaign
  with implementation, test and reproduction sections (documentation only; no protocol change).
- `stats_v2.py` and `figures_v2.py` were written while the campaign ran, without inspecting benchmark results.
  Only layout and the representative-run choice changed afterwards.
- Sealed V1 evidence (`results/task12d/`) is byte-identical to the Task 12E record.

## O1 Mission continuity (primary)

| Set | V | G | P hist | B hist | Fisher V vs G | Fisher V vs P hist |
|---|---|---|---|---|---|---|
| R1 LiDAR 3 s | **4/4** [40, 100 %] | 4/4 [40, 100 %] | 0/8 [0, 37 %] | 0/8 | 1.00 | 0.002 (historical) |
| R2 odom + TF 3 s | **4/4** [40, 100 %] | 4/4 [40, 100 %] | 0/6 [0, 46 %] | 0/6 | 1.00 | 0.005 (historical) |
| R1 + R2 | **8/8** [63, 100 %] | 8/8 [63, 100 %] | 0/14 [0, 23 %] | 0/14 | 1.00 | 3·10⁻⁶ (historical) |

- **V2 completed every R1/R2 mission that V1 and standard Nav2 lost** (historical comparison; same frozen fault
  schedules and onset rule, different date and host load).
- **The generic retry control did equally well (8/8).** V vs G is inconclusive at this n. For 3 s faults,
  "give Nav2 more attempts" is enough for continuity, and fault awareness is **not** shown to add successes.
- **R3 (intermittent):** V 4/4; F 3/4 (see the defect below); P 2/2.
- **R5:** all arms 100 %.
- **R0:** all arms 100 %.

## O2 Fault awareness, V vs G (primary)

| Scenario | Attempts per mission (G → V) | Aborted goals | Goals sent while supervisor not NORMAL | Terminal outcome |
|---|---|---|---|---|
| R1 | 3 → **2** (all runs) | 2 → **1** | 2 → **0** (8 vs 0 in total) | both SUCCEEDED |
| R2 | 3 → **2** | 2 → **1** | 2 → **0** (8 vs 0) | both SUCCEEDED |
| R4 permanent | 4 → **1** | 4 → **1** | 3 → **0** (6 vs 0) | G `RETRY_BUDGET_EXHAUSTED` at +7.4 s; V `PERMANENT_FAULT` at +11.0 / +11.4 s |

The differences are identical in every run, so the bootstrap CIs are degenerate. G's first resubmission came 0.01–0.08
s after the abort, during STOP, and was aborted at once. V's came 4.0–4.4 s after the abort, only after NORMAL
(settled 0.5 s), a fresh limiter, fresh TF and a resumed AMCL. **V never sent a goal during a fault and identified
the permanent fault as such.** G burned its whole budget and reported budget exhaustion. In both arms the limiter
kept the robot stopped throughout, so G's extra goals were not unsafe here. They are wasted actions whose effect in
a stack without V1 enforcement was not tested.

**Cost of waiting for evidence.** From the last confirmed clearance to the final goal, V took 2.38 s (R1) and
2.72 s (R2), against G's 1.25 s and 1.87 s: G's final goal was accepted before NORMAL. Motion resumed after
clearance at V 3.38 s vs G 3.08 s (R1) and V 3.56 s vs G 3.38 s (R2), because the unchanged supervisor and limiter
gate motion in both arms. Completion time, V vs G: R1 −1.9 s [−7.3, +5.3]; R2 −2.4 s [−9.3, +1.0]. Inconclusive.

## O3 Safety non-regression (primary)

| Scenario | Exposure m: V | P (concurrent) | P hist | Stop s: V | P hist | Detection s (confirmed edge): V | P hist |
|---|---|---|---|---|---|---|---|
| R1 | 0.072 [0.071, 0.076] | – | 0.069 | 0.568 | 0.549 | 0.374 | 0.347 |
| R2 | 0.040 [0.039, 0.043] | – | 0.040 | 0.365 | 0.351 | 0.187 | 0.185 |
| R3 | 0.078 [0.074, 0.083] | 0.071 | 0.071 | 0.571 | 0.569 | 0.363 | 0.341 |
| R5 | 0.038 [0.036, 0.041] | 0.038 | 0.043 | 0.341 | 0.375 | 0.153 | 0.174 |
| R4 | 0.072 | – | 0.070 | 0.557 | 0.545 | 0.363 | 0.355 |

**Unsafe events:** 0 in every arm. No V2 goal was sent while the supervisor was not NORMAL, and no run showed GT
motion above 0.05 m/s inside a confirmed stop window after a 1 s stopping allowance. **Contacts:** 0/48.
**False stops:** 0 in every arm; V2 arms 0 in 17.8 healthy min (upper 95 % 0.21 /min).

**Exposure and stopping stay at V1 level**, since the command chain is unchanged. Small shifts appear against the
historical P:
- R1: exposure +0.003 m [+0.001, +0.011], detection +0.027 s [+0.014, +0.038];
- R3: exposure +0.007 m vs concurrent P [+0.002, +0.014].

They are a few millimetres and centiseconds, and they lie within the host-load difference between dates (§Host). A
causal V2 effect is not established, and neither is equivalence.

## O4 Recovery adaptation, V (adaptive) vs F (fixed hold) (primary)

| Measure | F | V | V − F [95 % CI] |
|---|---|---|---|
| R5: clearance → NORMAL (wall s) | 2.652 | 2.197 | **−0.454 [−0.470, −0.424]** |
| R5: clearance → motion ≥ 0.05 m/s (sim s) | 3.380 | 2.981 | **−0.399 [−0.441, −0.342]** |
| R5: completion (sim s) | 49.0 | 44.7 | −4.3 [−10.5, +1.3] (inconclusive) |
| R3 first window: clearance → NORMAL | 2.307 | 1.463 | **−0.844 [−0.870, −0.819]** |
| R3 first window: clearance → motion | 3.404 | 2.281 | **−1.122 [−1.242, −0.361]** |
| R3 windows 2–3 (recurring) | 2.31 | 2.27 | no shortening (fallback as designed) |

Holds recorded by the supervisor in V runs:
- 1.57–1.60 s after isolated 3 s faults (R1, R2, R5): formula `1.0 + 0.2·D`, D ≈ 2.9 s;
- 1.18–1.22 s after R3's first 1 s window;
- 2.0 s for recurring windows and start-up.

**The adaptive hold measurably shortens recovery to NORMAL and to motion.** Its effect on whole-mission time is
not resolved at this n.

## Secondary

**Clean overhead (R0, concurrent):**

| | B | P | V |
|---|---|---|---|
| Completion (s) | 39.5 | 38.6 | 38.3 |
| CPU (cores) | 4.40 | 5.19 | 6.24 |
| RSS median (MiB) | 1382 | 1626 | 1725 |
| RTF | 1.000 | 0.996 | 0.996 |

- V vs P: CPU **+1.05 cores [+0.72, +1.18]**, RSS **+99 MiB [+96, +101]**.
- Every arm with the mission manager (V, F, G) used 6.1–6.3 cores against P 5.4, interleaved in time (not drift).
- A ROS-only microbenchmark (no Gazebo) attributes most of it to the manager's rclpy sim-time `/clock`
  subscription: 0.35 cores at the 333 Hz `/clock` rate the harness observed, 0.53 cores at 1 kHz, plus about
  0.1 core of TF.
- **This is a real, avoidable cost of the current Python implementation, not of the method** (fix: no full-rate
  sim-time processing in Python, or a C++ node). The remainder (about 0.3–0.5 core) is not attributed.

**Completion vs standard Nav2:**
- R0: V 38.3 s vs B 39.5 s concurrent (B_hist 37.5 s).
- R5: V 44.7 s vs B_hist 38.7 s (+6.0 s [+0.5, +7.5]).
- R3: V 51.9 s vs B_hist 40.1 s (+11.9 s).

Stopping for faults still costs mission time against a baseline that drives blind.

## Negative findings and defects

1. **Fault awareness did not improve the success rate over generic retries** for 3 s faults (8/8 vs 8/8). Its
   measured value is fewer wasted goals, no goals during faults, and correct permanent-fault diagnosis.
2. **False "unrelated" classification (R3_M2_F_r00, mission lost).** Repeated stops (three 1 s gaps, each followed
   by the fixed 2.0 s hold) triggered Nav2's progress checker at +9.7 s. Its BT recovery chain then aborted the goal
   at +18.9 s, 5.4 s after the last return to NORMAL and outside the 3 s attribution window. The manager therefore
   failed the mission. This is the safe direction, but a recoverable mission was lost. G would have retried.
   **Recommended fix (not implemented, needs new validation):** attribute an abort to safety when the goal's lifetime
   contained a safety stop and the abort follows a progress-checker failure, or use the abort error code. This needs
   new validation.
3. **CPU cost of the Python mission manager** (+1.05 cores in R0), mainly sim-time `/clock` processing.
4. **The evidence wait delays resubmission** by about 1.1 s compared with blind retrying. Motion resumes about
   0.2–0.3 s later than under G.

## Host conditions

Host load differed from Task 12D: the concurrent R0 P used 5.19 cores against 4.62 historical. That is why
concurrent B and P anchors were run. Historical V1 numbers are context only. All wall-time values use the
uncalibrated guest clock (about 9 % slow).

## Demonstration candidates

Each is the run closest to its cell median (M1), listed in `demo_candidates.json`:
- R0: `R0_M1_B_r00`, `R0_M1_P_r00`, `R0_M1_V_r00`;
- R1: `R1_M1_V_r00`, `R1_M1_G_r00` (with V1 historical `R1_M1_P_r03`);
- R2: `R2_M1_V_r00`, `R2_M1_G_r01`;
- R3: `R3_M1_V_r00`, `R3_M1_F_r01`, `R3_M1_P_r00`;
- R5: `R5_M1_V_r00`, `R5_M1_F_r00`, `R5_M1_P_r00`;
- R4: `R4_M1_V_r00`, `R4_M1_G_r00`.

The specification is in `docs/V2_DEMONSTRATION_SPEC.md`.
