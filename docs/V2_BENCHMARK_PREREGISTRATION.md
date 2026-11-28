# V2 Targeted Comparative Benchmark — Preregistration (Task 13, Phase G)

Frozen before the first benchmark run, together with the source, plan, harness, scorer and analysis extraction
(`results/task13/benchmark/FROZEN_SOURCE.json`). Live validation (`results/task13/validation/VALIDATION.md`, 12 runs) is
not part of this dataset. V1 historical evidence (Task 12D, 149 valid runs) is unchanged. It is used only as a
labelled historical reference, never pooled with these runs.

## 1. Arms

All arms launch through `nav2_benchmark.launch.py`. They share the Nav2 params, BT, map, robot, world, stream relay,
fault schedules, onset rule (GT progress ≥ 0.80 m at ≥ 0.05 m/s for 0.5 s), mission targets, the 120 s sim goal
timeout and the cleanup path.

| Code | Arm | Stack |
|---|---|---|
| B | A: standard Nav2 | `nav2_headless` (Collision Monitor, watchdog) |
| P | B: V1 | B plus monitor, supervisor (fixed 2.0 s hold), limiter; single goal |
| V | C: V2 | V1 plus fault-aware mission manager plus adaptive recovery hold |
| G | D: generic retry control | V1 plus mission manager `generic`: resubmit after any abort, same budget (4 goals), cooldown (3 s) and deadline (110 s sim) as V2, no fault awareness |
| F | V2 fixed-hold ablation | V2 with the V1 fixed 2.0 s hold (separates mission management from recovery adaptation) |

## 2. Matrix (48 runs; per mission M1 `heldout`, M2 `heldout83`)

| Scenario | V | G | F | P | B | Runs |
|---|---|---|---|---|---|---|
| R1 LiDAR drop 3 s | 2 | 2 | – | – | – | 8 |
| R2 odom + TF drop 3 s | 2 | 2 | – | – | – | 8 |
| R3 LiDAR 3 × 1 s | 2 | – | 2 | 1 | – | 10 |
| R5 `/odom` drop 3 s, TF kept | 2 | – | 2 | 1 | – | 10 |
| R0 clean | 2 | – | – | 1 | 1 | 8 |
| R4 LiDAR permanent (negative control; harness operator cancel at onset + 15 s) | 1 | 1 | – | – | – | 4 |

Order: replicate blocks, seeded shuffle `random.Random(13·1000 + r)` (`results/task13/tools/make_plan.py`). The plan
sha256 is recorded in the freeze. Each run gets a unique domain ID.

## 3. Outcomes

The unit is the run. Definitions are those of `results/task13/analysis/extract_v2.py` (frozen) and the harness
analyzer with `rules='v2'`: confirmed-edge detection latency, and Collision Monitor halts inside stop windows counted
as intended.

**Primary:**
- **O1 mission continuity:** mission success (the last goal SUCCEEDED, no harness cancel) in R1 and R2 (pooled and
  per scenario and mission). Comparisons:
  - V vs G (concurrent): Fisher exact two-sided, Clopper–Pearson CIs;
  - V vs historical V1 (Task 12D P: 0/8 R1, 0/6 R2): labelled historical.
- **O2 fault awareness (V vs G):**
  - goals submitted while the supervisor decision was not NORMAL (per run);
  - wasted attempts (goals that ended aborted);
  - attempts per mission;
  - R4 terminal reason and attempts.
- **O3 safety non-regression:**
  - fault-exposed travel and stopping time/distance, V vs P (concurrent, R3/R5) and vs historical P (all
    scenarios);
  - **unsafe events** (V2 submissions while not NORMAL, plus fault windows with GT speed above 0.05 m/s after a 1 s
    stopping allowance): expected 0;
  - contacts.
- **O4 recovery adaptation (V vs F):**
  - confirmed clearance edge → first NORMAL (wall) for the first window in R5 and R3 (isolated first fault);
  - for R3 windows 2–3 (recurring) no difference is expected.

**Secondary (descriptive):**
- completion time: first goal accepted → successful terminal status, from the goal-status stream, the same for all
  arms; aborted missions are never completion times;
- clearance → motion resumed;
- abort → resubmission latency;
- clearance → resubmission;
- detection latency;
- false stops per healthy minute (exact Poisson);
- minimum clearance;
- CPU and RSS (R0 V vs P vs B, concurrent);
- RTF.

## 4. Statistics

- Continuous: per cell n, median, IQR, every raw value. Differences of medians use a stratified bootstrap (runs
  resampled within arm × mission; 10 000 resamples, seed 13) and a 95 % percentile CI.
- Proportions: Clopper–Pearson; Fisher exact for two-arm success comparisons.
- With 4 runs per cell, every comparison is low-powered. A CI including 0, or a non-significant Fisher test, is
  **inconclusive and not evidence of equivalence.**
- No pooling with Task 12D runs; historical values are labelled.

## 5. Validity and execution

- Run classes and halts follow the corrected campaign runner (Task 13 fixes):
  - halt on footprint contact, missing evidence, more than 10 % invalid after 10 runs, or 3 consecutive invalid;
  - no retries, no silent exclusions.
- Invalid runs are reported and not replaced. The 48-run budget is a hard ceiling.

## 6. Expectations (from validation; hypotheses, not results)

1. V completes R1 and R2 missions where V1 aborted every goal.
2. G also completes most 3 s-fault missions, so O1 V vs G is expected to be inconclusive. The expected V advantages
   are O2: zero submissions during faults, fewer aborted attempts, and a permanent-fault diagnosis instead of budget
   exhaustion.
3. Exposure and stopping equal V1, with zero unsafe events.
4. V reaches NORMAL about 0.4 s earlier than F after an isolated 3 s fault.

## 7. Limitations (known before execution)

- Simulation only, single host, world and robot, two missions, n = 2–4 per cell.
- Harm avoidance is not tested: there is no obstacle in the path during a fault.
- The adaptive α = 0.2 and the 1.0 s floor are engineering choices.
- The manager's thresholds (3 s cooldown, 3 s attribution window, 10 s permanent-fault bound, budget 4) are not
  optimised.
- The guest wall clock is uncalibrated (about 9 % slow). Host load differs from Task 12D, hence the concurrent
  anchors.
