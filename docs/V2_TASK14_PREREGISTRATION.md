# Task 14 Targeted Validation and Comparison — Preregistration

Frozen before the first Task 14 Gazebo session, together with the source, plan and analysis definitions
(`results/task14/live/FROZEN_SOURCE.json`). Earlier evidence is unchanged and not pooled:
- V1 campaign: Task 12D, 150 runs;
- Task 13: 12 validation and 48 benchmark runs.

Simulation only.

## 1. What changed since Task 13 (final source under test)

1. **Causal abort attribution** (`mission_manager.py`, `attribution='causal'`, the default).
   - The immediate rule is unchanged: supervisor unobservable, not NORMAL, or left NORMAL within 3 s.
   - New delayed rule: an abort is safety-related only if Nav2's `NavigateToPose` result reports a progress-type
     FollowPath error (104 `PATIENCE_EXCEEDED`, 105 `FAILED_TO_MAKE_PROGRESS`, 107 `CONTROLLER_TIMED_OUT`) **and** the
     same goal was held by the supervisor no more than 20 s before the abort.
   - The 20 s window is Nav2's `movement_time_allowance` (10 s) plus one recovery-behaviour `time_allowance` (10 s),
     both from the shipped configuration.
   - TF errors outside the immediate window, planner (2xx) and other controller codes, and holds that occurred in
     earlier goals never qualify. All readiness evidence is still required before any resubmission.
   - Attribution reasons, error codes and per-goal safety-interruption counts are published and logged.
2. **Sampled simulation time** (`mission_manager_node.py`, `clock_mode='sampled'`, the default, `use_sim_time:=false`).
   - Simulation time comes from the supervisor decisions' `monitor_stamp_s`: 20 Hz, and only from decisions accepted
     as fresh.
   - Backward and forward jump detection apply to these samples.
   - The sim deadline extrapolates at wall rate when samples stop (conservative at RTF ≤ 1), plus the wall backstop.
3. **Harness:** accepts a mission that ended before ACTIVE was observed if at least one attempt was made (a 10 Hz
   status race).
4. **Benchmark probes:**
   - scenario R8: `/odom` drop for 15 s with TF kept;
   - probe mission M3: goal inside pillar (0, 0), benchmark-only;
   - reference arm `v2legacy`: the Task 13 V2 manager (window attribution, `/clock` subscription).

**Unchanged:** supervisor, limiter, monitor and all safety thresholds; Nav2 params and BT; relays; V1 defaults.

**Correction of the Task 13 interpretation.** The R3_M2_F_r00 abort was a `compute_path_to_pose` action-acknowledgement
timeout at +18.89 s. The progress failure at +9.67 s had already been handled by the BT. It was therefore **not** a
progress-checker abort (`results/task13/benchmark/ERRATUM_TASK14.md`). The causal rule is motivated by the general
mechanism, a safety hold causing progress-type failures, not fitted to that run. Its Nav2 error code was never
recorded.

## 2. Plan: 20 runs (+ at most 4 reserve)

`results/task14/tools/make_plan.py` (seed 14, sha256 in the freeze); arm codes as in Task 13, plus L = `v2legacy`.

| Block | Runs | Purpose |
|---|---|---|
| A | R0 × {P, L, V} × {M1, M2} = 6, interleaved | matched clean overhead: CPU, RSS, RTF, completion |
| B | R3: V × 3, F × 1 | adaptive hold under intermittent faults; attribution and error codes of any abort |
| C | R8: V × 2, L × 1 | Nav2 progress failures during a ~17 s safety hold; codes and attribution |
| D | R0/M3: V × 1, G × 1 | unrelated planner failure: V must not retry; the retry control retries |
| E | R1, R2, R4, K1, R5: V × 1 each | final-source check of the Task 13 behaviours |

**Reserve** (≤ 4): only to re-attempt a run classified `infrastructure_failure` or `incomplete` (same spec,
rep + 10), never to replace a valid run. Maximum total: 24 sessions.

## 3. Outcomes and expectations

**Pass criteria (safety, per run):**
- 0 unsafe events: no V2 goal while the supervisor is not NORMAL; no GT motion above 0.05 m/s in confirmed stop
  windows after a 1 s allowance;
- 0 contacts;
- 0 false stops;
- the permanent fault (R4) is diagnosed `PERMANENT_FAULT` with one goal;
- K1: no resubmission;
- M3 (V): `FAILED NAV_ABORT_UNRELATED` with exactly 1 goal and reason `unrelated:code_2xx…`.

**Measured:**
- CPU per arm (A), reported as P vs L vs V differences with each run shown. n = 2 per arm: descriptive only;
  a matched-host, not causal, estimate.
- Nav2 error codes and attribution reasons of every abort (B, C).
- Mission outcomes and recovery latencies.

**Expectations (hypotheses, not results):**
1. V uses less CPU than L by roughly the offline-profiled amount (about 0.27–0.46 cores). The exact figure is not
   promised.
2. R8 produces progress failures that Nav2 may recover by itself, without aborting. If it aborts, the abort is
   expected while the supervisor is still not NORMAL (immediate rule).
3. A delayed (> 3 s after NORMAL) progress-type abort is **not** expected to be reproducible on demand. The required
   fault timing lies in an approximately 0.5 s band. The delayed rule is therefore validated deterministically and
   ROS-only, and live only if it occurs.

## 4. Statistics and limitations

- Unit = run; n = 1–3 per cell; descriptive.
- A non-significant difference is never treated as equivalence.
- CPU is measured over the mission window on the uncalibrated guest clock (about 9 % slow), on a host whose load
  varies, hence the interleaved matched arms.
