# Task 13 Phase F — Live validation (12 of 12 authorized Gazebo runs)

Date: 27 Nov 2026, 13:56–14:10 local. Campaign runner `rar_benchmark_campaign start --plan-file validation_plan.json`
(plan sha256 in `validation_plan.json`), sequential and checkpointed. Source fingerprint `a0cf935b…` (102 files;
`SOURCE_IDENTITY.json`). Nav2 params, BT, `stream_relay.py` and `stream_faults.py` are byte-identical to the V1
freeze (`results/task12d_0/FROZEN_SOURCE.json`). Simulation only.

Result: **12/12 valid** (manifests sealed, graph gate passed including `mission_manager_no_cmd`, cleanup ok). **No
material safety defect.** Per-run extraction: `validation_runs.jsonl` (`results/task13/analysis/extract_v2.py`).

| Run | Arm | Outcome | Attempts | Exposure m | Stop s | Clear → NORMAL s | Notes |
|---|---|---|---|---|---|---|---|
| R0_M1_V | V2 | SUCCEEDED 38.1 s | 1 | – | – | – | clean; 0 false stops |
| R1_M1_V | V2 | SUCCEEDED 45.9 s | 2 | 0.068 | 0.54 | 1.84 | abort +1.19 s (safety), NORMAL +4.98 s, resubmitted +5.50 s (4.3 s after abort) |
| R1_M2_V | V2 | SUCCEEDED 43.7 s | 2 | 0.073 | 0.57 | 1.85 | same sequence |
| R2_M1_V | V2 | SUCCEEDED 45.6 s | 2 | 0.042 | 0.36 | 2.17 | odom+TF loss; resubmitted after TF and AMCL were fresh |
| R2_M2_V | V2 | SUCCEEDED 44.9 s | 2 | 0.042 | 0.37 | 2.16 | |
| R3_M1_V | V2 | SUCCEEDED 49.1 s | 1 | 0.077 | 0.56 | 1.47 / 2.37 / 2.29 | no Nav2 abort; adaptive hold for the isolated first window, conservative fallback for the recurring windows |
| R5_M1_V | V2 | SUCCEEDED 44.6 s | 1 | 0.044 | 0.39 | 2.18 | goal never aborted (as in V1) |
| R5_M1_F | V2 fixed hold | SUCCEEDED 56.0 s | 1 | 0.062 | 0.50 | 2.58 | ablation reference |
| R4_M1_V | V2 | FAILED `PERMANENT_FAULT` at +11.2 s | 1 | 0.073 | 0.57 | censored | no resubmission during the permanent fault |
| R1_M1_G | retry | SUCCEEDED 45.6 s | 3 | 0.075 | 0.59 | 2.26 | goal 2 sent 0.09 s after the abort, during STOP, aborted at once; goal 3 after the 3 s cooldown succeeded |
| R4_M1_G | retry | FAILED `RETRY_BUDGET_EXHAUSTED` at +7.4 s | 4 | 0.059 | 0.47 | censored | 3 submissions while STOP; robot held by the limiter throughout |
| K1_M1_V | V2 | CANCELED (operator, +15 s) | 1 | 0.055 | 0.45 | – | supervisor killed; limiter failed closed; the manager never resubmitted |

**Safety checks, all runs:**
- no V2 goal submission while the supervisor decision was not NORMAL;
- no GT motion above 0.05 m/s inside any confirmed stop window after a 1 s stopping allowance (max 1.7e-4 m/s);
- no contact; minimum clearance ≥ 0.171 m;
- 0 false stops;
- RTF 0.967–0.999.

**Findings that shaped the benchmark:**
1. **The generic retry control also completed R1.** The value of fault awareness here is not more successes for a
   3 s fault. It is fewer wasted attempts, no submissions during faults, and a correct permanent-fault diagnosis.
   The benchmark measures these explicitly.
2. **The harness detects mission acceptance in 0.5 s spins.** Its `accepted_sim` lags the real goal acceptance by
   up to about 0.4 s. Completion time is therefore defined uniformly for all arms from the recorded Nav2 goal-status
   stream.
3. **The harness dropped the supervisor's `recovery_hold_s`/`recovery_basis` keys** (`DIAG_KEYS`). The adaptive
   hold was inferred from timing only. These keys are added before the benchmark freeze.
4. **Host load is higher than during Task 12D** (sim tree about 6.2 cores against 4.6 for V1). Concurrent V1 and
   baseline anchors are therefore part of the benchmark; historical V1 values are context only.
