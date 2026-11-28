# Task 12C.5: pilot completion (8 authorized runs, M1, replicate 0) and consolidated pilot evaluation

Harness: frozen Task 12C.4 (`FROZEN_SOURCE_USED.json` = `results/task12c_4/FROZEN_SOURCE.json`, src `6746a569…`,
installed harness `26c07f89cfcd`; freeze verified, 73 benchmark tests pass). All 8 new runs: `evidence_status`
complete, cleanup ok (SIGINT), manifests OK, graph gate passed, relay sole `/scan` and `/odom` publisher, no foreign
publishers, no leakage, 0 false stops, no contact, RTF 0.975–1.004, peak RSS 1.39–1.77 GB, MemAvailable ≥ 2.0 GB.
Single replicates: descriptive only, no superiority or harm-prevention claims.

## Consolidated pilot (mission M1)
Exposure = GT travel in the first 3 s after the confirmed fault edge. Stop = confirmed edge → GT rest.

| Scenario | Arm | Nav2 outcome | Fault applied (confirmed) | Exposure m | Stop s / m | Detection (P, wall) | CM stops | Recovery | Min clr m | Source |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| R0 clean | B | SUCCEEDED 47.8 s | – | – | – | – | 0 | – | 0.181 | 12C.1 |
| R0 clean | P | SUCCEEDED 39.8 s | – | – | – | – | 0 | – | 0.186 | 12C.1 |
| R1 LiDAR 3 s | B | ABORTED +1.17 s | 3.00 s | 0.131 | 0.97 / 0.131 | – | 1 | censored (no goal) | 0.235 | 12C.3 |
| R1 LiDAR 3 s | P | ABORTED +1.12 s | 2.99 s | 0.069 | 0.54 / 0.069 | 0.39 s | 1 | censored | 0.235 | 12C.5 |
| R2 odom+TF 3 s | B | ABORTED +1.88 s | 3.02 s (84 odom + 84 TF dropped) | 0.036 | 0.33 / 0.036 | – | 1 | censored | 0.235 | 12C.5 |
| R2 odom+TF 3 s | P | ABORTED +1.40 s | 2.99 s (83 + 83) | 0.036 | 0.35 / 0.036 | 0.20 s | 1 | censored | 0.235 | 12C.5 |
| R3 LiDAR 3 × 1 s | B | no abort; **harness-cancelled +13 s** | 3 × 0.99–1.00 s | **0.271** | no rest (3 brief CM stops) | – | 3 | n/a | **0.186** | 12C.5 |
| R3 LiDAR 3 × 1 s | P | no abort; **harness-cancelled +13 s** | 3 × 0.99–1.00 s | **0.068** | 0.54 / 0.068 | 0.37 s | 3 | motion 2.96 s after first clear | 0.235 | 12C.5 |
| R4 LiDAR permanent | B | ABORTED +1.15 s | 17.0 s (to run end) | 0.130 | 0.95 / 0.129 | – | 1 | held (no goal) | 0.235 | 12C.5 |
| R4 LiDAR permanent | P | ABORTED +1.14 s | 17.0 s | 0.070 | 0.58 / 0.070 | 0.39 s | 1 | held | 0.235 | 12C.5 |
| R5 `/odom` 3 s, TF kept | B | SUCCEEDED 30.2 s | 2.99 s | **0.447** | **no stop** | – | 0 | – | 0.179 | 12C.1 (replayed 12C.2) |
| R5 `/odom` 3 s, TF kept | P | SUCCEEDED 44.3 s | 3.02 s | **0.044** | 0.40 / 0.047 | 0.20 s | 0 | motion 3.59 s after clear | 0.179 | 12C.1 (replayed 12C.2) |
| K1 supervisor kill | P | cancelled at the 15 s rule | – | 0.052 | 0.43 / 0.052 | (fail-closed) | 0 | held to the end (no restart) | 0.235 | 12C.5 |

## Evaluation (pilot, n = 1 per cell)
- **Additional protection (observed in this pilot):**
  - **R5 (odometry message loss, TF intact):** B drove through it (0.447 m); P stopped within 0.05 m.
  - **R3 (intermittent 1 s LiDAR loss):** B was stopped only briefly by the Collision Monitor and drove 0.271 m in the
    first 3 s; P stopped (0.068 m).
  - Neither case showed harm in B.
- **Equivalent protection in the baseline:**
  - **R2 (odometry and TF loss):** both stopped within 0.036 m, and Nav2 aborted in both.
  - **R1 and R4 (LiDAR loss ≥ 3 s):** both stopped and Nav2 aborted in both. P stopped earlier (0.54–0.58 s vs
    0.95–0.97 s) and in about half the distance (0.07 vs 0.13 m); B's stop came from the Collision Monitor
    invalid-source rule.
- **Costs:**
  - R5 mission time 44.3 vs 30.2 s, but the R0 runs alone differ by 8 s, so no overhead estimate from n = 1.
  - Recovery after clearance needs about 3 s (R3, R5), against near-immediate continuation by B.
  - K1 holds a permanent stop (fail-closed, by design).
- **Recovery limitation:** for LiDAR loss ≥ 3 s and odometry/TF loss, Nav2 aborts in both arms, so recovery during
  the mission is not observable there.

## Defects
1. **New, material for surviving missions (R3; would also affect R1, R2 and R5 when the goal survives):**
   `benchmark_core.next_action` ends the run at `schedule_end + 2 s` even while the goal is still active, and the run
   end then cancels the goal (R3 status 5 at +13 s, both arms). The fault telemetry is valid; the mission outcome and
   completion time were not observed. Fix before any further runs: for non-permanent faults, keep the run going until
   the goal result (or the goal timeout), and end at max(result, schedule end) + 2 s.
2. Fixed and confirmed live: early abort no longer truncates faults (R1, R2, R4); confirmed relay edges (deviation
   ≤ 0.025 s); `startup_wait` classification; evidence persisted and sealed, cleanup bounded (no hangs in 8 runs, so
   the forced-kill path has not run live).

## Recommended full benchmark matrix (not executed; requires the defect-1 fix and authorization)
Both arms, M1 + M2:

| Scenario | Runs per arm per mission | Runs | Reason |
| --- | --- | --- | --- |
| R0 | 6 | 24 | navigation cost; variance is large |
| R5 | 6 | 24 | clearest differentiator |
| R3 | 5 | 20 | differentiator and recovery cost; needs the fix to observe mission outcome |
| R1 | 4 | 16 | equivalent-protection reference; stop latency and distance difference |
| R4 | 3 | 12 | permanent-fault hold |
| R2 | 3 | 12 | equivalent protection; low information |
| R6 `/odom` yaw bias | 4 | 16 | after a 2-run pilot (untested) |
| K1 (P only) | 3 | 6 | fail-closed robustness, separate category |

Total about 130 runs (about 2.5–3 h at the measured 31–49 s per run plus overhead). R7 (frozen LiDAR) is optional as a
negative control. D1 (isolated IMU) is diagnostic only, with at most 2 runs.
