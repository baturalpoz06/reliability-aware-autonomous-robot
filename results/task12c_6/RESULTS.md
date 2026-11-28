# Task 12C.6: mission-termination fix, R3 and R6 pilot (4 authorized runs, M1, rep 0), final matrix recommendation

Fix: `benchmark_core.next_action` never ends a run while the goal is active (result or 120 s goal timeout). Early
results still wait for `schedule_end + 2 s`. Permanent cancel rule unchanged. 12C.4 evidence/cleanup unchanged. Tests:
78/78 benchmark tests (5 new). Freeze `FROZEN_SOURCE.json` (src `ef23c4373499e10d`, benchmark_core `c64fec07c4a8`;
installed module resolves to src). All 4 runs: evidence complete, cleanup ok (SIGINT), manifests OK, graph gate pass,
no foreign publishers, no leakage, 0 false stops, no contact.

| Run | Nav2 outcome | Fault (confirmed) | Exposure 3 s m | Response | Recovery | Min clr m |
| --- | --- | --- | --- | --- | --- | --- |
| R3 B | **SUCCEEDED 46.2 s** (continued after the schedule; result +34.7 s) | 3 × 1.00 s drops | 0.263 | 3 brief CM stops, no rest | – | 0.190 |
| R3 P | **ABORTED +1.05 s** (Nav2 controller TF extrapolation, same mechanism as R1) | 1.20 / 1.00 / 1.00 s (first pass edge confirmed one scan later) | 0.072 | STOP_REQUIRED 0.39 s; rest 0.59 s / 0.071 m | censored (no goal) | 0.235 |
| R6 B | SUCCEEDED 53.5 s | `/odom` yaw bias +0.10 for 6.01 s | 0.186 | none (not detected) | – | 0.196 |
| R6 P | SUCCEEDED 49.2 s | 5.97 s | 0.137 | DEGRADED 0.55 s; limited ≤ 0.061 m/s; NORMAL +8.6 s | NORMAL 2.6 s after clear | 0.163 |

Notes:
- **R3:** 1 s scan gaps sit at the about 1.0–1.1 s limit where AMCL/TF staleness makes the controller abort. P aborted
  and B did not; in 12C.5 neither aborted. With n = 1 this is a race, not attributable to enforcement.
- **R6 consumers** (from config): `controller_server` speed input, `bt_navigator`, and the monitor's consistency check.
  Not consumed by the smoother (`OPEN_LOOP`), the Collision Monitor, AMCL or the costmaps; TF unbiased. This is
  navigation-stream exposure without demonstrated navigation impact: GT translational speed was near zero in both arms
  during the window (route phase), and both succeeded.

## Statistical assessment of the 130-run proposal
- **Clean mission-time overhead (non-inferiority, upper 95 % CI ≤ 1.05):**
  - Observed successful M1 mission times span 30–54 s, and R0 B vs P differ by 20 % at n = 1. Task 8.3 `heldout` gave
    CV ≈ 12 %.
  - With 12 runs per arm (6 per mission), the CI half-width of the median ratio is about ±12 %, so the target cannot be
    met. About 70 per arm would be needed.
  - Recommendation: re-register P2 as an estimate with its CI (no non-inferiority claim), or add an M1 R0 extension.
    A wide CI does not demonstrate equivalence.
- **False-stop rate:** about 0.5 min of healthy exposure per P run, so about 35 min in total. 0 events would give a 95 %
  upper bound of about 0.09 /min (one per 11 min). That is a bound for this setup, not a demonstrated low rate.
- **Differentiators:** R5 (0.45 vs 0.04 m) and R3 (0.26–0.27 vs 0.07 m) have large effects, so 6 per arm per mission
  should give CIs that exclude zero, if the variance is as in the pilot.
- **Equivalent-result scenarios** (R1, R2, R4 stop in both arms): small n reports magnitudes (stop latency and distance
  differences) and must not be read as proven equivalence.
- **Abort rates** (R3) are binary and race-sensitive. Report proportions with Clopper–Pearson CIs.

## Recommended final matrix (not executed)
**Stage 0, M2 validation (4 runs):** R0 and R5 pairs on M2. M2 has not yet run under the benchmark harness.

**Stage 1, core** (both arms, M1 + M2, runs per arm per mission):

| Scenario | Runs | Subtotal |
| --- | --- | --- |
| R0 | 10 | 40 |
| R5 | 6 | 24 |
| R3 | 6 | 24 |
| R1 | 4 | 16 |
| R6 | 4 | 16 |
| R4 | 3 | 12 |
| R2 | 3 | 12 |
| K1 (P only) | 3 | 6 |
| **Total** |  | **150** |

**Stage 2, optional:**
- R0 M1 extension to 30 per arm (+40 runs), only if the overhead estimate needs ±7–8 % precision;
- R7 frozen-LiDAR negative control (2 per arm per mission, 8 runs).

D1 is excluded (diagnostic only).

**Budget:**
- Measured 31–74 s per run, mean about 50 s.
- Stage 0 about 4 min; Stage 1 about 2.2 h unattended; Stage 2 about 45 min.
- Verification and analysis about 15 min.
- Contingency +1 h (bounded teardown, replacements).

**Execution:** run seeded replicate blocks (each block holds every cell once) and checkpoint after each block. Halt on
any safety issue, missing evidence or harness defect. Halt the stage when invalid or incomplete runs exceed 10 %. Never
auto-retry; at most 2 replacements per cell (preregistered).
