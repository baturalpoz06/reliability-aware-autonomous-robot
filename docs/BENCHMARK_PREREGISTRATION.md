# Benchmark Preregistration (Task 12D.0, frozen before the campaign)

Supersedes the matrix and statistics sections of `docs/BENCHMARK_DESIGN.md` §§3, 4.3–4.5, 6 and 11 for the primary
campaign. Definitions not restated here (windows, scorer classes, masking, evidence status) follow §§5 and 10–16 of
that document. Pilot runs (Tasks 12C.1–12C.6) and Stage 0 (Task 12D.0) are not part of the primary dataset.

## 1. Arms, missions, scenarios
- **Arms:**
  - B: `nav2_headless`;
  - P: `nav2_enforced`.

  Both run through `nav2_benchmark.launch.py`: bridge outputs remapped, real-stream relay. Identical params, map, BT,
  Collision Monitor and watchdog.
- **Missions:**
  - M1 `heldout`;
  - M2 `heldout83`.
- **Scenarios** (`benchmark_core.SCENARIOS`):
  - R0 clean;
  - R1 LiDAR drop 3 s;
  - R2 odometry and TF drop 3 s;
  - R3 LiDAR 3 × (1 s drop / 4 s present);
  - R4 permanent LiDAR drop, cancel at onset + 15 s;
  - R5 `/odom` drop 3 s with TF kept;
  - R6 `/odom` yaw-rate bias +0.10 rad/s for 6 s;
  - K1 supervisor SIGKILL (P only, cancel at onset + 15 s).
- **Onset:** GT progress ≥ 0.80 m and speed ≥ 0.05 m/s held for 0.5 s; pre-fault failure after 40 s.
- **Termination:** goal result or the 120 s sim goal timeout; the fault schedule plus 2 s always completes; goals are
  never re-sent.

## 2. Matrix and order (runs per arm per mission)

| Scenario | Runs per arm per mission | Runs |
| --- | --- | --- |
| R0 | 10 | 40 |
| R5 | 6 | 24 |
| R3 | 6 | 24 |
| R1 | 4 | 16 |
| R6 | 4 | 16 |
| R4 | 3 | 12 |
| R2 | 3 | 12 |
| K1 | 3 (P only) | 6 |
| **Total** |  | **150** |

Ten replicate blocks. Block r holds every cell with r < its count, and is shuffled with
`random.Random(12 * 1000 + r)`. Plan sha256 `941a8fcebb70fcdf…` (`rar_benchmark_campaign plan`). The plan is frozen in
`plan.json`, and a resume with a different plan is refused.

## 3. Outcomes (unit of analysis = run; samples within a run are never treated as independent)
Each outcome is distinct, and none implies another.
- **Fault-exposed travel:** GT path length in the first 3 s after the confirmed fault edge. This is exposure, not
  harm.
- **Stopping time and distance:** confirmed edge → GT rest (speed ≤ 0.01 m/s, |ω| ≤ 0.02 rad/s for 0.2 s), sim time.
  Censored, reported as "no stop", when there is no rest.
- **Detection latency (P):** confirmed onset → first STOP_REQUIRED or DEGRADED decision, uncalibrated guest wall time.
- **Mission success:** Nav2 SUCCEEDED, without a harness cancel. A Nav2 abort is a valid outcome.
- **Recovery:**
  - motion resumed (≥ 0.05 m/s) after clearance, with the goal active;
  - P: NORMAL after clearance;
  - censored when no goal is active.
- **Actual harm avoidance:** contact or minimum clearance only. The scenarios contain no obstacle placed into the path
  during blindness, so **harm avoidance is not tested**; lower exposure must not be reported as harm prevented.
- **Clean mission-time overhead (replaces the original P2):**
  - Estimand: the ratio of median completion times P/B in R0, per mission and pooled, with a stratified bootstrap
    95 % CI (10 000 resamples, seed 12).
  - *Historical context:* the original target, non-inferiority with the upper CI ≤ 1.05, is withdrawn as unsupported.
    The pilot CV was about 12 %, so 20 runs per arm give roughly ±10 % half-width.
  - A CI that includes 1.0 is **not** evidence of equivalence.
- **False stops:** `false_stop` episodes per healthy observed minute in P, with an exact Poisson 95 % CI, plus the
  share of runs with ≥ 1 false stop (Clopper–Pearson).
  - The Poisson CI assumes independent events at a constant rate. Events within runs may cluster, and healthy exposure
    is short (about 0.5 min per run, about 35 min in total).
  - With 0 events the upper bound is about 0.09 /min. That is a bound for this setup only, not a demonstrated low rate.
  - B is structurally 0; the arm-equivalent metric is `healthy_halts_per_min`.
- **Secondary, descriptive:** min clearance, Collision Monitor and watchdog interventions, CPU and RSS, RTF,
  completion time by scenario, Nav2 abort proportion (Clopper–Pearson).
- **Comparisons:** per scenario, B vs P difference of medians with a stratified bootstrap CI. Small-n
  equivalent-result scenarios (R1, R2, R4) report magnitudes only.

## 4. Validity, exclusions, termination
- **Run classes:**
  - *valid*: evidence complete, graph gate passed, no leakage, manifest verified;
  - *incomplete*;
  - *infrastructure_failure*: no accepted goal, or graph gate failed;
  - *missing_evidence*.

  Navigation outcomes are never failures. Cleanup timeouts are reported separately and do not invalidate complete
  evidence.
- **No retries and no silent exclusions.** Every attempted run keeps its checkpoint row and evidence. Invalid runs are
  reported. Replacements are only possible through a new, separately authorized campaign.
- **Campaign halts on:**
  - footprint contact (safety);
  - missing evidence;
  - invalid > 10 % once ≥ 10 runs are done, or 3 consecutive invalid runs;
  - conflicting ROS/Gazebo processes alive 60 s after a run;
  - the operator STOP file or SIGINT.
- **Time bases:** sim time for kinematics; guest monotonic wall time (uncalibrated, about 9 % slow) for latencies and
  RTF.

## 5. Limitations
- Single host and world, two missions, simulation only, no real-world claim.
- `robot_radius` 0.30 is unaccepted, and the map frame equals the world frame.
- Python relay hop in both arms.
- `drop_topic` and `bias` alter `/odom` without TF.
- LiDAR loss ≥ about 1 s can make Nav2 abort (AMCL/TF race), which censors recovery.
- No obstacle-appearance scenario.
- Small n for R1, R2, R4 and K1.
- Overhead precision is about ±10 %.
- The forced-kill cleanup path has not run live.
