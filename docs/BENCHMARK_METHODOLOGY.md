# Benchmark Methodology (V1 and V2 evaluations)

How the comparative results in this repository were produced. Detailed preregistrations:
- [`BENCHMARK_PREREGISTRATION.md`](BENCHMARK_PREREGISTRATION.md) (V1, Task 12D);
- [`V2_BENCHMARK_PREREGISTRATION.md`](V2_BENCHMARK_PREREGISTRATION.md) (V2, Task 13);
- [`V2_TASK14_PREREGISTRATION.md`](V2_TASK14_PREREGISTRATION.md) (final targeted validation, Task 14).

**Everything is simulation**: Gazebo Harmonic, TurtleBot3 sandbox world, ROS 2 Jazzy, Nav2.

## 1. Experimental unit and arms

One run is one fresh Gazebo + Nav2 session with one mission, under one arm and one fault scenario. Every arm uses the
same launch file (`nav2_benchmark.launch.py`), Nav2 parameters, behaviour tree, map, robot, world, stream relay and
onset rule:

| Code | Arm |
|---|---|
| B | standard Nav2 (Collision Monitor, actuator watchdog) |
| P | V1: B plus sensor-health monitor, safety supervisor and velocity limiter |
| V | V2: V1 plus fault-aware mission manager plus adaptive recovery hold |
| G | retry control: V1 plus a mission manager that resubmits after any abort (same budget, cooldown and deadline as V2) |
| F | V2 with the fixed V1 hold (ablation of recovery adaptation) |
| L | V2 with the Task 13 mission manager (reference for the Task 14 changes) |

## 2. Fault injection

The Gazebo bridge's `/scan`, `/odom` and `/tf` are remapped to `/rar_raw/*`. One relay republishes them and applies
gate-file faults, so **every consumer (AMCL, costmaps, controller, Collision Monitor, monitor) sees the same faulted
stream in every arm.**

Scenarios:

| ID | Fault |
|---|---|
| R0 | clean |
| R1 | LiDAR drop 3 s |
| R2 | odometry + TF drop 3 s |
| R3 | LiDAR 3 × (1 s drop / 4 s present) |
| R4 | permanent LiDAR loss (cancel at onset + 15 s) |
| R5 | `/odom` drop 3 s, TF kept |
| R6 | `/odom` yaw-rate bias |
| R8 | `/odom` drop 15 s, TF kept |
| K1 | supervisor SIGKILL |

**Fault onset** is matched by route position: ground-truth progress ≥ 0.80 m at ≥ 0.05 m/s for 0.5 s. Fault windows
come from the relay's own confirmed edges, not from the scheduled gate writes.

## 3. Outcomes (unit = run)

| Outcome | Definition |
|---|---|
| Fault-exposed travel | GT path length in the first 3 s after the confirmed fault edge. Exposure, **not harm** |
| Stopping time / distance | confirmed edge → GT rest (≤ 0.01 m/s and ≤ 0.02 rad/s for 0.2 s); censored as "no stop" |
| Detection latency | confirmed edge → first STOP_REQUIRED or DEGRADED decision (guest wall clock) |
| Recovery | confirmed clearance → NORMAL (wall); → motion ≥ 0.05 m/s (sim) |
| Mission success | final Nav2 goal SUCCEEDED, no harness cancel. Aborted missions are never completion times |
| Fault awareness (V2) | Nav2 goals per mission; goals sent while the supervisor was not NORMAL; terminal reason |
| False stops | enforcement stops outside every expected-response window, per healthy observed minute (exact Poisson CI) |
| Overhead | CPU and RSS of the launch process tree over the mission window; RTF |
| Unsafe events (V2) | V2 goal submissions while not NORMAL, or GT motion > 0.05 m/s inside a confirmed stop window after a 1 s allowance |

## 4. Statistics

- **Samples within a run are never treated as independent.** One value per run per metric.
- Continuous outcomes: medians with IQR and every raw value. Differences use a stratified bootstrap (resampled within
  arm × mission, 10 000 resamples, fixed seeds), with 95 % percentile CIs.
- Proportions: Clopper–Pearson. Two-arm success: Fisher exact. Rates: exact Poisson.
- **A CI that includes zero, or a non-significant test, is reported as inconclusive, never as equivalence.**
- V2 studies use 1–4 runs per cell, so they are low-powered by design. Historical V1 values are labelled and never
  pooled with new runs.

## 5. Integrity

- **Frozen before every campaign:** source fingerprint, plan sha256, preregistration, scorer and extraction script.
- **Each run** is sealed with a `MANIFEST.sha256`. Evidence is written before cleanup, and cleanup is bounded.
- **The campaign runner** checkpoints every run, never repeats an attempted run, and halts on contact, missing
  evidence, more than 10 % invalid runs, 3 consecutive invalid runs, or conflicting processes.
- **Earlier evidence directories** are never modified. Corrections are added as separate errata (for example
  `results/task13/benchmark/ERRATUM_TASK14.md`).

## 6. Known measurement limits

- The guest wall clock is uncalibrated (about 9 % slow against NTP). Latencies and RTF use it.
- **Host load:**
  - The host load varies between days and with other work on the machine.
  - Concurrent anchor arms are run where historical values would otherwise be compared across days.
  - Analyst activity that overlapped runs is logged (Task 14: `results/task14/live/host_activity_log.jsonl`).
- No obstacle is placed in the path during faults, so **harm avoidance is untested**.
- The clearance proxy is geometric.
