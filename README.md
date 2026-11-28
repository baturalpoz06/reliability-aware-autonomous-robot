# Reliability-Aware Autonomous Robot

A simulated differential-drive robot (ROS 2 Jazzy, Nav2, Gazebo Harmonic) that monitors the reliability of its own
sensors, limits its velocity when they fail, stops when its own safety components fail, and restores its navigation
mission after recoverable faults. All results come from preregistered, controlled fault-injection experiments with
sealed per-run evidence. **Everything here is simulation; nothing is a real-world safety claim.**

**▶ Live interactive dashboard: <https://baturalpoz06.github.io/reliability-aware-autonomous-robot/>** — replay of
six recorded comparisons in the browser, no installation needed.

## Demonstration

![V1 and V2 during a temporary LiDAR loss (recorded simulation runs)](results/task14/video/preview/lidar_loss_v1_vs_v2.gif)

*Recorded runs replayed from evidence. Left: ground-truth paths (red = driven during a confirmed fault). Right:
requested, limited and actual velocity, with sensor, supervisor and mission-manager states.*

- **Video (2.5 min):** [`rar_demo.mp4`](results/task14/video/rar_demo.mp4)
- **Interactive replay dashboard:** [open online](https://baturalpoz06.github.io/reliability-aware-autonomous-robot/)
  (hosted, recorded replay only) or locally from [`dashboard/index.html`](results/task14/demo/dashboard/index.html),
  a self-contained page. It replays six recorded comparisons with synchronized trajectories, velocities and state
  timelines; the local version also has an optional live ROS mode ([details](docs/DEMONSTRATION.md)). The warehouse
  floor is a visual skin over the recorded sandbox geometry.

## The problem

A standard navigation stack consumes LiDAR, odometry and IMU data that it cannot verify. In simulation:
- when the odometry topic stops while TF continues, standard Nav2 keeps driving on stale data;
- a short LiDAR gap makes localization TF stale and Nav2 aborts the goal, so the mission is lost;
- a crashed safety component must not leave the robot moving on its last command.

The project asks how much fault-exposed motion a reliability layer removes, what it costs in clean operation, and
whether a mission can be resumed safely after the fault clears.

## Contributions

| | Contribution |
|---|---|
| **Sensor health monitoring** | Freshness, validity and clock-stall detection for LiDAR, odometry and IMU, plus a gyro versus wheel-odometry yaw-rate consistency check |
| **Reliability-aware supervision (V1)** | A deterministic supervisor (NORMAL / DEGRADED / STOP_REQUIRED / RECOVERY_PENDING) with hysteresis, and a velocity limiter inside the Nav2 command chain |
| **Fail-safe component loss** | The limiter outputs zero on a stale, missing or ambiguous decision stream; a Gazebo-side actuator watchdog zeroes the drive 0.25 s after the last command |
| **Fault-aware mission management (V2)** | A mission manager that keeps the target across Nav2 aborts, attributes each abort from Nav2 error codes, and resubmits only on fresh evidence |
| **Evidence-based adaptive recovery (V2)** | A shorter recovery hold after isolated sensor faults, used only with positive evidence that message rates are restored |
| **Reproducible evaluation** | Real-stream fault injection with matched onset, frozen source and plans, sealed per-run manifests and stratified bootstrap analysis |

**V1** is the reliability layer (monitor, supervisor, limiter). **V2** adds the mission manager and the adaptive hold
to V1, with the same command chain.

## Architecture

```mermaid
flowchart LR
    S["LiDAR / odometry / IMU"] --> N["Nav2: AMCL, planner, controller"]
    S --> H["Health and consistency monitor"]
    H --> SUP["Safety supervisor"]
    N --> SM["Velocity smoother"]
    SM --> L["Velocity limiter (V1)"]
    SUP -- "decision + envelope" --> L
    L --> CM["Collision Monitor"]
    CM --> W["Actuator watchdog (Gazebo)"]
    W --> D["Differential drive"]
    SUP -- "decision" --> MM["Mission manager (V2)"]
    MM -- "goals only" --> N
```

There is one velocity command owner per stage. The mission manager sends and cancels `NavigateToPose` goals only; it
never publishes a velocity command, so it cannot bypass the limiter, the Collision Monitor or the watchdog.

## Core decision rules

- **Health monitor:** a stream is STALE after 0.5 s (LiDAR), 0.15 s (odometry) or 0.05 s (IMU) without a valid
  message. A simulation clock that stops changing for 0.5 s of wall time is STALLED.
- **Consistency:** the residual `r = ω_gyro − ω_odom` is SUSPECT when `|r| > 0.05 rad/s` for 0.5 s and clears below
  0.03 rad/s. It flags a disagreement; it does not identify which sensor failed.
- **Supervisor:** escalation is immediate. De-escalation always passes RECOVERY_PENDING and requires 2.0 s of clean
  evidence, at least 20 new reports and 1.0 s of simulation time. Diagnostics older than 0.5 s, judged on DDS
  reception time converted across system-clock steps, mean STOP_REQUIRED.
- **Velocity limiter:** each command is scaled by a single factor `k ∈ [0, 1]`, so direction and curvature are kept.
  The output is zero on STOP, on a decision older than 0.25 s, or with a number of decision publishers other than
  one. After any relaxation, speed may grow by at most `a · min(Δt, 0.05 s)` per command, with
  a = 0.5 m/s² linear and 1.0 rad/s² angular.
- **Adaptive hold (V2):** `H = clamp(1.0 + 0.2·D, 1.0, 2.0)` s for a STOP episode of duration D. It applies only to
  isolated sensor-only episodes with restored message rates; otherwise the fixed 2.0 s applies.

## Fault-tolerant mission management (V2)

The mission (a target pose) is kept separate from individual Nav2 goals. After an abort:

1. **Attribution.** The abort is *safety-related* if the supervisor is not NORMAL, or left NORMAL at most 3 s before
   the abort. It is also safety-related if Nav2 reports a progress-type controller error (codes 104, 105, 107) at
   most 20 s after a safety hold *of the same goal*. Every other abort ends the mission as unrelated, so an earlier
   safety stop does not make an unrelated failure retryable.
2. **Readiness.** A new goal requires all of the following:
   - a fresh supervisor decision that has been NORMAL for 0.5 s;
   - a fresh limiter status;
   - fresh TF and an advanced AMCL stamp;
   - no active goal on the Nav2 server;
   - a 3 s cooldown since the last submission.
3. **Bounds.** At most 4 goals per mission. A mission deadline applies, and an interruption longer than 10 s ends as
   `PERMANENT_FAULT`. Operator cancel and emergency stop always take precedence.

## Experimental methodology

- **Faults:** recorded streams are relayed through a fault injector (LiDAR, odometry, odometry + TF, IMU yaw bias),
  with onset matched to the same point on the route and confirmed by the relay.
- **Arms:** standard Nav2, V1, V2, V2 with the fixed hold, and a *plain retry* control. The retry control resubmits
  after any abort with the same budget and cooldown, but without fault awareness.
- **Integrity:** every campaign runs on a frozen source fingerprint and a frozen plan. Every run carries its source
  identity and a SHA-256 manifest, and every analysis is regenerated from the per-run records.
- **Statistics:** medians, stratified bootstrap 95 % CIs, Clopper–Pearson intervals for proportions, and rate upper
  bounds for zero-event counts. Small-sample results are reported as descriptive.
- **Cohorts:**
  - **Reliability Benchmark:** 150 runs attempted, 149 included. One run was excluded by a scorer defect; its
    re-analysis is kept separately and labelled diagnostic.
  - **Fault-Tolerant Navigation Evaluation:** 12 validation runs and 48 benchmark runs.
  - **Final System Validation:** 20 targeted runs.

  Cohorts are never pooled. Comparisons across cohorts are labelled historical.

Details: [benchmark methodology](docs/BENCHMARK_METHODOLOGY.md).

## Results

### Reliability Benchmark: standard Nav2 versus V1 (contemporaneous, 149 runs)

Fault-exposed travel is the ground-truth distance driven in the first 3 s after the fault edge. It measures exposure,
not harm.

| Fault | Standard Nav2 → V1 (median m) | Difference [95 % CI] | Status |
|---|---|---|---|
| Odometry topic lost 3 s (TF kept) | 0.450 → 0.043 | −0.407 [−0.412, −0.405] (−90 %) | registered |
| Intermittent LiDAR loss (3 × 1 s) | 0.344 → 0.071 | −0.273 [−0.285, −0.269] (−79 %) | registered |
| Yaw-rate bias 6 s | 0.237 → 0.157 | −0.080 [−0.097, −0.064] (−34 %) | registered |
| LiDAR lost 3 s | 0.131 → 0.069 | −0.062 [−0.064, −0.060] (−47 %) | exploratory |
| LiDAR lost permanently | 0.129 → 0.070 | −0.059 [−0.064, −0.056] (−46 %) | exploratory |
| Odometry + TF lost 3 s | 0.040 → 0.040 | 0.000 [−0.003, 0.003] | exploratory |

**Costs:**
- Mission time rises by +7.8 s [2.5, 15.0] for the odometry loss and +10.1 s [7.5, 21.7] for the intermittent LiDAR
  loss.
- Clean mission-time ratio: 1.013 [0.990, 1.051]. This is not evidence of equivalence.
- Resources: +0.66 CPU cores [0.45, 0.93] and +246 MiB memory [233, 253].

**False stops:** 0 in 38.6 healthy minutes (upper 95 % bound 0.096 per minute). This is an observed count, not a zero
probability.

**Supervisor loss:** when the supervisor is killed, the limiter treats the decision stream as stale and outputs zero.
The median stop time was 0.44 s (n = 6).

![Fault-exposed travel per run](results/task12e/figures/fig1_fault_exposed_travel.png)

### Fault-Tolerant Navigation Evaluation: V2 versus plain retry (48 runs)

| Measure | V2 | Plain retry | Note |
|---|---|---|---|
| Missions completed after 3 s LiDAR or odometry + TF loss | 8/8 [63, 100 %] | 8/8 [63, 100 %] | no difference (Fisher p = 1.00) |
| Goals sent while the supervisor was not NORMAL | 0 | 22 | same budget, cooldown and deadline |
| Permanent LiDAR loss | `PERMANENT_FAULT` after 1 goal | retry budget exhausted after 4 goals | fault identified versus budget exhausted |
| Unsafe events / contacts | 0 / 0 | 0 / 0 | the V1 limiter held the robot in both arms |

- **Historical reference** (earlier cohort, different date and host load): V1 and standard Nav2 completed 0/14 of
  the same temporary-fault missions.
- **V2 does not improve mission success over plain retries.** It sends no goals during faults and diagnoses
  permanent faults.
- **Adaptive versus fixed hold** (n = 4 per arm), measured from clearance to NORMAL:
  - −0.454 s [−0.470, −0.424] after an odometry-topic loss;
  - −0.844 s [−0.870, −0.819] after the first window of intermittent LiDAR loss.

  The effect on whole-mission time is inconclusive: −4.3 s [−10.5, +1.3].
- **Exposure and stopping** stay at V1 level.
- **False stops (V2 arms):** 0 in 17.8 healthy minutes (upper bound 0.21 per minute).

![Goals sent per mission and during faults](results/task13/benchmark/figures/v2_fig2_attempts_fault_awareness.png)

### Final System Validation (20 runs)

- All 20 runs were valid, with 0 unsafe events, 0 contacts and 0 false stops.
- Every recorded Nav2 abort carried `TF_ERROR` and was attributed immediately. The delayed-attribution rule was not
  exercised live; it is covered by deterministic and ROS-level tests.
- Taking simulation time from supervisor decisions instead of `/clock` cut the mission manager's CPU use offline
  from 0.357 to 0.070 cores (identical synthetic load, n = 3).
- Live, the whole launch tree used 0.92 fewer cores than with the previous manager (n = 2 per arm, descriptive).

## Technology stack

| Area | Tools |
|---|---|
| Middleware and navigation | ROS 2 Jazzy, Nav2 (AMCL, MPPI controller, velocity smoother, Collision Monitor) |
| Simulation | Gazebo Harmonic, ros_gz, TurtleBot3 (waffle) sandbox world |
| Safety layer and mission manager | Python 3.12 (rclpy), pure-Python decision engines |
| Actuator watchdog | C++ Gazebo system plugin with GoogleTest |
| Analysis and demo | NumPy, SciPy, Matplotlib, OpenCV, a self-contained HTML dashboard |

## Installation and reproduction

Requirements: Ubuntu 24.04 with ROS 2 Jazzy (desktop) and Gazebo Harmonic.

```bash
rosdep install --from-paths src --ignore-src -y          # Nav2, ros_gz, TurtleBot3 simulation, ...
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash

# Tests without simulation (colcon test-result gives the verdict)
RAR_SKIP_SIM=1 colcon test --packages-select rar_gz_watchdog rar_sim_bringup; colcon test-result --verbose

# V2 on the enforced Nav2 stack (headless simulation)
ros2 launch rar_sim_bringup nav2_enforced.launch.py start_mission_manager:=true supervisor_recovery_policy:=adaptive

# One benchmark run with fault injection
ros2 run rar_sim_bringup rar_benchmark run --scenario R1 --mission M1 --arm v2 --rep 0 --out-root <new dir> --domain-id 150

# Regenerate the V2 statistics from the published per-run records (no ROS needed)
python3 results/task13/analysis/stats_v2.py results/task13/benchmark/runs.jsonl <new dir> --historical results/task12e/runs.jsonl
```

**What can be reproduced from this repository alone:**
- the statistics of all three cohorts, from the published per-run records;
- the dashboard and the video.

Per-run extraction also needs the raw time series, which are kept in a separate evidence archive that is not part of
this repository ([publication record](docs/PUBLICATION.md)). New simulation runs produce new evidence; they do not
reproduce the sealed runs bit for bit.

## Limitations

- **Scope:** simulation only, with one world, one robot model and two missions. The V2 studies have small samples
  (n = 1–4 per cell).
- **Harm avoidance was not tested:** no obstacle was placed in the path during faults.
- **Plain retries match V2 in mission success.** V2 adds fault awareness, not successes.
- **Thresholds** and adaptive-hold parameters are engineering choices, not fitted.
- **Mission deadline:** the mission manager samples simulation time from supervisor decisions. During a monitor
  outage that time stops advancing, and only the 220 s wall-clock backstop bounds the mission; the supervisor keeps
  the robot stopped.
- **Wall-time latencies** use an uncalibrated guest clock (about 9 % slow).
- **Shutdown:** an upstream Gazebo teardown hang remains in about 4–5 % of shutdowns.
- **Zero counts:** "0 false stops" and "0 unsafe events" are observed counts over finite exposure.

## Documentation

- **Sensing:** [sensor health monitoring](docs/SENSOR_HEALTH.md), [yaw-rate consistency](docs/SENSOR_CONSISTENCY.md),
  [clock-stall robustness](docs/CLOCK_ROBUSTNESS.md)
- **Safety layer:** [safety supervisor](docs/SAFETY_SUPERVISOR.md), [velocity enforcement](docs/VELOCITY_ENFORCEMENT.md),
  [actuator watchdog](docs/CMD_WATCHDOG.md), [shutdown behaviour](docs/SHUTDOWN_TASK9.md)
- **Fault-tolerant navigation:** [architecture and adaptive recovery](docs/V2_FAULT_TOLERANT_NAVIGATION.md)
- **Evaluation:**
  - [methodology](docs/BENCHMARK_METHODOLOGY.md);
  - preregistrations for the [Reliability Benchmark](docs/BENCHMARK_PREREGISTRATION.md), the
    [Fault-Tolerant Navigation Evaluation](docs/V2_BENCHMARK_PREREGISTRATION.md) and the
    [Final System Validation](docs/V2_TASK14_PREREGISTRATION.md);
  - results of the [Reliability Benchmark](results/task12e/RESULTS.md), the
    [Fault-Tolerant Navigation Evaluation](results/task13/benchmark/RESULTS.md) (with an
    [erratum](results/task13/benchmark/ERRATUM_TASK14.md)) and the [Final System Validation](results/task14/RESULTS.md)
- **Publication:** [demonstration](docs/DEMONSTRATION.md), [release readiness](docs/RELEASE_READINESS.md),
  [publication record](docs/PUBLICATION.md)
