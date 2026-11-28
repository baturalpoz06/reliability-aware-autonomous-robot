# Reliability-Aware Autonomous Robot

A simulated differential-drive robot (ROS 2 Jazzy, Nav2, Gazebo Harmonic) that **monitors the reliability of its own
sensors, enforces safe velocities when they fail, fails safe when its own safety components die, and restores its
navigation mission after recoverable faults**. Every claim is backed by preregistered benchmark campaigns with
sealed evidence: 150 V1 runs (149 included), 60 Task 13 runs (12 validation, 48 benchmark) and 20 Task 14 runs. Compact
per-run records and all summaries are published; raw time series are archived separately
([publication record](docs/PUBLICATION.md)). **Everything here is simulation; nothing is a real-world safety claim.**

![V1 vs V2 during a temporary LiDAR loss (recorded runs)](results/task14/video/preview/lidar_loss_v1_vs_v2.gif)

*Recorded simulation runs. Left: ground-truth paths; right: requested / limited / actual velocity with sensor,
supervisor and mission-manager states. Demo video: [`results/task14/video/rar_demo.mp4`](results/task14/video/rar_demo.mp4).*

## Contributions

| | What | Where |
|---|---|---|
| 1 | **Sensor fault detection**: staleness, validity, clock stalls and yaw-rate consistency for LiDAR, odometry and IMU | [SENSOR_HEALTH](docs/SENSOR_HEALTH.md), [SENSOR_CONSISTENCY](docs/SENSOR_CONSISTENCY.md) |
| 2 | **Reliability-aware velocity enforcement (V1)**: supervisor states NORMAL / DEGRADED / STOP_REQUIRED / RECOVERY_PENDING, and a limiter in the command chain | [SAFETY_SUPERVISOR](docs/SAFETY_SUPERVISOR.md), [VELOCITY_ENFORCEMENT](docs/VELOCITY_ENFORCEMENT.md) |
| 3 | **Fail-safe component loss**: limiter zero on a stale or missing decision stream; actuator watchdog | [CMD_WATCHDOG](docs/CMD_WATCHDOG.md) |
| 4 | **Fault-aware mission restoration (V2)**: keeps the mission across Nav2 aborts and resubmits only on fresh NORMAL / limiter / TF / AMCL evidence; causal abort attribution from Nav2 error codes | [V2 architecture](docs/V2_FAULT_TOLERANT_NAVIGATION.md) |
| 5 | **Evidence-based adaptive recovery**: hold `H = clamp(1.0 + 0.2·D, 1.0, 2.0)` s, only for isolated sensor faults with restored message rates | [V2 architecture §4](docs/V2_FAULT_TOLERANT_NAVIGATION.md) |
| 6 | **Reproducible comparative evaluation**: real-stream fault injection, matched onset, frozen source and plans, sealed manifests, stratified bootstrap | [Methodology](docs/BENCHMARK_METHODOLOGY.md) |

## How it works (key mechanisms, final source)

- **Health monitor:** a stream is STALE when no valid message arrived for 0.5 s (LiDAR), 0.15 s (odometry) or 0.05 s
  (IMU); a simulation clock that stops changing for 0.5 s of wall time is STALLED.
- **Consistency:** residual `r = ω_gyro − ω_odom`; SUSPECT when `|r| > 0.05 rad/s` for 0.5 s, cleared below 0.03 rad/s
  (hysteresis). It flags disagreement and does not say which sensor is wrong.
- **Supervisor:** escalation is immediate; de-escalation always passes RECOVERY_PENDING and needs 2.0 s of clean
  evidence, at least 20 new reports and 1.0 s of simulation time. Stale diagnostics (> 0.5 s) mean STOP_REQUIRED.
  Reception times come from DDS reception stamps converted across CLOCK_REALTIME steps, never under-estimating age.
- **Limiter:** scales each command by one factor `k ∈ [0, 1]` (direction and curvature kept), zero on STOP, on a
  decision older than 0.25 s or with ≠ 1 decision publisher; after any relaxation the speed may grow by at most
  `a · min(Δt, 0.05 s)` per command (a = 0.5 m/s², 1.0 rad/s²).
- **Actuator watchdog** (Gazebo plugin): zero drive command 0.25 s (sim) after the last input.
- **Mission manager (V2):** sends `NavigateToPose` goals only. An abort is safety-related if the supervisor is not
  NORMAL or left NORMAL ≤ 3 s before it, or if Nav2 reports a progress code (104/105/107) ≤ 20 s after a safety hold
  *in the same goal*; any other abort fails the mission. A resubmission needs fresh, settled NORMAL, a fresh limiter,
  fresh TF, a resumed AMCL stamp and no active goal on the server, within a budget of 4 goals.
- **Adaptive hold:** `H = clamp(1.0 + 0.2·D, 1.0, 2.0)` s after an isolated sensor-only STOP episode of duration D,
  only with positive evidence of restored message rates; otherwise the fixed 2.0 s.

## Key results (simulation; full uncertainty in the linked reports)

| Question | Result | Evidence |
|---|---|---|
| Does V1 reduce travel while a stream is faulted? | `/odom` loss with TF kept: **0.450 → 0.043 m** (−90 %); intermittent LiDAR loss: 0.344 → 0.071 m (−79 %). Standard Nav2 already protects comparably against odometry + TF loss | [Task 12E](results/task12e/RESULTS.md), 149 valid runs |
| False stops (V1) | 0 in 38.6 healthy minutes (upper 95 % bound 0.096 /min, this setup only) | Task 12E |
| Clean overhead (V1) | mission-time ratio 1.013 [0.990, 1.051]: **not** evidence of equivalence | Task 12E |
| Does V2 keep missions alive? | temporary LiDAR / odom+TF faults: **V2 8/8** vs V1 0/14 and standard Nav2 0/14 (historical) | [Task 13](results/task13/benchmark/RESULTS.md) |
| Is that better than plain retries? | **No difference in success: retry control 8/8.** V2 sent **0 goals while the supervisor was not NORMAL vs 22** for retries, and reports `PERMANENT_FAULT` instead of exhausting its budget | Task 13 |
| Adaptive vs fixed recovery hold | clearance → NORMAL **−0.45 s** (R5) and **−0.84 s** (R3 first window), n = 4 per arm; whole-mission effect inconclusive | Task 13 |
| Final source (Task 14) | 20/20 targeted runs valid: 0 unsafe events, 0 contacts, 0 false stops (observed counts, not probabilities). Mission-manager node 0.36 → 0.07 cores offline (identical load, n = 3); launch-tree CPU vs the Task 13 manager −0.92 cores live (n = 2 per arm, descriptive) | [Task 14](results/task14/RESULTS.md) |

**Negative findings and limits:**
- simulation only; one world and robot; small samples in the V2 studies;
- harm avoidance is untested (no obstacle in the path during faults);
- plain retries match V2 in mission success;
- thresholds are engineering choices;
- an occupied-goal probe showed that Nav2 can report SUCCEEDED away from an occupied requested goal;
- the guest wall clock is uncalibrated (wall-time latencies may be about 9 % off);
- "0 false stops" and "0 unsafe events" are observed counts in finite exposure, not zero probabilities;
- the mission manager's simulation-time deadline is sampled from supervisor decisions; during a monitor outage it
  stops advancing and only the 220 s wall backstop bounds the mission (the supervisor holds the robot stopped);
- a fault diagnosis names a stream (e.g. LiDAR STALE) or a disagreement, not a definitively identified failed sensor.

Full lists: [Task 12E](results/task12e/RESULTS.md) §7, [Task 13](results/task13/benchmark/RESULTS.md), [Task 14](results/task14/RESULTS.md) §6.

## Architecture

```
sensors ─► relay (fault injection, benchmark only) ─► Nav2 (AMCL, planner, controller, BT)
   │                                                    │ /cmd_vel_smoothed
   └─► health monitor ─► safety supervisor ─► velocity limiter (V1) ─► Collision Monitor ─► bridge ─► actuator watchdog ─► drive
                               │ decisions
                               └─► mission manager (V2) ─► NavigateToPose goals only (never velocity)
```

## Demonstration

- **Replay dashboard:** [`results/task14/demo/dashboard/index.html`](results/task14/demo/dashboard/index.html). Open it
  in a browser. Six recorded comparisons, with live ROS mode through `results/task14/demo/live_bridge.py`. The
  warehouse floor is a visual skin over the recorded TurtleBot3 sandbox runs; comparisons that pair runs from
  different campaigns are labelled as historical pairings.
- **Video:** [`results/task14/video/rar_demo.mp4`](results/task14/video/rar_demo.mp4) (2.5 min).
- Instructions: [docs/DEMONSTRATION.md](docs/DEMONSTRATION.md).

## Reproduce

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
RAR_SKIP_SIM=1 colcon test --packages-select rar_gz_watchdog rar_sim_bringup; colcon test-result --verbose
ros2 launch rar_sim_bringup nav2_enforced.launch.py start_mission_manager:=true supervisor_recovery_policy:=adaptive
ros2 run rar_sim_bringup rar_benchmark run --scenario R1 --mission M1 --arm v2 --rep 0 --out-root <new dir> --domain-id 150
ros2 run rar_sim_bringup rar_benchmark_campaign start --campaign-dir <new dir> --plan-file results/task14/live/plan.json
python3 results/task14/demo/export_demo_data.py && python3 results/task14/demo/render_video.py
```

Analysis scripts per campaign: `results/task12e/analysis/run_all.sh`, `results/task13/analysis/`,
`results/task14/analysis/`. The statistics run from the published per-run records. Per-run extraction also needs
the raw time series, which are kept in a separate evidence archive that is not part of this repository
([publication record](docs/PUBLICATION.md) §3). Re-running a Gazebo campaign produces new runs; it does not reproduce
the sealed ones bit for bit.

---

# Development history

A six-week engineering project (October 12 – November 22, 2026), later extended with the V2 work (Tasks 13–14). It
builds on a separate, completed Sensor Fusion project, which is not part of this repository. The sections below are
the project's running status record.

## Intended Scope

- Differential-drive robot simulation with 2D LiDAR, IMU and wheel odometry
- Autonomous navigation with Nav2
- Sensor reliability monitoring
- Controlled fault injection
- Reliability-aware safety supervision
- Reproducible comparative benchmarking

## Planned Stack

Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic (ros_gz), Nav2, Python with pytest and ROS 2 testing tools.
Development runs in WSL2 Ubuntu.

## Current Status

**Week 1 simulation baseline (tested in simulation)** and **first Nav2 bring-up (Task 6, experimentally demonstrated in
simulation)**. `src/rar_sim_bringup` launches a headless TurtleBot3 waffle (LiDAR, IMU, wheel odometry) with two upstream model
fixes (IMU attachment; wheel separation 0.288 m, [docs/WHEEL_SEPARATION_AB.md](docs/WHEEL_SEPARATION_AB.md)) and, since Task 6,
Nav2 (AMCL from a known start pose on the maintained sandbox map, MPPI, velocity smoother, collision monitor) with a single `/cmd_vel` owner. In 3 of 3
measured runs the stationary checks passed, a stale 0.05 m/s command stopped the robot within 0.7 s, and one short goal SUCCEEDED,
with Nav2's 0.25 m goal tolerance stopping the robot about 0.22 m short of the goal point
([docs/NAV2_BRINGUP.md](docs/NAV2_BRINGUP.md)). **Task 6.1** added an actuator-side command watchdog, a Gazebo system plugin
in the simulator process between the ROS bridge and DiffDrive (0.25 s of simulation time). In 40 pre-registered watchdog-stop trials
(28 launches in total), SIGKILL of the command source, the bridge, the velocity smoother or the collision monitor led to a zero
command at the drive 0.25 s after the last input and a ground-truth stop within the pre-registered braking bounds. Three
Nav2 goals still SUCCEEDED with no spurious timeout. `rar_move --stop` now reports success only after wheel odometry
shows the robot stationary ([docs/CMD_WATCHDOG.md](docs/CMD_WATCHDOG.md)). This is simulation-only, not a real-world safety
mechanism: a live publisher that sends wrong commands is not detected; Nav2 bring-up failed intermittently (2 launches),
and the full test suite was green in only 1 of 3 Task 6.1 runs. **Task 6.2** traced those start-up and shutdown
failures to a Fast DDS reply-discovery race and to two upstream Nav2/Gazebo shutdown deadlocks, and added project-local
mitigations. On the final source, three consecutive full suites passed (107 tests each). Rare upstream shutdown hangs
remain at roughly 5 % per launch ([docs/STABILITY.md](docs/STABILITY.md)). Before
Task 6.1, DiffDrive held its last command after a velocity-smoother crash (the Task 6 evidence, kept); three Task 6 checks were amended after seeing data and their pre-registered versions fail;
Week 1 open items (zero odometry covariance, failed 50 ms LiDAR criterion, post-hoc IMU stamp tolerance, intermittent `gz sim`
shutdown hang) are classified in [docs/WEEK1_ACCEPTANCE.md](docs/WEEK1_ACCEPTANCE.md). The manual helper `rar_move` is a
simulation convenience, not a safety mechanism. See [docs/SIMULATION_BASELINE.md](docs/SIMULATION_BASELINE.md).

**Task 10A (implemented and tested in simulation):** a passive sensor-health monitor (`rar_sensor_health`) reports
UNKNOWN / HEALTHY / STALE / INVALID for LiDAR, IMU and odometry on `/diagnostics`, and a deterministic fault injector
writes only to isolated `/rar_fault/*` topics ([docs/SENSOR_HEALTH.md](docs/SENSOR_HEALTH.md)). It checks freshness and
structure, not accuracy, and nothing acts on it yet. **Task 10B** adds a passive yaw-rate consistency status
(gyro vs wheel odometry: CONSISTENT / SUSPECT / UNAVAILABLE) that flags sustained disagreement above about
0.05 rad/s, without telling which sensor is wrong ([docs/SENSOR_CONSISTENCY.md](docs/SENSOR_CONSISTENCY.md)).

**Task 10B.1 (experimentally demonstrated in simulation, one session each):** with the robot turning in place at 0.5 rad/s
(3.6 s of observed motion before onset), an injected IMU bias of +0.10 rad/s and an odometry offset of −0.10 rad/s were
flagged SUSPECT after 0.52 s and cleared after about 0.5 s, with no false SUSPECT (one 0.5 s UNAVAILABLE episode from a
per-sensor IMU flicker, cause unknown). A recorded Nav2 goal ended ABORTED in the fault session (cause unknown) and
SUCCEEDED in a separate, unmatched Nav2-only retry (12 of 13 gate checks; the real-time-factor check failed); four H.264 clips are in
`results/task10b_1/video/` ([docs/TASK10B_1_MOTION_VIDEO.md](docs/TASK10B_1_MOTION_VIDEO.md)).

**Task 10C (tested with fake clocks; experimentally demonstrated in one headless Gazebo session, n = 1):** the monitors detect a frozen simulation clock after 0.5 s of wall time
(measured 0.52 s in Gazebo) and publish a `sim_clock` status (ERROR while stalled); yaw-rate consistency turns
UNAVAILABLE, and recovery needs new sensor messages. Slow simulation is not a stall as long as the clock keeps changing
([docs/CLOCK_ROBUSTNESS.md](docs/CLOCK_ROBUSTNESS.md)). Still passive diagnostics, not an actuator safety mechanism.

**Task 11A (shadow mode; tested, and demonstrated in one headless Gazebo session):** a deterministic reliability-aware
supervisor (`rar_safety_supervisor`) turns the monitor diagnostics into NORMAL / DEGRADED / STOP_REQUIRED /
RECOVERY_PENDING with reason codes and a *proposed* speed envelope, on its own topic. It **commands nothing**: the command
chain is unchanged, and enforcement is only designed (Task 11B, [docs/SAFETY_SUPERVISOR.md](docs/SAFETY_SUPERVISOR.md)).

**Task 11B (opt-in, experimentally demonstrated in two Gazebo sessions):** `nav2_enforced.launch.py` inserts a velocity
limiter between the velocity smoother and the Collision Monitor (one node-targeted remap; default launches unchanged). It
scales commands by the supervisor's envelope (DEGRADED halved the measured turn rate), outputs zero on STOP, on a missing
or stale decision and during recovery after a STOP, and stopped the robot within 0.34–0.50 s; killing the supervisor or the
limiter also stopped it (limiter zero, or the actuator watchdog). Not the default and not a real-world guarantee
([docs/VELOCITY_ENFORCEMENT.md](docs/VELOCITY_ENFORCEMENT.md)).

At that point enforcement by default and benchmarking were not implemented. Enforcement is still opt-in; the
benchmark followed in Task 12.

**Task 12 (benchmark, simulation only):** real-stream fault injection with matched onset, a frozen-source campaign
runner with sealed per-run manifests, and a preregistered 150-run campaign (149 included; one run excluded by a scorer
defect and re-analysed separately as a labelled diagnostic) comparing standard Nav2 with V1
([methodology](docs/BENCHMARK_METHODOLOGY.md), [results](results/task12e/RESULTS.md)).

**Task 13 (V2, opt-in, simulation only):** a fault-aware mission manager keeps the mission target across Nav2 aborts and
resubmits only on fresh NORMAL / limiter / TF / AMCL evidence. An opt-in adaptive supervisor hold (1.0–2.0 s) shortens
recovery after isolated faults. In a preregistered 48-run benchmark, V2 completed 8/8 temporary LiDAR and odometry+TF
fault missions, where V1 and standard Nav2 completed 0/14 historically. Exposure stayed at V1 level, with 0 unsafe events
and 0 contacts. A generic retry control also completed 8/8, so fault awareness is shown to reduce wasted goals (22 → 0
sent during faults) and to diagnose permanent faults, not to add successes. Costs: about +1 CPU core (Python sim-time
processing) and one abort first reported as misclassified; the Task 14 erratum shows it was a planner acknowledgement timeout ([results](results/task13/benchmark/RESULTS.md),
[erratum](results/task13/benchmark/ERRATUM_TASK14.md)). **Task 14** added causal abort attribution from Nav2 error codes, sampled simulation time for the mission manager, a 20-run targeted validation, a replay dashboard and a demo video ([results](results/task14/RESULTS.md)).

## Research Status: Tasks 7–8.3 (checkpoint, not a Week 2 completion)

Tasks 7–8.3 extended Nav2 navigation and robustness experiments in simulation: ground-truth-validated scenarios, held-out
goals, an unmapped-obstacle scenario, collision-monitor and actuator-watchdog tests, and costmap footprint studies. Raw
evidence is kept under `results/`. This checkpoint is **simulation-only**; nothing here is a real-world safety guarantee.

Open results and limitations (stated as found):

- The experimental **0.30 m footprint (`robot_radius`) FAILED its preregistered acceptance criteria** (K3 and G4 failed; the
  decision is "not accepted", not "shown unsafe") and is escalated, not validated ([docs/NAV2_TASK8_3.md](docs/NAV2_TASK8_3.md)).
- In the unmapped-obstacle scenario, navigation was **aborted by the behavior tree after 21 recoveries**.
- The full test suites were not green on the final source (190 of 191 and 189 of 191 passed); all failures are Gazebo
  shutdown escalations. **Gazebo shutdown instability remains unresolved.**
- The **map/world alignment is unresolved**: the preregistered check failed, and the gates assume identity frames
  ([docs/NAV2_TASK8_2.md](docs/NAV2_TASK8_2.md)).
- **Waypoint missions and mission logging were not implemented** at this checkpoint. Mission-level metrics and
  mission event logs were added in Tasks 12–14; waypoint missions remain unimplemented.

## Build and Test

Run from the repository root (a colcon workspace; `build/`, `install/` and `log/` are gitignored). Everything below is
simulation only.

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install          # build
source install/setup.bash
colcon test --packages-select rar_gz_watchdog rar_sim_bringup --event-handlers console_direct+; colcon test-result --verbose
RAR_SKIP_SIM=1 colcon test --packages-select rar_gz_watchdog rar_sim_bringup   # unit tests only, no simulation
```

- The full suite starts bounded headless simulations and takes about 12 minutes (193 tests at the last full run).
  `colcon test` exits 0 even when tests fail; the verdict is `colcon test-result`, which exits non-zero on failure.
- Launch the simulated robot (Gazebo server, bridge, robot_state_publisher):
  `ros2 launch rar_sim_bringup sim_headless.launch.py` ([docs/SIMULATION_BASELINE.md](docs/SIMULATION_BASELINE.md)).
  Manual motion helper: `ros2 run rar_sim_bringup rar_move --linear 0.1 --duration 3` (`--stop` sends zero velocity).
- Launch Nav2 headless: `ros2 launch rar_sim_bringup nav2_headless.launch.py`; gated experiment:
  `ros2 run rar_sim_bringup rar_nav2_experiment --mode goal --run-id <id> --domain-id 160`
  ([docs/NAV2_BRINGUP.md](docs/NAV2_BRINGUP.md)). Scenarios, collision-monitor tests and trial series for Tasks 7–8.3 are
  described in [docs/NAV2_SCENARIOS.md](docs/NAV2_SCENARIOS.md) and the Task 8–8.3 documents listed below.
- Actuator-side watchdog experiments: `ros2 run rar_sim_bringup rar_watchdog_experiment run --mode <mode> --run-id <id>`
  ([docs/CMD_WATCHDOG.md](docs/CMD_WATCHDOG.md)). Shutdown behaviour of the simulation processes:
  [docs/STABILITY.md](docs/STABILITY.md).
- `results/` holds experiment evidence; earlier task directories are frozen and are never overwritten (the series
  scripts refuse to write into an existing output directory).

Verification status (2026-11-28, Task 15): `RAR_SKIP_SIM=1 colcon test` in a clean copy of `src/` (fresh build, no
reuse of `build/` or `install/`): 669 tests, 0 failures, 31 skipped (27 simulation tests by design, 4 tests that need the
local evidence under `results/` and pass in the full repository). The full simulation suite was not re-run in Task 15.

Earlier verification status of the commands above (as of 2026-10-29):

- **Re-executed while writing this section:** `RAR_SKIP_SIM=1 colcon test …` (193 tests collected, 0 failures, 27 skipped
  by design, `colcon test-result` exit 0); `--help` of `rar_move`, `rar_nav2_experiment`, `rar_watchdog_experiment` and
  `rar_baseline_experiments`; `ros2 launch … --show-args` for both launch files. No simulation was started for these.
- **Run in earlier tasks on this machine, not repeated now:** the full-suite command (three consecutive runs in the most
  recent engineering task), the two launch files, and `rar_nav2_experiment --mode scenario`.
- **Not re-run now:** `colcon build --symlink-install`, the `rar_nav2_experiment --mode goal … --domain-id 160` form,
  `rar_move`, and `rar_watchdog_experiment`; they are copied from earlier project notes.

## Documentation

- [Project plan](docs/PROJECT_PLAN.md)
- [Simulation baseline](docs/SIMULATION_BASELINE.md)
- [Wheel-separation A/B (Task 5)](docs/WHEEL_SEPARATION_AB.md)
- [Week 1 acceptance review (Task 5)](docs/WEEK1_ACCEPTANCE.md)
- [First Nav2 bring-up (Task 6)](docs/NAV2_BRINGUP.md)
- [Actuator-side command watchdog (Task 6.1)](docs/CMD_WATCHDOG.md)
- [Nav2 lifecycle and simulation stability (Task 6.2)](docs/STABILITY.md)
- [Nav2 scenarios with ground-truth validation (Task 7)](docs/NAV2_SCENARIOS.md)
- Nav2 recovery, footprint and collision-monitor studies: [Task 8](docs/NAV2_TASK8.md), [8.1](docs/NAV2_TASK8_1.md),
  [8.2](docs/NAV2_TASK8_2.md), [8.3](docs/NAV2_TASK8_3.md)
- [Sensor reliability monitoring MVP (Task 10A)](docs/SENSOR_HEALTH.md)
- [Yaw-rate consistency monitoring (Task 10B)](docs/SENSOR_CONSISTENCY.md)
- [Fault onset during motion and recorded Nav2 goal (Task 10B.1)](docs/TASK10B_1_MOTION_VIDEO.md)
- [Clock-stall robustness of the sensor diagnostics (Task 10C)](docs/CLOCK_ROBUSTNESS.md)
- [Reliability-aware safety supervisor, shadow mode (Task 11A)](docs/SAFETY_SUPERVISOR.md)
- [Reliability-aware velocity enforcement, opt-in (Task 11B)](docs/VELOCITY_ENFORCEMENT.md)
- [Fault-tolerant V2 navigation: mission manager and adaptive recovery (Task 13)](docs/V2_FAULT_TOLERANT_NAVIGATION.md),
  [benchmark preregistration](docs/V2_BENCHMARK_PREREGISTRATION.md), [results](results/task13/benchmark/RESULTS.md),
  [demonstration specification](docs/V2_DEMONSTRATION_SPEC.md)
- [Task 14 preregistration](docs/V2_TASK14_PREREGISTRATION.md), [benchmark methodology](docs/BENCHMARK_METHODOLOGY.md),
  [demonstration](docs/DEMONSTRATION.md)
- [Release readiness and publication manifest (Task 15)](docs/RELEASE_READINESS.md),
  [publication record](docs/PUBLICATION.md)
- [Tooling inventory](docs/TOOLING_INVENTORY.md)
