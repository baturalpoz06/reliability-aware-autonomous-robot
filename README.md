# Reliability-Aware Autonomous Robot

A six-week engineering project (October 12 – November 22, 2026) building a simulated differential-drive
mobile robot that navigates autonomously, monitors the reliability of its own sensors, tolerates
injected faults, and is evaluated with reproducible comparative benchmarks.

It builds on a separate, completed Sensor Fusion project, which is not part of this repository.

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

Not implemented yet: sensor-health monitoring, fault injection, safety supervision and
benchmarking.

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
- **Waypoint missions and mission logging are not yet implemented**; no mission-level metrics exist.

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

Verification status of the commands above (as of 2026-10-29):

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
- [Tooling inventory](docs/TOOLING_INVENTORY.md)
