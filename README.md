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

## Documentation

- [Project plan](docs/PROJECT_PLAN.md)
- [Simulation baseline](docs/SIMULATION_BASELINE.md)
- [Wheel-separation A/B (Task 5)](docs/WHEEL_SEPARATION_AB.md)
- [Week 1 acceptance review (Task 5)](docs/WEEK1_ACCEPTANCE.md)
- [First Nav2 bring-up (Task 6)](docs/NAV2_BRINGUP.md)
- [Actuator-side command watchdog (Task 6.1)](docs/CMD_WATCHDOG.md)
- [Nav2 lifecycle and simulation stability (Task 6.2)](docs/STABILITY.md)
- [Tooling inventory](docs/TOOLING_INVENTORY.md)
