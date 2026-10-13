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

**Week 1 simulation baseline (tested in simulation).** ROS 2 Jazzy, Gazebo Harmonic and Nav2 are installed; **Nav2 has
not been launched**. `src/rar_sim_bringup` launches a headless TurtleBot3 waffle (LiDAR, IMU, wheel odometry) and
corrects two upstream model issues: an IMU that was not attached to the robot, and a 1 mm DiffDrive wheel-separation
mismatch (0.287 vs 0.288 m) that biased the true yaw rate by 0.35 % (pre-registered A/B, 4 + 4 launches, 14/14 checks:
[docs/WHEEL_SEPARATION_AB.md](docs/WHEEL_SEPARATION_AB.md)). Evidence so far: 12 clean startups (all passed the revised
checks; only 2 of 12 met the pre-registered 50 ms scan-stamp-lag bound, so that criterion is **not met**), motion checked
against Gazebo ground truth at four spawn yaws including angle wrapping and both rotation signs, bounded stop behaviour,
and a 60-test automated suite (`colcon test`; the final run passed, two earlier Task 5 runs had failures that are
documented). Known issues (zero odometry covariance, SDF/URDF height mismatches, unexplained arc-speed asymmetry,
an intermittent `gz sim` shutdown hang in one test context) are classified in
[docs/WEEK1_ACCEPTANCE.md](docs/WEEK1_ACCEPTANCE.md). A bounded manual-motion helper (`rar_move`) is a simulation
convenience, not a safety mechanism. See [docs/SIMULATION_BASELINE.md](docs/SIMULATION_BASELINE.md).

Not implemented yet: Nav2 navigation, sensor-health monitoring, fault injection, safety supervision and
benchmarking.

## Documentation

- [Project plan](docs/PROJECT_PLAN.md)
- [Simulation baseline](docs/SIMULATION_BASELINE.md)
- [Wheel-separation A/B (Task 5)](docs/WHEEL_SEPARATION_AB.md)
- [Week 1 acceptance review (Task 5)](docs/WEEK1_ACCEPTANCE.md)
- [Tooling inventory](docs/TOOLING_INVENTORY.md)
