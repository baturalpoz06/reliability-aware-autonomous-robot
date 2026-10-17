# Future Tooling Inventory

Snapshot taken 2026-10-12 in WSL2 Ubuntu 24.04.1, Python 3.12.3, git 2.43.0; installed state updated after the
Week 1 ROS 2 installation (dpkg versions, 2026-10-12). Nothing below is installed unless the "Installed" column says so. Phases are proposed and subject to the project roadmap.

| Tool | Purpose | Phase | Required? | Installed | Compatibility notes |
|------|---------|-------|-----------|-----------|---------------------|
| Git (WSL) | Version control | Now | Required | Yes (2.43.0); repository since Task 5.8, identity set repo-locally only, private GitHub remote via `gh` 2.45.0 (HTTPS) | None |
| python3 | Scripting, tests | Now | Required | Yes (3.12.3) | Matches Jazzy's Python 3.12 |
| python3-venv / ensurepip | Virtual environments for analysis tooling | Week 1 | Required | Yes (`python3-venv` 3.12.3, `python3.12-venv` 3.12.3-1ubuntu0.17) | Mixing venvs with ROS needs care |
| ROS 2 Jazzy | Robotics middleware | Week 1 | Required | Yes (`ros-jazzy-desktop` 0.11.0) | Official target for Ubuntu 24.04 |
| Gazebo Harmonic | Physics simulation | Week 1 | Required | Yes (`gz-sim-vendor` 0.0.13, gz sim 8.15.0) | Headless server tested; `glxinfo` shows llvmpipe (software), GPU path unverified |
| ros_gz | ROS–Gazebo bridge | Week 1 | Required | Yes (1.0.24) | Bridge tested for clock, scan, odom, imu, tf, joint_states, cmd_vel; since Task 6.1 its gz `/cmd_vel` feeds the actuator-side watchdog, not DiffDrive (docs/CMD_WATCHDOG.md) |
| Nav2 | Autonomous navigation | Week 1–2 | Required | Yes (1.3.13) | Launched headless in Task 6 (AMCL, MPPI, smoother, collision monitor); see docs/NAV2_BRINGUP.md |
| Nav2 minimal TurtleBot sim / TurtleBot3 | Baseline robot | Week 1 | Required (one of) | Yes (`nav2_minimal_tb3_sim` 1.0.1; tb4 sim also installed) | Works headless on Harmonic; upstream IMU is detached, fixed by a project-local model override (docs/SIMULATION_BASELINE.md) |
| colcon | Workspace build | Week 1 | Required | Yes (colcon-core 0.21.3) | `python3-colcon-common-extensions` 0.3.0 |
| rosdep | Dependency resolution | Week 1 | Required | Yes (0.27.0; initialized and updated) | None |
| pytest, launch_testing | Unit and integration tests | Week 1 | Required | Yes (pytest 7.4.4, launch_testing 3.4.12) | Smoke tests use pytest via `colcon test` |
| tf2_tools, tf2_ros | TF inspection | Week 1 | Required | Yes (0.36.23) | Ships with ROS |
| rosbag2 | Recording experiments | Week 2+ | Required for benchmarking | Yes (0.26.11) | Storage backend (mcap vs sqlite3) to be chosen |
| ruff | Lint and format | Week 1 | Recommended | No | Install in a venv |
| pytest-cov / coverage | Coverage | Week 2+ | Optional | No | None |
| numpy, scipy, pandas, matplotlib | Analysis and plotting | Week 3+ | Required for analysis | No | Prefer apt or venv; avoid conflicts with ROS python packages |
| GitHub Actions CI | Automated lint and tests | Week 2+ | Optional | n/a | Full simulation in CI may be impractical; unit tests only is realistic |
| gh CLI | GitHub operations | When needed | Optional | Yes (2.45.0, Ubuntu package, installed by the user in Task 5.7) | Authenticated as the user's account over HTTPS; token stored by gh, never in the repository |
| VS Code: Remote – WSL | Editing in WSL | Now | Required | Server present (`~/.vscode-server`) | None |
| VS Code: Python (ms-python) | Python support | Week 1 | Recommended | **Not in WSL** | Install in WSL window |
| VS Code: Pylance | Type checking | Week 1 | Recommended | **Not in WSL** | Bundled dependency of Python extension |
| VS Code: ROS extension (ms-iot) | ROS tooling | Optional | Optional | No | Evaluate later; not required |
| cmake, jq, tree, htop, unzip | Utilities | As needed | Optional | cmake 3.28.3 only (with g++ 13.3, used since Task 6.1 to build the `rar_gz_watchdog` Gazebo system plugin against the installed gz-sim8 vendor headers; nothing was installed for it) | Install only for a concrete need |

Deliberately excluded: Docker and unnecessary global plugins.
