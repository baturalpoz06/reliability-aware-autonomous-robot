# Week 1 Engineering Acceptance Review (Task 5, 2026-10-13)

Scope: headless simulation baseline only. Nav2, fault injection, reliability monitoring and the safety supervisor are
**not implemented**. Nothing here is a real-world safety statement.
Evidence labels: **proposed**, **implemented**, **tested**, **experimentally demonstrated** (reproducible output exists).
Week 1 acceptance text (`docs/PROJECT_PLAN.md`): "The simulation launches consistently, the robot can be controlled, and its
sensor measurements are observable and valid."

> **Status note (added in Task 6, 2026-10-13).** This review is kept as written for Task 5. Since then: the project became a
> Git repository in Task 5.8 (initial commit `b7e5b41`, pushed to a private GitHub repository), so rows below that say
> "no Git" describe the state at review time; this does not retroactively establish earlier pre-registration dates.
> Nav2 was first launched in Task 6 (`docs/NAV2_BRINGUP.md`), and a delivery defect of `rar_move --stop` under Nav2 load was
> found and fixed there. The open items of §2 otherwise stand.
>
> **Task 6.1 (2026-10-16):** item 5's "no command watchdog exists" is superseded for the default model: an actuator-side
> watchdog in the Gazebo server now zeroes DiffDrive after 0.25 s of simulation time without a command, and
> `rar_move --stop` reports success only after wheel odometry shows the robot stationary (`docs/CMD_WATCHDOG.md`). The
> no-watchdog models still hold the last command. Items 3 (failed 50 ms LiDAR criterion), 7 (shutdown hang) and 8
> (post-hoc IMU stamp tolerance) are unchanged.
>
> **Task 6.2 (2026-10-17):** item 7's `gz sim` shutdown hang was captured with gdb. SIGINT interrupted the simulation
> thread inside `malloc`, and gz-common's signal handler then joined the render thread, which waits in `free()`. The
> project now stops Gazebo through its `/server_control` service. A second, rarer upstream gz teardown hang remains
> (`docs/STABILITY.md`). Items 3 and 8 are unchanged.

## 1. Installed versus launched and tested

| Component | Installed | Launched | Tested | Notes |
|---|---|---|---|---|
| ROS 2 Jazzy, `rmw_fastrtps_cpp` | yes | yes | yes | |
| Gazebo Harmonic server (`gz sim -s`, software rendering) | yes | yes | yes | no GUI, no GPU path |
| `ros_gz_bridge` (clock, scan, odom, imu, tf, joint_states, cmd_vel) | yes | yes | yes | |
| `robot_state_publisher` + URDF TF | yes | yes | yes | |
| DiffDrive, IMU, LiDAR (gpu_lidar sensor, software GL) | yes | yes | yes | depth-camera sensor exists in the SDF; not in the bridge config, never used |
| Gazebo GUI, RViz | partly | **no** | no | |
| rosbag2 (0.26.11) | yes | **no** | no | no recording was made or replayed |
| **Nav2 1.3.13** | yes | **no** | **no** | Nav2 is not operational: no map, no localization, no parameters, no launch |
| Sensor-health monitor, fault injection, supervisor | – | – | – | do not exist |

## 2. Remaining Week 1 issues: classification

Severity: High = can invalidate later results; Medium = affects later work, has a workaround; Low = cosmetic or contained.

| # | Issue | Evidence | Severity | Address before |
|---|---|---|---|---|
| 1 | **Odometry covariance is all zero** (36 + 36 entries, DiffDrive publishes none) | `baseline_dump` in Task 4 runs | Medium | **Monitoring/fusion** (needs a documented covariance, produced outside the plugin). Not needed to launch Nav2 with AMCL/controllers; if Nav2 is ever fed through an EKF, a covariance must be supplied. |
| 2 | **SDF/URDF sensor-height inconsistency**: IMU 78 mm (URDF TF) vs 0 mm (SDF); LiDAR 132 mm (URDF) vs 150 mm (SDF); SDF model origin 10 mm above ground | derived from SDF/URDF text and GT link poses (Task 4); not measured at runtime | Low | Documented limitation for Nav2 (2-D scan, planar motion, TF comes from the URDF). Decide which is authoritative before any lever-arm or 3-D reasoning (monitoring stage at the earliest). Not touched in Task 5 by instruction. |
| 3 | **LiDAR timing**: `scan_time` = `time_increment` = 0 (instantaneous snapshot); stamp lag 18–54 ms behind `/clock` at receipt | 12 startups | Medium | **Nav2**: confirm in the first Nav2 run that costmap/AMCL do not report TF extrapolation or message-filter drops. **Monitoring**: characterise the per-message lag distribution (only per-run maxima exist) before any staleness threshold is set. |
| 4 | **Arc/in-place speed asymmetry**: GT origin speed 0.0982 m/s (left arc) vs 0.1018 m/s (right arc) for a 0.1 m/s command; in-place origin motion differs by rotation sign (0.010 vs 0.023 m over 8 s) | Task 4 + Task 5 A/B. **Wheel separation ruled out**: unchanged to < 1e-5 m/s between 0.287 and 0.288 | Low–Medium | May remain a documented limitation for Nav2 (odometry reports exact commanded rates, so the asymmetry is invisible to it and appears as odom-vs-GT drift ≤ 0.014 m over the Task 4 suite). Investigate the cause (rotation-centre offset, caster friction, mass distribution) before the monitoring stage, where odometry-vs-other-source residuals will be interpreted. |
| 5 | **Manual-motion helper on abnormal termination**: SIGINT/SIGTERM/SIGHUP and exceptions send 5 zeros (tested); SIGKILL, power loss or a crash send nothing and DiffDrive holds the last command (the hold is the plugin's behaviour; "robot keeps moving after SIGKILL" was **not demonstrated** in a run). No command watchdog exists. | `test_manual_motion_ownership.py`, Task 4 helper checks | Low for the helper itself; **Medium system-wide** (hold-last-command with no watchdog applies equally to a crashed or stalled Nav2 chain or a fault injector) | **Nav2**: define command-topic ownership (Nav2's output chain vs `rar_move`; the helper's ownership check runs once at start, can miss an undiscovered publisher and is skipped by `--stop`). **Fault injection / supervision**: a command watchdog or mux decision is required. |
| 6 | **Reproducibility and archiving**: no Git repository (the pre-registration ordering of Task 4 and Task 5 therefore rests on file timestamps, `ab_start.txt` and the hashes in the run JSON, and cannot be independently verified); sensor-noise seeds not configured; Task 3/4 JSON lacks package versions (Task 4 code now records them); results spread over `results/task3`, `task4`, `task5`, `raw/`; `.gitignore` excludes `results/raw/` (Task 4 launch logs) | | Medium–High | **Nav2** for Git (clean baseline before more code lands; `.gitignore` excludes `results/raw/`, which holds the Task 3/4 raw series and launch logs, while `results/task5/raw` is not ignored: decide to track or archive them before the first commit); **monitoring/benchmarking** for noise seeds and a per-experiment manifest. Physics is deterministic (≲ 1e-7 across launches), noise is not. |
| 7 | **Intermittent `gz sim` shutdown hang**: `gz sim` apparently ignored SIGINT for 5 s and SIGTERM for 10 s and was SIGKILLed by `ros2 launch`; no process or world file was left behind | Seen only in the new rotation regression test, in full-suite runs 1 and 2 of 3. The error lines, read from the run-2 result JSON, were `process[gz-1] failed to terminate '5' seconds after receiving 'SIGINT', escalating to 'SIGTERM'`, the same for SIGTERM after 10 s, and `process has died … exit code -9`. **That JSON and the run-1 one were not preserved** (pytest temp directory, since rotated); the colcon logs keep only `assert (True and 3 == 0)`, and the test now prints the lines on failure. Not seen in run 3, nor in the other launches on record (8 A/B, 9 probe, the isolation runs and the other simulation tests inside the suites; no complete launch tally is archived). Isolation runs (new test alone ×2 and under `colcon test -k`; after the smoke test; after the process tests; after the baseline regression tests) did not reproduce it. The mechanism is inferred from those lines, not observed | Medium | Cause not found (a combination of predecessors or load is the open hypothesis). Before Nav2: keep the strict `log_errors == 0` assertion so it stays visible; if it recurs, capture `gz` state before the kill. |
| 8 | **Flaky pre-existing check `imu_stamp_lag`**: IMU stamp was exactly one 3 ms step *ahead* of `/clock` at receipt in 1 of 3 startups of suite run 2 (earlier: 0 of 12 + 3 + 3). The failing run's JSON was not preserved. The gate now allows one step (`criteria.TOL4['lag_min_step_s']`); **this is a post-hoc, exploratory change**, the strict check stays as an informational result, the relaxation rests on one observation and applies to all four streams, and the mechanism (separate bridge topics) is a hypothesis | Task 5 suite run 2 | Low | Monitoring: a staleness monitor must tolerate stamp-minus-clock of ±1 physics step (3 ms); an age below zero is not by itself a fault. |
| 9 | **Nav2 readiness unknowns**: never launched; RTF is pinned to 1.0 on an idle machine with unknown headroom; software rendering; `/scan` publishes RELIABLE (a sensor-data subscriber is compatible, untested); no `map` frame and no map of the sandbox world; odometry starts at the spawn pose, not the world pose (initial pose / map→odom must account for it); IMU yaw is spawn-relative, not absolute; DiffDrive limits (0.46 m/s, 1.9 rad/s, 1 m/s², 2 rad/s²) must be consistent with the Nav2 controller and smoother settings; scan rate 5 Hz with up to 54 ms stamp lag | | Medium | First Nav2 task must measure RTF and TF/QoS behaviour under Nav2 load and not assume them. |

Nav2 blockers: **none known that must be fixed first**; items 3, 5, 6 and 9 must be *verified or settled during* the first Nav2
task. Before the reliability-monitoring stage: 1, 3 (distribution), 4 (cause), 6 (seeds), 8. May remain documented limitations: 2, and
4 if the cause turns out to be benign.

## 3. LiDAR scan-lag criterion (kept as originally registered)

The pre-registered per-run bound was 0.05 s. It was **met in 2 of 12 runs** (0.048 s twice; the other ten were 0.051–0.054 s).
**The original criterion did not pass.** The later 0.1 s gate is **exploratory**: it was set after observing batch 1, has no
design derivation and is not a pre-registered success criterion. Task 5 did not change either value. (A third interpretation —
that the lag is simply the render-to-publish path — remains a hypothesis; the cause was not isolated.)

## 4. Week 1 acceptance matrix

**Overall verdict: Week 1 acceptance is met with documented limitations, not unconditionally.** The simulation launches, is controllable and its
IMU, odometry, LiDAR and TF streams are observable and structurally valid. Two criteria are failed and stay open: the pre-registered LiDAR
stamp-lag bound (row 10) and odometry covariance (row 20, needed only from the monitoring stage). Nav2 is installed but was never launched.

Pass / Fail / Not Tested / Pass with documented limitation.

| # | Criterion | Result | Evidence and limitation |
|---|---|---|---|
| 1 | Reproducible environment recorded | Pass with documented limitation | Versions in `SIMULATION_BASELINE.md`; no Git; noise seeds unset |
| 2 | Simulation launches consistently | Pass with documented limitation | 12/12 (Task 4) + 8/8 (A/B) + 9/9 (probe) clean startups; every launch in the Task 5 suites started. One startup in suite run 2 failed the strict IMU stamp-lag check (item 8). Shutdown: see row 12 |
| 3 | Robot controllable (bounded helper) | Pass | `rar_move`: forward, SIGINT stop, rejection, ownership; abnormal-termination limit in §2 item 5 |
| 4 | Positive **and negative** rotation correct | Pass | Task 5 A/B: ρ = 1.0000000 for ±0.5 rad/s in B; new regression test |
| 5 | Wheel-separation bias removed | Pass (experimentally demonstrated) | `docs/WHEEL_SEPARATION_AB.md`; 14/14 pre-registered checks |
| 6 | Translational motion matches command | Pass with documented limitation | Straight 0.1000 m/s; arcs ±0.0018 m/s asymmetric, cause unknown |
| 7 | IMU physical response | Pass | Fixed-model checks; original-model negative control still fails `test_5_imu_physical_response` and passes the other 7 smoke tests (`results/task5/negative_control_original_smoke.txt`) |
| 8 | Odometry stream valid | Pass with documented limitation | Rates/stamps valid; covariance zero; reports commanded rates, not independent |
| 9 | LiDAR stream valid (frame `base_scan`, 360 samples, ≥ 90 % finite, ranges in limits) | Pass | |
| 10 | LiDAR stamp lag ≤ 50 ms (pre-registered) | **Fail** | 2/12; 0.1 s gate exploratory |
| 11 | TF connectivity and frames | Pass with documented limitation | TF is URDF-derived; SDF/URDF heights disagree |
| 12 | Controlled shutdown, no leftover processes | Pass with documented limitation | No leftovers in any run; `log_errors` = 3 in the new regression test in 2 of 3 full-suite runs (error lines quoted in §2 item 7); not seen in other recorded launches; mechanism inferred, cause unknown |
| 13 | Simulation time consistent | Pass | RTF 0.99998–1.00002 over 10 s (idle machine) |
| 14 | Ground-truth motion consistency | Pass | 4 spawn yaws, wrapping, settle/rest drift |
| 15 | Automated tests | Pass with documented limitation | Final run (`results/task5/colcon_test_result_task5_run3.txt`): **60 tests, 0 failures** via `colcon test-result`, ~4 min. History, reported as it happened: run 1 = 1 failure (gz SIGINT hang in the new test), run 2 = 2 failures (same hang + the one-step IMU stamp-lag check), run 3 (after the exploratory lag-gate change) = 0 failures. A green run 3 does not show the hang is gone: it was intermittent. |
| 16 | Initial repository organisation | Pass with documented limitation | Layout, docs, `.gitignore` present; not a Git repository |
| 17 | Behaviour under load / GUI / GPU rendering | Not Tested | |
| 18 | rosbag2 recording | Not Tested | |
| 19 | Nav2 launched / operational | Not Tested | installed only |
| 20 | Odometry covariance provided | Fail (known) | Required before monitoring, not before Nav2 |
