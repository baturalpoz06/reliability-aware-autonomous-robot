# First Nav2 Bring-up (Week 2 / Task 6)

Status (2026-10-13), headless simulation only:
- **Experimentally demonstrated** (3 measured launches, `results/task6/nav2_goal_0{1,2,3}.json`): Nav2 stationary checks,
  command-freshness stop, and one short NavigateToPose goal that SUCCEEDED in all 3 runs. All gate checks passed in 2 of 3
  runs; run 1 fails gate G4 (stale metric, see §6). The 3 runs are near-identical (deterministic physics), not independent
  samples.
- **Experimentally demonstrated** (5 launches, `nav2_crash_0{1..5}.json`): if `velocity_smoother` crashes, the robot
  keeps executing the last command, even after Nav2's lifecycle manager shuts the stack down.
- **Not implemented**: reliability monitoring, fault injection, benchmarking, the Week 4 supervisor.
- This is a simulation navigation baseline, not a safety mechanism.

> **Task 6.1 update (2026-10-16).** This document records Task 6 as measured. Since Task 6.1 the default model contains an
> actuator-side command watchdog (inside `gz sim`, between the bridge and DiffDrive; 0.25 s of simulation time), so the
> hold-last-command behaviour in §4 and §7 applies only to the no-watchdog models. The Task 6 crash runs used the
> no-watchdog model and remain valid as the "before" evidence. The command path is now
> `… collision_monitor ─ /cmd_vel ─> ros_gz_bridge ─ gz /cmd_vel ─> CmdVelWatchdog ─ gz /cmd_vel_guarded ─> DiffDrive`.
> Crash results with the watchdog, the `rar_move --stop` re-verification and the remaining limits are in
> `docs/CMD_WATCHDOG.md`.

> **Task 7 update (2026-10-18).** The goal checker is now 0.10 m and 0.15 rad (was the upstream 0.25 m and 0.25 rad,
> which let goal_01–03 "succeed" 0.22 m short). `FollowPath` is a `RotationShimController` around the same MPPI, and
> MPPI's horizon is 5.6 s (112 steps). Velocity, acceleration, smoother, footprint, inflation and collision-monitor
> values are unchanged. The results below were measured with the Task 6 configuration and stay valid as such. The
> `test_nav2_bringup.py` regression now runs with the Task 7 configuration. Turning, avoidance and
> different-start scenarios with ground-truth validation: `docs/NAV2_SCENARIOS.md`.

Criteria were pre-registered in `results/task6/PREREGISTRATION.md` before the measured runs. **Two exploratory
amendments** were made after seeing data (§6). The pre-registered versions of the amended checks are still evaluated in every
run as informational checks, and they **fail**.

## 1. Architecture

```
ros2 launch rar_sim_bringup nav2_headless.launch.py
  sim_headless.launch.py   spawn (-2.0, -0.5, yaw 0), Task 5 model (IMU fixed, wheel_separation 0.288), ground truth on
  nav2_bringup/bringup_launch.py   map + params from this package, use_sim_time, autostart,
                                   use_composition False (one process per node), use_respawn False

Command path (single owner of /cmd_vel):
  controller_server (MPPI) ─┐
  behavior_server ──────────┼─ cmd_vel_nav ─> velocity_smoother ─ cmd_vel_smoothed ─> collision_monitor ─ /cmd_vel
  docking_server (remapped) ┘   bounds 0.15 m/s fwd-only,        timeout 0.5 s        (approach polygon)    ─> ros_gz_bridge
                                 0.5 rad/s, 0.5 m/s², 1 rad/s²                                               ─> DiffDrive
TF: map ─(amcl)─> odom ─(DiffDrive via bridge)─> base_footprint ─(robot_state_publisher, URDF)─> base_link ─> base_scan, imu_link, wheels
```

Files:
- `params/nav2_params.yaml`: nav2_bringup 1.3.13 parameters. 13 lines were marked `RAR:` in Task 6 (27 since Task 7), and a
  test enforces that nothing else differs. The changes are the AMCL initial pose, the MPPI and smoother velocity/acceleration bounds, and the smoother
  `velocity_timeout`.
- `maps/tb3_sandbox.{yaml,pgm}`: a byte-identical copy of the nav2_bringup map, with its SHA-256 pinned.
- `launch/nav2_headless.launch.py`.
- `rar_sim_bringup/nav2_checks.py`: pure logic.
- `rar_sim_bringup/nav2_experiment.py`: the `rar_nav2_experiment` CLI.
- Tests: `test/test_nav2_config.py` (13 unit tests in Task 6; 14 since Task 7) and `test/test_nav2_bringup.py` (1 simulation scenario).

**Upstream defect found:** nav2_bringup's `docking_server` publishes directly on `/cmd_vel`. That is a second, unbounded
owner, which skips the smoother and the collision monitor. A node-targeted remap (`docking_server:cmd_vel:=cmd_vel_nav`)
routes it through the chain. After the remap, `/cmd_vel` has exactly one publisher (`collision_monitor`) and one subscriber
(`ros_gz_bridge`), in all 8 measured launches.

## 2. Map, frames and localization (Stage 1)

| Item | Value and evidence |
|---|---|
| Map | `tb3_sandbox`: 384 × 384, 0.05 m, origin (−10, −10, 0), trinary, thresholds 0.65 / 0.196. It is the maintained map for this exact world (nav2_bringup's TB3 simulation uses the same world and spawn). It is a SLAM product, not a rasterisation. 870 occupied cells cover x ∈ [−2.92, 2.73], y ∈ [−2.62, 2.58]. |
| Alignment, pillars | All 9 world cylinders (r = 0.15 m at the ±1.1 m grid) appear as occupied rings. The centroid offsets are at most 0.064 m, with a mean of (+0.029, −0.001) m. The unit test bounds the offset magnitude and mean; rotation was not tested separately. |
| Alignment, live scan | Each run ray-casts the map from the ground-truth `base_scan` pose and compares it with `/scan` (360 beams). Median absolute error 0.052–0.055 m, 82–83 % of beams within 0.10 m, in 8 runs. The signed error is positive in every direction (front +0.015 to +0.019, left +0.044 to +0.049, back +0.064 to +0.068, right +0.066 to +0.070 m). Agreement is about ≤ 0.07 m at this one pose (experimentally demonstrated). **Attribution is a hypothesis:** about one cell of SLAM wall thickness (map obstacles nearer, the conservative direction) plus an x shift of about +0.025 m. That is consistent with the pillar test, but a scanner-offset or spawn-origin error would fit the front/back asymmetry equally. The left/right difference (about 0.02 m), ray-step bias (≤ 0.0125 m) and the 17–19 % of beams off by more than 0.10 m (mean signed error 0.13–0.15 m) are unexplained. All 8 runs used the same pose. |
| Start pose | World (−2.0, −0.5, yaw 0) = launch spawn = AMCL `initial_pose`. This is an **a-priori known start, not global localization.** The odom frame starts at the spawn pose, so map→odom ≈ (−2.0, −0.5, 0). |
| Frames | AMCL publishes map→odom (5 Hz, stamped scan stamp + 1.0 s `transform_tolerance`; 49/49 matched). DiffDrive publishes odom→base_footprint via the bridge (27.4–27.6 Hz; every stamp equals an `/odom` stamp). The URDF publishes the rest. On `/tf` every child frame has exactly one parent, and the odom rate excludes a same-rate duplicate publisher (a low-rate duplicate would not be detected; the `/tf` publisher list was not recorded). AMCL uses `base_footprint`; the costmaps use `base_link` (a fixed URDF offset). |
| Localization quality | After the goal, AMCL vs GT, time-matched, was 4–5 mm and ≤ 0.009 rad. The TF estimate that Nav2 uses was 4–5 mm. **This mostly reflects the exact prior and noise-free odometry over about 0.35 m with one AMCL update; AMCL's scan-matching correction was not tested.** The TF estimate is the same filter output, so it is not an independent second measure. `/amcl_pose` updated only once per goal (`update_min_d` 0.25 m): it is **not** a continuous pose stream, and comparing its last message with the final GT gave 0.10–0.12 m, which is staleness, not error. |
| LiDAR and QoS | `base_scan`, 5 Hz. The publisher is RELIABLE. AMCL, both costmaps and collision_monitor subscribe BEST_EFFORT, which is compatible. There were 0 message-filter drop or TF extrapolation warnings after activation, in every run. |
| Footprint, inflation | `robot_radius` 0.22 m (circular) in Task 6; 0.25 m since Task 8, 0.27 m (provisional) since Task 8.2 (`docs/NAV2_TASK8.md`, `docs/NAV2_TASK8_2.md`) and 0.30 m in the working tree since Task 8.3 (user-selected; **not accepted** by its pre-registered rule, `docs/NAV2_TASK8_3.md`). Inflation radius 0.70 m with cost scaling 3.0, in both costmaps (upstream values). |
| Speed limits | MPPI and smoother: forward 0–0.15 m/s (reversing was never demonstrated), \|ω\| ≤ 0.5 rad/s, 0.5 m/s², 1 rad/s². These match the motion demonstrated in Tasks 4–5 and lie well inside DiffDrive's 0.46 m/s / 1.9 rad/s. |

## 3. Stationary bring-up (Stage 2)

These checks passed in all 8 measured launches: S1, S2, S3, S4 (amended), S5, S6, S7 (amended), S8, S9, S10, S11 and S12.
- All 12 managed lifecycle nodes were active, and `/navigate_to_pose` was available.
- `/map` matched the file cell for cell.
- No motion command was published while stationary.

RTF over the 10 s stationary window read 1.04–1.06. Values above 1 are most likely a measurement artifact of the probe,
not a faster simulation: my Python node's `/clock` reading lagged TF stamps by up to 0.47 s at receipt, because the rclpy
executor drains topics non-chronologically. This was not measured directly against Gazebo's `/world/default/stats`.
During the goal, the RTF measured over about 2.9 s was 0.999. **RTF headroom under Nav2 load was not characterised.**
The amended S7 proves stamp provenance, not freshness: with that much probe skew, its `odom_lag ≤ 0.1 s` part cannot detect
staleness below about 0.5 s. Both lifecycle managers report active 8.6–9.1 s after launch.

## 4. Command freshness and crash behaviour (Stage 3)

**Driver level:** the gz-sim8 DiffDrive has **no** command-timeout parameter. Its only parameters are limits, topics,
frames and geometry. It holds the last command indefinitely.

**Supported freshness mechanism:** `velocity_smoother.velocity_timeout`, set to 0.5 s. A test publisher injected
0.05 m/s on `cmd_vel_nav` for 2 s and then went silent. In 3 of 3 runs:
- a zero arrived on `/cmd_vel` 0.58–0.61 s after the last input (limit 0.75 s);
- ground truth settled 0.66–0.69 s after it, and the robot stayed still;
- the robot moved 0.09 m during the injection, and no further non-zero command followed.

This was measured only at 0.05 m/s straight. Stop latency and distance at the operating limits (0.15 m/s, 0.5 rad/s) are
**unverified**. With the smoother's decel limits they may exceed the 0.75 s bound (an inference, not measured).

**What this does not cover** (characterised in `nav2_crash_0{1..5}`, descriptive):
- **Smoother crash:** with 0.3 rad/s commanded and `velocity_smoother` SIGKILLed, the robot kept rotating at 0.30 rad/s for
  the 8 s observed, in 5 of 5 runs.
- **Lifecycle reaction does not stop the robot:** about 4 s after the kill, `lifecycle_manager_navigation` logged "Have not
  received a heartbeat from velocity_smoother" and "CRITICAL FAILURE ... IS DOWN", and deactivated docking_server,
  waypoint_follower, bt_navigator and **collision_monitor** (the `/cmd_vel` owner). It happened in 5 of 5 runs
  (`launch_nav2_crash_05.log:375-391`). The robot still kept turning at 0.30 rad/s, because deactivation publishes no zero.
  A Nav2 lifecycle shutdown is therefore no stop mechanism for this plant. (An earlier draft of this section said there was
  no reaction; that was wrong, because a truncated log search missed these lines.)
- **Collision monitor crash:** expected to behave the same (it only publishes on input); this was **not** tested.
- **Other failures:** a crash of the bridge, or a freeze of the whole Nav2 stack, also leaves DiffDrive holding the last
  command.
- The smoother timeout is a process-level freshness check for the controller stage only. It is not protection against
  failures of the smoother, the collision monitor, the bridge, the DDS transport or the machine.

**Manual recovery, defect found and fixed:**
- `rar_move --stop`, the documented explicit stop, reported "sent zero velocity" while the bridge never received the zeros.
- That failed in 3 runs (`crash_02`–`04`): no zero arrived, or the robot kept turning.
- **Likely cause** (a hypothesis consistent with `crash_02`–`05`, not isolated): the helper's fresh publisher matched the
  subscribers one way before discovery had completed the other way. It was destroyed about 0.25 s after the first zero, and
  RELIABLE samples that were never acknowledged were discarded. The two fixes below were introduced together, so their
  individual effects are not separated.
- Fix in `manual_motion.py`:
  - wait (≤ 2 s) until every graph-known `/cmd_vel` subscriber is matched; a motion request with no match refuses with exit 6;
  - after the zeros, `wait_for_all_acked` (≤ 2 s);
  - an unmatched or unacknowledged `--stop` now exits 7 instead of 0 (it still sends the zeros).
- With the fix (`crash_05`): the zero was received, the robot settled 0.21 s later, and the yaw rate 1–3 s after the zero
  was 0.0.
- **n = 1**: one run demonstrates the fix. A unit test covers the no-subscriber paths (exit 6, and exit 7 for `--stop`).
  The late/partial-discovery case has no automated test, and the fix still needs repeated crash runs.

**Shutdown after a node crash:** in 5 of 5 crash runs, `lifecycle_manager_navigation` ignored SIGINT and SIGTERM and
`ros2 launch` SIGKILLed it.
- The harness captured its state 4 s after SIGINT (`hang_diag_nav2_crash_0{2..5}.txt`): sleeping, 13 of 17 threads in
  `futex_wait_queue`.
- My hypothesis is a blocked wait on the dead node: its last log line is "Deactivating velocity_smoother". This is
  consistent with the evidence but not verified.
- The 3 goal runs, with no crash, shut down cleanly.

## 5. First autonomous goal (Stage 4)

The goal was (−1.4, −0.5, yaw 0) in `map`, sent from where the freshness test left the robot, about (−1.88, −0.50, 0).

| Run | Result | Time to goal (sim) | Final GT vs goal | Heading error | AMCL vs GT (time-matched) | TF estimate vs GT | Path | Clearance | Max cmd (v, ω) | Stop after result |
|---|---|---|---|---|---|---|---|---|---|---|
| goal_01 | SUCCEEDED | 2.85 s | 0.220 m | −0.003 rad | not recorded (pre-Amendment 2) | not recorded | 0.261 m | 0.571 m | 0.140, 0.004 | settled 0.30 s, last cmd zero |
| goal_02 | SUCCEEDED | 2.96 s | 0.223 m | −0.002 rad | 0.005 m / 0.009 rad | 0.005 m / 0.009 rad | 0.257 m | 0.574 m | 0.135, 0.005 | settled 0.28 s, last cmd zero |
| goal_03 | SUCCEEDED | 2.85 s | 0.227 m | −0.000 rad | 0.004 m / −0.001 rad | 0.004 m / −0.001 rad | 0.253 m | 0.577 m | 0.136, 0.004 | settled 0.30 s, last cmd zero |

- **What "SUCCEEDED" means here:** the robot covered only about 0.26 m of the 0.48 m to the goal. Nav2's goal checker
  (`xy_goal_tolerance` 0.25 m, upstream) accepted it 0.241–0.245 m short at the result, and it coasted to 0.220–0.227 m.
- **Non-discriminating gates:** G2 (0.30 m) cannot fail once G1 SUCCEEDED, since tolerance plus coasting stay below it.
  G5 (30 s against about 2.9 s) and G6 (clearance 0.57 m by geometry) are similarly non-discriminating for this goal.
- The pre-registered limit of 0.30 m holds, but this goal demonstrates the pipeline, not precise arrival.
- Planning (3 plans), feedback (about 280 messages), localization and control all ran.
- Run goal_01 **fails** gate check G4, because of the stale `/amcl_pose` metric (Amendment 2). Runs 2–3 pass every gate check.

## 6. Pre-registration deviations and negative results

- **S4 (scan-vs-map median ≤ 0.05 m):** fails in all runs (0.052–0.055 m). Amendment 1 (exploratory): ≤ 0.075 m and a
  non-negative signed bias.
- **S7 (stamps vs the probe clock):** fails in all runs (map→odom − clock up to 1.45 s), which is a probe artifact.
  Amendment 1 (exploratory): stamps are checked against the source data instead.
- **G4 (last `/amcl_pose` vs final GT ≤ 0.10 m):** fails in all 3 runs (0.102 / 0.122 / 0.111 m), because the metric is
  stale. Amendment 2 (exploratory): time-matched AMCL and the TF estimate.
- **Two development runs** (`results/task6/dev/`) stopped before motion on S4 and S7. They are harness debugging, not
  evidence.
- **Explicit-stop defect:** see §4 (runs `crash_02`–`04` failed; `crash_01`'s explicit-stop measurement is invalid, because
  the probe did not spin while the helper ran).

## 7. Limitations

- The JSONs record no Git revision or code hash, and the code changed between goal_01, goal_02 and the crash series.
- One world, one start pose and one short straight goal at ≤ 0.15 m/s, on an idle machine with software rendering, and
  3 repetitions.
- **Not exercised:** obstacles beyond the static map, the collision monitor's approach polygon, recoveries, longer routes,
  turning goals, and global localization.
- **Not verified:** costmap contents and inflation behaviour, beyond lifecycle state and successful planning.
- **Unmeasured:** RTF headroom; the probe's clock reading is skewed.
- **Not configured:** sensor-noise seeds.
- The open Week 1 items stay open: zero odometry covariance, the post-hoc IMU stamp tolerance, the failed 50 ms LiDAR
  criterion, and the intermittent `gz sim` shutdown hang. The `gz` hang did not recur in Task 6's measured launches, and the
  harness now records group state 4 s after SIGINT if any process is still alive.
- Hold-last-command remains for any failure past the smoother's input. There is still no watchdog at the plant (as of Task 6;
  superseded for the default model by Task 6.1, see the status note at the top and `docs/CMD_WATCHDOG.md`).

## 8. Tests

Full suite after Task 6 (`results/task6/colcon_test_result_task6_run1.txt`, 2026-10-13 15:02-15:08): **75 tests, 0 failures**
via `colcon test-result` (5 min 09 s). That is the 60 earlier tests plus 13 Nav2 config/pure-logic tests, 1 Nav2 simulation
scenario (`test_nav2_bringup.py`, the gated goal run) and 1 `rar_move` no-subscriber test. No `gz sim` shutdown hang and no
leftover processes occurred in this run. A single green run does not show that the intermittent hang is gone.

## 9. Reproduce

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select rar_sim_bringup && source install/setup.bash
ros2 launch rar_sim_bringup nav2_headless.launch.py                      # foreground; Ctrl-C to stop
ros2 run rar_sim_bringup rar_nav2_experiment --mode goal  --run-id my_goal  --domain-id 160 --out results/task6
ros2 run rar_sim_bringup rar_nav2_experiment --mode crash --run-id my_crash --domain-id 161 --out results/task6
```

Each result JSON records the pre-registration, params and map SHA-256 values, package versions, load average, tolerances,
every check with its value, and the shutdown classification.
