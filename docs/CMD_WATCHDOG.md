# Actuator-side command watchdog (Task 6.1)

Simulation safety hardening only. Nothing here is a real-world safety guarantee, and this is not the Week 4
reliability-aware supervisor.

Labels: **implemented** (code exists), **tested** (unit or automated test), **experimentally demonstrated**
(measured runs with raw evidence under `results/task6_1/`).

## 1. Problem and command path (investigated, Stage 1)

Task 6 showed that when the Nav2 `velocity_smoother` is SIGKILLed, the robot keeps turning at the last command. Lifecycle
shutdown does not change that.

| Question | Finding | Evidence |
|---|---|---|
| Final command recipient | ROS `/cmd_vel` (one publisher, `collision_monitor`) → `ros_gz_bridge` (separate process) → gz `/cmd_vel` → gz-sim 8.15.0 `DiffDrive` system inside the `gz sim` process | `docs/NAV2_BRINGUP.md`, bridge config of `nav2_minimal_tb3_sim` |
| Who holds the last non-zero command | `DiffDrive` keeps its target velocity until the next message | Task 6 crash runs |
| Native timeout in this DiffDrive | **None.** The installed plugin exposes only velocity, acceleration and jerk limits, topics, frames, geometry and an `/enable` topic | `strings` of `libgz-sim-diff-drive-system.so` 8.15.0 |
| ros2_control alternative (`diff_drive_controller` has `cmd_vel_timeout`) | `gz_ros2_control` is not installed. Switching would also replace the actuation, odometry and TF chain | `dpkg -l` |
| Buildable project-locally | g++ 13.3, CMake 3.28, gz-sim8, transport13, msgs10 and plugin2 headers and vendor CMake configs are present | no installation needed |

A ROS-only relay would not be enough: if it crashed, DiffDrive would again hold the last command.

## 2. Design (implemented)

```
ros_gz_bridge ─ gz /cmd_vel ─> CmdVelWatchdog ─ gz /cmd_vel_guarded ─> DiffDrive        (all inside `gz sim`)
                                     └─ gz /cmd_vel_watchdog/status (StringMsg)
```

- **Package `src/rar_gz_watchdog`** (ament_cmake) contains:
  - the gz-sim system `rar_gz_watchdog::CmdVelWatchdog` (`src/cmd_vel_watchdog.cpp`);
  - pure logic in `include/rar_gz_watchdog/command_watchdog.hpp`, with no Gazebo dependency and 11 gtest cases.
- **Model `models/turtlebot3_waffle_rar.sdf.xacro`** is the launch default. It is the Task 5 model (`…_imu_sep288`) plus
  the watchdog block, with DiffDrive's `<topic>` changed to `/cmd_vel_guarded`.
  - `test_model_override.py` enforces that these are the only differences, and that the IMU fix and the 0.288 m wheel
    separation are unchanged.
  - The launch file appends the package's `lib/` to `GZ_SIM_SYSTEM_PLUGIN_PATH`.
- **Timing source:** the simulation step (`PreUpdate`, 3 ms), in simulation time, integer nanoseconds. A command
  received between steps is taken at the next step, which stamps it and forwards it.
- **Timeout:** with no valid command for **T = 0.25 s**, the watchdog publishes zero. It repeats the zero every 0.1 s
  while stale. A new valid command resumes forwarding at once; the watchdog does not latch.
  - Why 0.25 s: it is 5 periods of every 20 Hz command producer, and it is half of the smoother's 0.5 s timeout.
- **Message tagging:** every output message carries the step's sim time, the reason (`input`, `initial`, `timeout`,
  `repeat`, `clock_reset`, `invalid_input`) and the watchdog's last-input time.
- **Pause:** sim time stands still, so the deadline does not advance. After unpausing, the remaining budget applies.
- **Clock reset:** if sim time decreases, the watchdog applies zero immediately and drops the old deadline.
- **Invalid input:** a non-finite component means zero, and the deadline is not refreshed. This is unit-tested only.
- **Single owner:**
  - ROS `/cmd_vel`: `collision_monitor` under Nav2 (or one manual or test publisher); the only subscriber is the bridge.
  - gz `/cmd_vel`: the bridge.
  - gz `/cmd_vel_guarded`: the watchdog only.
- **Fails closed (as far as the model's routing goes):** a plugin that does not load, or a configuration the plugin
  rejects, leaves DiffDrive with no command source, so the robot cannot be driven through this path.
  - Task 6.1 showed this once each, for `timeout -1` and for a missing library (Amendment 2, §5).
  - Since Task 6.7 the plugin rejects malformed, out-of-range, missing, repeated and unknown parameters, as well as
    aliased topics (§10). Before Task 6.7 it accepted `0.25s` and `1e9`.
  - This holds only while DiffDrive's input is exclusively `/cmd_vel_guarded` and nothing else publishes there (§7).
  - Experiment check O3 verifies in every run that the watchdog runs exactly when expected. Since Task 6.7 it does
    so from its status topic.

## 3. Failure model

| Failure | Effect on the plant | Status |
|---|---|---|
| Test publisher, Nav2 input publisher, `velocity_smoother`, `collision_monitor` or `ros_gz_bridge` crashes (SIGKILL) | No input reaches the watchdog, so zero follows after T | see §5 |
| A live upstream node that stops publishing | Same as above | see §5 |
| A live publisher that keeps sending a stale or wrong non-zero command | **Not detected.** The watchdog checks transport liveness, not semantic freshness. Unstamped `Twist` carries no source time | limitation |
| The Nav2 controller stalls while the smoother is alive | The smoother keeps publishing its held command until its own 0.5 s timeout; the watchdog sees fresh input and does not act | §5 (Q trials) |
| Another gz-transport publisher on `/cmd_vel_guarded` (e.g. `gz topic -p`) | Bypasses the watchdog | limitation; O1/O2 check that none exists during the trials |
| The watchdog crashes | It is in the same process as the plant, so Gazebo crashes too and the robot stops existing | inferred, not tested |
| The watchdog hangs inside `PreUpdate` | The simulation loop blocks and no physics advances | inferred, not tested |
| Gazebo paused or overloaded (RTF < 1) | Timeout and motion share simulation time, so the motion bound holds in sim time. In wall time, the stop takes 1/RTF longer | only RTF ≈ 1 was tested |
| World reset | Zero at once | unit-tested only |
| DDS or machine failure | Covered only insofar as no command reaches the watchdog | not tested |

**Not crash-safe in general.** These are demonstrated stops for the listed process crashes, in this simulation.

## 4. Pre-registered criteria

`results/task6_1/PREREGISTRATION.md` was written before the measured runs. The run JSONs store its SHA-256.

**Observation layers** are kept separate:

- publication: ROS topics;
- watchdog input: gz `/cmd_vel`;
- actuator receipt: gz `/cmd_vel_guarded`, stamped by the watchdog;
- applied wheel actuation: gz `/joint_states` wheel velocities;
- motion: Gazebo ground truth.

The observer for all plant-side layers uses gz-transport directly, so it keeps working when the bridge is killed. A
zero on a ROS topic never counts as a stop.

**Bounds** (T = 0.25 s, b = v/1 + |w|/2 s):

| Check | Requirement |
|---|---|
| Detection (P3) | ∈ [T, T + 3 ms] |
| Command loss → zero actuation (P5) | ≤ T + 0.10 s |
| Wheels still (P6) | ≤ b + 0.10 s after the zero |
| Ground truth still (P7) | ≤ b + 0.30 s after the zero, and still for ≥ 2 s |
| Residual after the zero (P8) | ≤ 1.5·v²/2a + 0.01 m (rotation analogous) |
| No non-zero command (P10) | none after the zero |
| Single owner (O1/O2) | as defined in the pre-registration |

**Speeds:** plant trials use the `rar_move` limits (0.2 m/s, ±1.0 rad/s), the fastest commands any project tool may
issue. Nav2 trials use the configured Nav2 limits (0.15 m/s, 0.5 rad/s).

## 5. Crash and timeout results (experimentally demonstrated, simulation)

The measured batch has 28 launches (`results/task6_1/wd_*.json`, raw series in `raw_wd_*.json.gz`, table in
`summary.md` for the kill trials). Counting each resume pair as two kill trials plus one resume check, the batch has:

- 40 watchdog-stop trials (30 plant, 5 smoother, 5 collision_monitor);
- 5 smoother-path trials;
- 2 negative controls;
- 5 resume checks;
- 10 explicit-stop trials;
- 3 goal runs.

**Not one of their checks failed.** One more launch, `wd_chain_02`, never became ready (see below) and ran no trial.
Sim-time values below are min–max over all trials.

| Scenario (runs) | n | Cmd | Kill → zero at actuator | Detection | Wheels still after zero | GT still after zero | Residual after zero | Residual after kill |
|---|---|---|---|---|---|---|---|---|
| Source SIGKILL, forward (`wd_plant_0x`) | 5 | 0.2 m/s | 0.237–0.246 s | 0.252 s | 0.216–0.228 s | 0.264–0.276 s | 0.020–0.023 m | 0.068–0.071 m |
| Source SIGKILL, +rotation | 5 | +1.0 rad/s | 0.246–0.249 s | 0.252 s | 0.495–0.513 s | 0.594–0.600 s | 0.249–0.264 rad | 0.495–0.501 rad |
| Source SIGKILL, −rotation | 5 | −1.0 rad/s | 0.240–0.249 s | 0.252 s | 0.495–0.516 s | 0.597–0.606 s | 0.255–0.264 rad | 0.495–0.510 rad |
| Resume, then source SIGKILL again | 10 | +0.5 rad/s | 0.240–0.249 s | 0.252 s | 0.249–0.279 s | 0.330–0.345 s | 0.062–0.069 rad | 0.183–0.194 rad |
| `ros_gz_bridge` SIGKILL (source still publishing) | 5 | 0.2 m/s | 0.240–0.246 s | 0.252 s | 0.204–0.231 s | 0.261–0.276 s | 0.020–0.023 m | 0.068–0.072 m |
| Nav2 `velocity_smoother` SIGKILL (`wd_smoother_0x`) | 5 | +0.5 rad/s | 0.255–0.288 s | 0.252 s | 0.246–0.279 s | 0.330–0.345 s | 0.062–0.069 rad | 0.192–0.212 rad |
| Nav2 `collision_monitor` (final `/cmd_vel` publisher) SIGKILL (`wd_chain_0x`) | 5 | 0.15 m/s | 0.225–0.267 s | 0.252 s | 0.168–0.177 s | 0.216–0.225 s | 0.011–0.013 m | 0.045–0.051 m |
| Nav2 input (`cmd_vel_nav` source) SIGKILL, live smoother | 5 | 0.15 m/s | 0.792–0.834 s (smoother's ramped zero, reason `input`) | – | before the final zero | 0.015–0.063 s | 0 | 0.094–0.103 m |

**What the table shows:**

- **Detection:** every watchdog stop was issued 0.252 s after the watchdog's last input, which is T plus one 3 ms step.
  The independent observer agrees within 3–6 ms.
- **Kill → zero below T:** this is expected. The source's last message precedes the observer's kill timestamp by up to
  one 50 ms period. Above T means a last message was still in flight after the kill.
- **Braking:** residual motion after the zero matches constant-deceleration kinematics at DiffDrive's limits.
  - 0.2 m/s: 0.020–0.023 m, against v²/2a = 0.020 m.
  - 1.0 rad/s: 0.249–0.264 rad, against 0.25 rad.
- **After the stop:** no non-zero actuator command, and no creep (≤ 0.005 m, ≤ 0.01 rad over the last 2 s).
- **Through Nav2's lifecycle reaction:** in the 8 s Nav2 observation windows the robot stays still while
  `lifecycle_manager_navigation` detects the dead node (~4 s) and deactivates the stack. In Task 6, this was the phase
  where the robot kept turning.
- **Resume:** a fresh command moved the plant again. The yaw rate reached 0.9·w 0.291–0.300 s after the first new
  command (limit 1.5 s).
- **Negative control** (`wd_control_01..02`, no-watchdog model): the robot was still at 0.200 m/s 4 s after the source
  SIGKILL, so the test discriminates.
- **Ownership:** in every trial, ROS `/cmd_vel` had exactly one live publisher (the test source, or `collision_monitor`)
  and one subscriber (the bridge). gz `/cmd_vel` and `/cmd_vel_guarded` had one publisher each.
  - The per-launch `gz topic -i` check showed `/cmd_vel_guarded` published only by the Gazebo server process (O2).
  - The watchdog loaded exactly when the model contained it (O3).
- **Ordinary navigation** (`wd_goal_01..03`, Task 6 gates unchanged): all 3 goals SUCCEEDED and every gated Task 6 check
  passed. Nav2 commands passed through the watchdog (54–56 non-zero messages), with **0 watchdog timeouts while the goal
  was active**. The drive input was zero after the result.
  - The Task 6 smoother-freshness stage still stopped the robot: zero on `/cmd_vel` after 0.567–0.591 s, ground truth
    settled 0.648–0.666 s after the last input.
  - The three pre-registered Task 6 checks that were amended (S4, S7, G4) **still fail** in their original form, as
    before.

**Negative results and deviations:**

- **`wd_chain_02` readiness failure.** Nav2's navigation lifecycle manager never became active. While being configured,
  `collision_monitor` logged `failed to send response to /collision_monitor/change_state (timeout)`
  (`results/task6_1/launch_wd_chain_02.log:276`). The harness stopped at its 120 s readiness gate before any motion.
  - This is the first such Nav2 bring-up failure in this project: 1 of 16 measured Nav2 launches in Task 6.1
    (5 smoother, 6 chain, 3 goal, 2 stop), versus 0 of 8 in Task 6. Its cause is not known.
  - The run is kept. Amendment 1 adds one replacement run, `wd_chain_06`, which passed. No criterion changed.
- **Shutdown after a Nav2 node crash.** In all 12 Nav2 launches with a node SIGKILL (5 smoother, 5 chain, 2
  stop-under-Nav2), and also in `wd_chain_02` (whose manager never finished configuring), `lifecycle_manager` ignored
  SIGINT and SIGTERM and was SIGKILLed by `ros2 launch`. The 3 goal runs shut down cleanly. This is the known Task 6 hang, now also seen after a `collision_monitor` kill. Cleanup was complete in
  every run.
- **Failed batch launches before the measured batch.** Two attempts died instantly (a `set -u` ordering bug in
  `run_batch.sh`; no experiment ran). See `results/task6_1/batch_failed_attempts.txt`.
- **Exploratory harness defects** (listed in PREREGISTRATION.md §5). One exploratory trial drove the robot into a pillar
  because the slow ownership query extended the drive; the validity check P1 caught it. Exploratory runs are not
  evidence.
- **Amendment 2** (after the independent review, written before its runs):
  - Fail-closed: with an invalid `<timeout>` (`wd_failclosed_invalid_01`) or a missing plugin library
    (`wd_failclosed_missing_01`), a 0.2 m/s source reached gz `/cmd_vel` (63 and 60 messages). Nothing was published on
    `/cmd_vel_guarded`, the robot moved 0.000 m and 0.000 rad, and the log reported the defect. **n = 1 each.**
  - False-trip margin: in `wd_goal_04` (SUCCEEDED, all gated checks pass), the largest gap between commands forwarded
    during the goal was **0.081 s** against T = 0.25 s. That is one short goal (about 2.8 s) on an idle machine. The
    margin under CPU load, longer routes and Nav2 behaviours (spin, backup, replanning) is **not measured**.
  - The plugin was rebuilt after the measured batch. It has two teardown and robustness changes (transport node destroyed
    first; a never-set guard), so the batch evidence comes from the previous binary. The Amendment 2 runs and suite run 2
    use the new one.
- **Timing and observation caveats** (from the review):
  - `t_kill` is sampled before the `pgrep` and `kill` subprocess, so kill → zero carries roughly ±50 ms of uncertainty
    for named-process kills.
  - P2 and P3 use the watchdog's own stamps. P4, the observer receipt time, is the independent timing check.
  - The braking bounds P8 and P9 have about 40 % headroom, so they would miss a moderate regression in braking.
- **Not tested:** a kill during acceleration or with combined v and w; a SIGKILL of `controller_server`, `bt_navigator`
  or `behavior_server` (they sit upstream of the smoother); a stopped but alive process (SIGSTOP).
- **O2 limit:** O2 cannot rule out DiffDrive also subscribing to gz `/cmd_vel`, because it shares the process with the
  watchdog. The evidence against such a bypass is behavioural: in every bridge or source kill, the robot stopped.
- **Repetition is not independence.** Physics is deterministic, so the repetitions show harness, discovery and
  process-handling repeatability, not physical variability. RTF ≈ 1, on an idle machine.

## 6. Explicit stop, `rar_move --stop` (Stage 5)

**Delivery semantics (implemented).** A match between publisher and subscriber, an acknowledgment from every RELIABLE
reader (the bridge) and an actual stop are three different things, and the helper now distinguishes them:

| Exit | Meaning |
|---|---|
| 0 | the zeros were acknowledged **and** the robot was confirmed stationary: `/odom` twist (DiffDrive's estimate from wheel joint motion) ≤ 0.005 m/s and ≤ 0.01 rad/s for 0.5 s of sim time, within 3 s |
| 3 | no `/clock`, for example because the bridge is down (zeros are still sent) |
| 7 | no matched or acknowledged delivery |
| 8 | delivered, but the robot was not confirmed stationary (another publisher overrides the zero, or there is no odometry) |

The odometry check is the helper's own criterion. It is not ground truth, which a real robot would not have; the
experiments check ground truth independently. Unit tests cover exit 0 with stationary odometry, exit 8 with moving
odometry, exit 8 with no odometry, and the earlier no-subscriber paths (exits 6 and 7).

**Results (experimentally demonstrated).** All trials use the no-watchdog model, so the helper alone must stop the robot.
The robot was turning at 0.5 rad/s with no live publisher.

- **Plant only:** 6 trials (`wd_stop_plant_01..03`), with `--stop` started 0, 0.3, 1, 2 or 3 s (wall) after the source
  SIGKILL.
- **Under Nav2 load:** 2 trials (`wd_stop_nav2_01..02`), after a smoother SIGKILL, with `--stop` started after 1 s and
  after 4 s (during the lifecycle manager's reaction). This is the Task 6 failure condition.
- **Outcome:** **8 of 8 exited 0.** In each, a zero reached the DiffDrive input, ground truth was still 0.336–0.348 s
  later, and the helper exited only after ground truth was still.
  - Under Nav2 it warned that `collision_monitor` also publishes `/cmd_vel`, which is correct: that node is present but
    silent.
- **Negative trials:**
  - Competing live publisher (`wd_stop_competing_01`): exit 8, and the robot was in fact still turning.
  - Bridge SIGKILLed (`wd_stop_no_bridge_01`): exit 3, because `/clock` comes through the same bridge. No zero reached
    the drive, and the robot kept turning.

**Limitations of the helper.**

- **Latency:** from invocation until its zero reaches the drive takes **1.0–2.9 s of sim time**. That is Python and rclpy
  start-up, the `/clock` wait and DDS matching. This is not an emergency stop: with the default model, the watchdog
  stops the robot long before `--stop` could.
- **Competing publishers:** it cannot stop a robot while another live publisher commands it. It reports that case
  (exit 8) instead of claiming success.
- **Ghost publishers after a crash:** a SIGKILLed publisher stays in the ROS graph for tens of seconds until its DDS
  lease expires. This was observed in every multi-trial plant run; the lease length was not measured. During that time,
  a motion request by `rar_move` would refuse with exit 4 (inferred from the code path, not run). `--stop` only warns.
- **Sample size:** 8 positive trials with varied timing. Discovery delays were varied only through the start time and
  the Nav2 load, not injected.

## 7. Remaining unsafe or unverified behaviour

- A live publisher that keeps sending a stale or wrong command is not detected: the watchdog checks liveness, not
  semantics. This is Week 4 supervisor scope.
- Another gz-transport publisher on `/cmd_vel_guarded` would bypass the watchdog. Nothing prevents it; checks O1/O2 only
  verified that none existed during the trials.
- Only RTF ≈ 1 on an idle machine was tested. Overload, a paused simulation, a world reset and invalid (NaN) commands
  are unit-tested in the pure logic only. A watchdog crash or hang, and a Gazebo crash, are not tested; their effects in
  §3 are inferred.
- DiffDrive's own limits (0.46 m/s, 1.9 rad/s) are not an approved operating point and were not tested.
- **Configuration (Task 6.7, §10).**
  - The 0.5 s maximum timeout is a layering policy: never slower than the smoother's freshness timeout. Its
    stop-time argument is a model prediction (braking at 0.46 m/s was never measured), and it assumes the collision
    monitor was correct before it died.
  - Only `1e9` among the out-of-range values was run in simulation; the boundaries are unit-tested.
  - Namespaced models (a non-empty `namespace`) are untested.
  - The exception handlers and the partial advertise/subscribe failure branch in `Configure` are implemented but
    were never exercised.
  - An exception in `PreUpdate` is not caught.
  - The configuration check cannot see a DiffDrive that is left on `/cmd_vel`, or another publisher on
    `/cmd_vel_guarded`. Only the model tests and O2 cover these.
- The watchdog is not latching. Any fresh command resumes motion at once, which is Nav2-compatible but not a safe-stop
  state.
- Nav2 bring-up can fail intermittently (`wd_chain_02` and suite run 3: a lifecycle `change_state` response timeout,
  cause unknown). The full test suite is not reliably green (§9). After a Nav2 node crash, `lifecycle_manager`
  still hangs on shutdown (12 of 12).
- The open Week 1 items are unchanged:
  - the pre-registered 50 ms LiDAR stamp-lag criterion failed;
  - the IMU stamp tolerance was set post hoc;
  - odometry covariance is zero;
  - `gz sim` intermittently hangs on shutdown.
- The exploratory Task 6 amendments (S4, S7, G4) also stand; their original forms still fail.

## 8. Reproduce

```bash
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
bash results/task6_1/run_batch.sh                    # the measured batch (~25 min); writes results/task6_1/wd_*.json
python3 results/task6_1/summarize.py                 # summary.json / summary.md from the JSONs
ros2 run rar_sim_bringup rar_watchdog_experiment run --mode plant --run-id my_plant --domain-id 170 --out /tmp/wd
gz topic -e -t /cmd_vel_watchdog/status             # live watchdog state (same GZ_PARTITION as the launch)
```

Each JSON records:

- the pre-registration hash, Git HEAD and dirty flag, and SHA-256 of the harness, check and helper code and of the
  model;
- package versions and load average;
- every check with its value and limit;
- process kills (PIDs, and whether each was still alive afterwards);
- the shutdown classification.

## 9. Tests

- **`rar_gz_watchdog`:** 11 gtest cases on the pure logic:
  - deadline exactly at T and within one step;
  - one timeout per loss, then repeats;
  - resume; invalid input; clock reset; paused simulation; large jump.
  - Since Task 6.7, also 14 cases on configuration validation (`test_watchdog_config`) and 5 on topic
    canonicalisation against the installed gz-transport (`test_gz_topic`). See §10.
- **`rar_sim_bringup` unit tests:**
  - `test_watchdog_checks.py` (12): metrics and checks on synthetic series, including a held command, a late zero and a
    non-zero after the zero;
  - `test_model_override.py`: the watchdog model is the Task 5 model plus only the watchdog block; its timeout and
    acceleration limits equal the constants used by the checks;
  - `test_manual_motion_ownership.py`: `--stop` exits 0, 8 and 8.
- **Simulation tests:**
  - `test_watchdog_sim.py`: the `plant` mode and the `smoother` mode, every check required. Since Task 6.7 also
    `chain` (collision-monitor kill), six fail-closed variants, the `valid_control` positive control and the
    no-watchdog negative control (§10);
  - `test_nav2_bringup.py`: additionally requires N1–N3.
- **Coverage change:** `test_wheel_separation_regression.py` still runs Task 5 config B (`sep288`, the default model
  without the watchdog). The default model's motion is exercised by the baseline and watchdog simulation tests.
- **Full suites:**
  - Run 1 (`results/task6_1/colcon_test_result_task6_1_run1.txt`, 11:30–11:38, batch binary): **103 tests, 0 errors,
    0 failures** via `colcon test-result` (exit 0).
  - Run 2 (`…_run2.txt`, rebuilt plugin, 11:40–11:48): **103 tests, 2 failures** (exit 1). Both are shutdown failures;
    every functional check passed. Evidence: `results/task6_1/suite_run2_failures/`.
    - `test_watchdog_sim::…smoother_crash…`: the watchdog stop passed every check. On shutdown, 12 Nav2 processes
      received SIGINT, entered `rcl preshutdown` and blocked; they were SIGKILLed after SIGTERM. SIGINT arrived while
      `lifecycle_manager_navigation` was stuck deactivating the dead smoother. This is a broader form of the known
      post-crash hang (hypothesis: the nodes block in transitions owed to the stuck manager).
    - `test_wheel_separation_regression`: the intermittent **`gz sim` SIGINT hang** (Week 1 item 7) **recurred**, in
      the same test where it was first seen in Task 5. That test runs the no-watchdog `sep288` model, so the plugin is
      not involved. Its cause is still unknown.
  - Run 3 (`…_run3.txt`, rebuilt plugin, 11:49–11:58): **103 tests, 1 failure** (exit 1). Evidence:
    `results/task6_1/suite_run3_failures/`.
    - `test_watchdog_sim::…smoother_crash…` stopped at its readiness gate. `smoother_server` logged
      `failed to send response to /smoother_server/change_state (timeout)` and Nav2 navigation never became active.
      This is the same bring-up defect as `wd_chain_02`.
  - **Task 6.2 follow-up** (`docs/STABILITY.md`): the causes of these failures were diagnosed and mitigated. On the
    final source, three consecutive suites passed (107 tests each).
  - **At Task 6.1, the suite was therefore not reliably green.** Over 3 runs: 1 green; 3 failures, all in start-up or shutdown and none
    in a watchdog, stop or navigation check.
    - Nav2 bring-up readiness failures: 2 in about 23 Nav2 launches in Task 6.1 (16 measured, 1 Amendment 2, 6 in
      suites), against 0 of 8 in Task 6. The difference is not statistically meaningful. Whether the watchdog model
      contributes is unknown. It adds no ROS participant, which makes a contribution unlikely, but that was not tested.
    - The assertions were **not** relaxed.

## 10. Configuration validation and safety regressions (Task 6.7)

Simulation only. Criteria were written before any change or measured run (`results/task6_7/PREREGISTRATION.md`,
including Amendment 1, which came from the pre-campaign safety review pass).

**Defects fixed:**

- `timeout` had no upper bound: `1e9` was accepted.
- The sdformat parse flag was ignored: `0.25s` was accepted as 0.25.
- A positive timeout below 0.5 ns would have reached a throwing constructor in `Configure`. This was not run.
- Topic names were compared as written. `cmd_vel_guarded` and `/cmd_vel_guarded/` are the same gz topic, so the
  watchdog could have been configured to consume its own output.

Pre-fix evidence (old binary `e27f281b`, `results/task6_7/prefix/`): `0.25s` and `1e9` were both accepted, and a live
0.2 m/s source then moved the robot 0.58 m. This shows the configurations were accepted. It does not show a held stale
command, which was not exercised.

**Bounds (basis in the pre-registration §2):**

| Parameter | Bound | Basis |
|---|---|---|
| `timeout` | 0.01 s ≤ T ≤ 0.5 s, required | **Maximum (policy):** never slower than the smoother's 0.5 s freshness timeout that the watchdog backs up. **Cross-check (model prediction, not measured):** at DiffDrive's 0.46 m/s cap with 1 m/s² braking, T + 0.46 s ≤ 1.2 s, the collision monitor's approach horizon (needs T ≤ 0.74 s). **Minimum:** resolution only (three 3 ms steps). **Default:** 0.25 s, unchanged; 3.1 × the largest measured command gap of 0.081 s |
| `zero_repeat_period` | 0.01 s ≤ value ≤ T | a lost zero must be re-sent within one more timeout. Optional, default 0.1 s, which must also satisfy the bound |
| `status_period` | 0.01 s ≤ value ≤ 10 s | diagnostics only. Optional, default 0.5 s |

Worst cases at `T_max`, predicted by v·T + v²/(2a): at Nav2's 0.15 m/s limit, 0.086 m of travel and a 0.65 s stop; at
0.46 m/s, 0.336 m and 0.96 s. The measurement at 0.2 m/s with T = 0.25 s matches the model (0.07 m).

**Rules** (`include/rar_gz_watchdog/watchdog_config.hpp`, `gz_topic.hpp`):

- Numbers are parsed strictly and locale-independently: the whole text, apart from surrounding whitespace, must be one
  number. They must be finite and inside the bounds.
- `timeout` and `output_topic` are required. A parameter given explicitly but invalid is never replaced by a default.
- Repeated elements and unknown elements are rejected.
- Topics must be valid as written: no repair, and no whitespace or control characters inside the name. Surrounding
  whitespace is trimmed first; DiffDrive is not known to trim, which is untested. Topics must be pairwise different as
  gz-transport resolves them.
- On any violation, or any exception while configuring, the plugin logs every reason at error level ("invalid
  configuration: …") and stays inert: nothing advertised, nothing subscribed, and `PreUpdate` does nothing. The status
  topic is then silent.

**Final campaign** (`results/task6_7/campaign/`, `summary.md`):

- Source fingerprint `810ba935…`, plugin `29b3378b…`, unchanged after the campaign. The fingerprint differs from the
  last dev runs (`dev2_*`, `09a7…`) because of one change after them: `test_watchdog_sim.py` was made to expect O2 in
  the positive control. The plugin and harness hashes are equal between the two.
- 30 runs, sequential, with the three repetitions interleaved and no retries.
- Physics is deterministic, so repetitions are repeats, not independent samples.

| Scenario | Runs | Result |
|---|---|---|
| Fail closed: `timeout -1`, `0.25s`, `1e9`, `<timeout>` missing, input aliasing output, plugin library missing | 6 × 3 | every F0–F4 and O3 check passed. Ground-truth displacement 0.000 m, 0 messages on `/cmd_vel_guarded`, status silent. Each run logged the specific cause: `'-1' is outside [0.01, 0.5] s`, `'0.25s' is not a number`, `'1e9' is outside …`, `<timeout> is required`, `topics must be pairwise different`, `Failed to load system plugin` (F3 itself matches only the generic text). For fail-closed variants, O3 (status topic) is the same observation as F4 |
| Positive control `valid_control` (same trial, unmodified model) | 3 | moved 0.580–0.581 m; 60 messages on `/cmd_vel_guarded`; O2 single publisher |
| Negative control (no-watchdog model, isolated launch) | 3 | after the source kill the robot kept 0.2 m/s and travelled 0.803–0.806 m; no zero |
| Collision-monitor SIGKILL at 0.15 m/s (`chain`) | 3 | watchdog zero 0.216–0.258 s after the kill; 0.044–0.051 m of travel; every P check passed. The preceding input-source kill was stopped by the smoother (0.80–0.83 s), as before |
| `plant` (source and bridge kills, rotations, resume) | 1 | every check passed. Forward kill → zero 0.243 s, 0.071 m; bridge kill 0.237 s, 0.070 m |
| `smoother` kill | 1 | every check passed (0.279 s) |
| Nav2 goal | 1 | SUCCEEDED; every gated check passed |

- **Safety verdict:** 30 of 30 passed.
- **Shutdown verdict:** 28 of 30. Two runs (`c67_fc_malformed_timeout_03`, `c67_fc_valid_control_02`) are in the
  pre-declared symptom class "gz service-stop hang". It is unattributed; its symptom matches `docs/STABILITY.md` §3
  mode 2, and the class is defined by symptom, so a plugin-teardown deadlock would look the same:
  - `/server_control` replied true, but gz did not exit;
  - gz ignored SIGINT and SIGTERM and was SIGKILLed;
  - every other process exited cleanly.

  All four occurrences in Task 6.7:
  - `c67_fc_malformed_timeout_03`: plugin inert;
  - `c67_fc_valid_control_02`: plugin active;
  - `dev/pytest_dev_01/…/pytest_wd_failclosed_missing_timeout`: plugin inert;
  - `prefix/prefix_oversized_timeout`: old binary, active.
  The two campaign captures show the same thread-state signature (8 futex, 2 epoll and 3 poll waits). Without the
  shim there are no backtraces (`campaign/hang_diag/`). That the Task 6.7 change is unrelated is therefore likely
  but not proven: an inert plugin has almost nothing to tear down, but plugin involvement is not excluded.
- **Hang distribution:** all hangs seen in Task 6.7 were in short `sim_headless` runs. Counting dev and pre-fix runs,
  that is 4 of 41 `sim_headless` launches outside the suite; none occurred in this task's Nav2 runs or in the final
  suite.
- **Transient stall:** in `c67_chain_01`, `planner_server` and `bt_navigator` were still alive 2.5 s after SIGINT
  (`campaign/hang_diag/hang_launch_c67_chain_01.txt`). They then exited without escalation, and `shutdown_ok` is true.
- **gtest records:** `campaign/exits.txt` records only two of the three gtest binaries; the campaign script's list
  missed `test_gz_topic`. All three ran in the suite (`colcon_test_task6_7.log`).

**Full suite after the campaign:** `colcon test-result` reported **140 tests, 0 errors, 0 failures, 0 skipped**
(exit 0). That is 30 gtest cases, 107 pytest cases (25 simulation tests) and 3 CTest entries
(`results/task6_7/colcon_test_result_task6_7.txt`).

- This was one suite run. Because the fail-closed tests keep the strict shutdown assertion, the gz service-stop hang
  will occasionally fail a suite: the one dev-pass failure of this kind is recorded in `results/task6_7/dev/`.
- No test retries anything. Suite reliability is **unverified** (one suite run). At the observed hang rate, a suite
  without a hang is not the expected outcome, so do not describe the suite as reliably green.

**Not shown or not tested:**

- the `catch` and partial advertise/subscribe paths in `Configure`;
- out-of-range values other than `1e9` in simulation;
- namespaced models: `CanonicalGzTopic` is expected to accept names such as `/robot1/cmd_vel`, but no test covers
  them. A namespace ending in `/` would make the plugin inert (fail closed, losing availability);
- an exception in `PreUpdate`;
- the hazard of a held stale command under a too-large timeout (the fix prevents the configuration, and the
  rejection is what was tested);
- any real robot.

**Follow-ups (open):**
- Quantify the suite's flake rate, or report the shutdown verdict of the simulation tests separately while keeping
  the safety assertions strict.
- Rename `test_nav2_launch_cannot_select_the_no_watchdog_model`: it only checks the launch default, because
  `robot_sdf:=` still selects any model.
- Unit tests for empty optional topics, input/status aliasing and namespaced names.
- Pre-fix runs for the other variants.
- Include `test_gz_topic` in the campaign's gtest list.
- A backtrace of the gz service-stop hang (needs the diagnostic shim).
