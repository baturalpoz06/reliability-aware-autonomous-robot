# Sensor reliability monitoring MVP (Task 10A)

Simulation only. **Passive monitoring:** the monitor reports health; it does not command the robot, does not touch
Nav2's velocity routing, the actuator-side watchdog or the collision monitor, and is **not** an actuator safety
mechanism. Evidence: `results/task10/`.

## 1. Architecture

| Part | File | Role |
|---|---|---|
| Health core (pure Python, no ROS) | `rar_sim_bringup/sensor_health.py` | Per-sensor state machine, timestamp checks, clock-discontinuity handling, structural validators |
| Monitor node | `rar_sim_bringup/sensor_health_monitor.py` (`ros2 run rar_sim_bringup rar_sensor_health`) | Subscribes to LiDAR, IMU, odometry; publishes `diagnostic_msgs/DiagnosticArray` on `/diagnostics` |
| Fault core (pure Python) | `rar_sim_bringup/sensor_faults.py` | Deterministic fault schedules, message corruption, offline replay |
| Fault injector node | `rar_sim_bringup/sensor_fault_injector.py` (`rar_sensor_fault_injector`) | Republishes one live topic, with scheduled faults, onto an isolated `/rar_fault/*` topic (the parameter and the resolved topic after `--ros-args` remapping are both checked) |
| Demo launch | `launch/sensor_health_demo.launch.py` | Live monitor (on `/diagnostics`) + three injectors + a monitor on the faulted topics that reports on `/rar_fault/diagnostics`, so injected faults never reach the production `/diagnostics` (simulation started separately) |

The node only converts messages and times into plain numbers for the core, so every rule below is unit-tested
without Gazebo. Subscriptions use sensor-data QoS (best effort), which is compatible with the bridge's reliable
publishers. The monitor publishes only `/diagnostics` (plus the standard `/rosout`, `/parameter_events`), verified by a
unit test and in the simulation smoke run.

```bash
ros2 run rar_sim_bringup rar_sensor_health --ros-args -p use_sim_time:=true
ros2 launch rar_sim_bringup sensor_health_demo.launch.py        # with sim_headless.launch.py already running
```

## 2. Topics and measured rates

From the Week 1 measurements (`docs/SIMULATION_BASELINE.md`, simulation time); the Task 10A smoke run's live monitor
reported consistent rates.

| Sensor | Topic | Type | Rate | Max gap seen (Week 1) |
|---|---|---|---|---|
| lidar | `/scan` | `sensor_msgs/LaserScan` | 5 Hz | 0.201 s |
| imu | `/imu` | `sensor_msgs/Imu` | 200 Hz | 0.006 s (3 ms physics step) |
| odom | `/odom` | `nav_msgs/Odometry` | 27.8 Hz | (period 0.036 s) |

## 3. Health states and rules

| State | Diagnostic level | Condition (evaluated in this order) | Reason codes |
|---|---|---|---|
| UNKNOWN | WARN | no clock yet; or no message (or none since a clock discontinuity) and still within the startup grace | `NO_CLOCK`, `AWAITING_FIRST_MESSAGE`, `CLOCK_JUMPED_BACKWARD`, `CLOCK_JUMPED_FORWARD` |
| STALE | STALE | no message ever and the grace has passed; or the last arrival is older than `stale_after_s` | `NO_DATA_AFTER_STARTUP_GRACE`, `TIMEOUT` |
| INVALID | ERROR | the latest message is fresh but failed a check | the validator / timestamp problem codes |
| UNKNOWN | WARN | the latest message is valid but fewer than `min_consecutive_valid` (k = 2) valid messages in a row | `INSUFFICIENT_CONSECUTIVE_VALID` |
| UNKNOWN | WARN | would be HEALTHY, but simulation time has not advanced for `clock_stall_wall_s` of wall time (2 s in Task 10A; **0.5 s since Task 10C**, and the check now precedes the k-count) | `CLOCK_STALLED` |
| UNKNOWN | WARN | **Task 10C:** after a clock stall, fewer than k messages newer than the stall | `AWAITING_FRESH_DATA_AFTER_CLOCK_STALL` |
| HEALTHY | OK | fresh and the last k messages valid | `OK` |

- **HEALTHY means "recent and structurally valid", not "accurate".** A biased IMU or drifting odometry that publishes
  finite, well-formed values stays HEALTHY.
- **Recovery:** after INVALID, or after any gap longer than `stale_after_s`, k fresh valid messages are needed. (The
  gap rule was added after a unit test showed that one message after a long dropout restored HEALTHY.)
- **Freshness uses the arrival time** on the monitor's ROS clock (simulation time under `use_sim_time`), not the header
  stamp. The stamp is checked separately: `STAMP_NOT_MONOTONIC` (older than an accepted stamp), `STAMP_IN_FUTURE`
  (leads arrival by > 0.1 s), `STAMP_ZERO` (after the first second), `STAMP_LAG_EXCEEDED` (arrival − stamp > `stale_after_s`).
  Each makes the message invalid.
- **Clock handling** (`MonitorSet`): before the first non-zero clock value everything is UNKNOWN; a backward jump (world
  reset) clears all observations and restarts the grace; a forward jump > 5 s between evaluations makes earlier
  observations count as no evidence (UNKNOWN until new data, STALE after the grace). A **paused** simulation (or a lost
  `/clock`) freezes all ages, so nothing becomes STALE while time stands still. The monitor evaluates on a wall-clock
  timer; once simulation time has not advanced between evaluations for 2 s of wall time it sets `clock_stalled=true` and
  reports any would-be-HEALTHY sensor as UNKNOWN (`CLOCK_STALLED`, level WARN), because frozen ages cannot show
  freshness. STALE and INVALID are kept. (Added after the verification review; clock progress is compared between
  evaluations, not with message arrivals, a defect found by the node-level stall test.) **Superseded by Task 10C**
  (`docs/CLOCK_ROBUSTNESS.md`): bound 0.5 s over at least two evaluations, a `sim_clock` status, and recovery only on
  messages newer than the stall; the Task 10A records above were measured with the 2 s version.
- **The state is sampled, not latched.** It reflects the latest message at each 0.05 s evaluation. A single bad message
  followed by valid ones within one evaluation period (likely at 200 Hz, about 10 IMU messages per tick) is counted in
  `invalid` and `last_problems` but is never reported as INVALID. The minimum fault duration that is guaranteed to be
  visible is about one evaluation period. A worst-since-last-tick latch is a possible extension, not implemented.
- **Reported per sensor:** state, reasons, `age_s` (now − last arrival), `stamp_age_s`, `latency_s` (arrival − stamp),
  observed `rate_hz`, counters, last problems, informational notes, `state_since`, thresholds, `clock_stalled`.

## 4. Thresholds (parameters of the node)

| Sensor | `stale_after_s` | Basis |
|---|---|---|
| lidar | 0.5 | 2.5 nominal periods; 2.5× the max observed gap |
| imu | 0.05 | 10 nominal periods; 8× the max observed gap (the monitor's own Python callback latency dominates at 5 ms periods) |
| odom | 0.15 | about 4 nominal periods |

Other defaults: startup grace 10 s, k = 2, evaluation every 0.05 s (wall), forward-jump threshold 5 s, stall report
after 2 s (Task 10A; 0.5 s since Task 10C). These are initial engineering values from one machine's measured rates, not validated detection limits.

## 5. Structural validation

- **LiDAR (REP 117 aware):** `+inf` (no return) and `-inf` (too close) are valid; NaN is an erroneous beam. Invalid if:
  empty frame id, non-finite metadata, angle span and increment inconsistent, bad range limits, empty ranges, beam
  count ≠ angle-derived count (±1), intensities count mismatch, > 50 % NaN, or no usable value at all (an all-`+inf`
  scan of open space is valid).
- **IMU (REP 145 aware):** a field whose covariance[0] is −1 is "not provided" and skipped. Invalid if: empty frame id,
  non-finite or non-unit orientation (tolerance 0.01), non-finite angular velocity or acceleration, |ω| > 35 rad/s or
  |a| > 157 m/s² (common sensor full scales: plausibility, not accuracy), non-finite covariance.
- **Odometry:** invalid if empty frame or child frame id, non-finite position, non-finite or non-unit orientation,
  non-finite twist, |v| > 5 m/s or |ω| > 20 rad/s, non-finite covariance. An all-zero covariance (a known Week 1 property
  of the DiffDrive plugin) is reported as a note, not a fault.

## 6. Fault injection

Deterministic schedules in simulation seconds: `drop`, `drop_random` (seeded), `corrupt` (lidar: all ranges NaN; imu:
`linear_acceleration.x` NaN; odom: `pose.position.x` NaN), `stamp_offset`. The injector refuses any output topic outside
`/rar_fault/`, so it cannot shadow `/scan`, `/imu`, `/odom` or `/cmd_vel`; the live topics stay untouched and the live
monitor watches them in parallel. `replay()` runs the same schedules offline through the core.

**Not detectable by these checks:** persistent IMU bias, odometry drift or slip, a frozen-but-repeating sensor, a
plausible but wrong scan. They need cross-sensor consistency analysis (future work).

## 7. Results

**Tests (no Gazebo):** 42 new tests on the final source (`test_sensor_health.py` 23, `test_sensor_faults.py` 13,
`test_sensor_health_node.py` 6): initial UNKNOWN, healthy streams, the exact freshness boundary, dropout → STALE with
latency bounds, INVALID handling, recovery, out-of-order and abnormal stamps, clock jumps, pause and clock stall (also
on a node driven by a test `/clock`), sensor independence, seeded reproducibility, ROS wiring, and that both nodes
publish only their declared outputs (also against `--ros-args` remapping) and reference no velocity topic.
Unit-only full suite (`RAR_SKIP_SIM=1`): 231 tests, 0 failures, 27 skipped on the smoke-tested source
(`results/task10/unit_colcon_test_result.txt`); **235 tests, 0 failures, 27 skipped on the final source**
(`results/task10/final_source_r2/unit_colcon_test_result.txt`; all 27 skips are the `RAR_SKIP_SIM` simulation tests).

**Offline core replay** (deterministic, `results/task10/offline/latency_table.md`). These numbers are for the **core
evaluated every 0.01 s with one fixed message phase**, not for the node (which evaluates every 0.05 s; see the smoke
run). Corruption latency depends on the phase of the next message (lidar 0.170 s here, 0.038 s in the smoke run):

| Sensor | Dropout → STALE, from last good message | Corruption → INVALID, from window start | Recovery (k = 2) |
|---|---|---|---|
| lidar | 0.510 s | 0.170 s (next scan) | 0.370 s |
| imu | 0.055 s | 0.000 s | 0.010 s |
| odom | 0.154 s | 0.030 s | 0.040 s |

**Simulation smoke run** (`results/task10/smoke/t10s_02.json`, one run, expectations fixed beforehand in
`results/task10/SMOKE_EXPECTATIONS.md`, source fingerprint `ea03a72e485b`): every expectation met.

| Sensor | Dropout → STALE (from window start) | Corruption → INVALID | Recovery after dropout / corruption |
|---|---|---|---|
| lidar | 0.340 s | 0.038 s | 0.238 s / 0.240 s |
| imu | 0.088 s | 0.040 s | 0.039 s / 0.039 s |
| odom | 0.189 s | 0.040 s | 0.039 s / 0.090 s |

- The live monitor reported no non-HEALTHY status after startup (952 samples per sensor); `clock_stalled` never true.
- Independence: during every window (plus 0.6 s for recovery) the two other sensors had 0 non-HEALTHY samples on the
  faulted monitor (64–144 samples per window). This check was first done by hand and then added to the analysis script
  (version 2) and re-run on the stored records: `results/task10/smoke/t10s_02_reanalysis.json` (original file unchanged).
- Passivity: the five new nodes published only `/diagnostics` or their `/rar_fault/*` topic; zero `/cmd_vel` publishers.
- Shutdown: Gazebo stopped through `/server_control` in 0.56 s, both launches ended on SIGINT with no escalation, no
  leftovers. (One run is no evidence about the Task 9 C7 hang rate.)
- Run `t10s_01` failed before producing data (a launch-parameter bug and a recorder bug, both fixed; `smoke/RUN_NOTES.md`).
  Latencies are sampled at the 0.05 s diagnostic period, so they carry about ±0.05 s of quantization.

**Changes after the smoke run (not smoke-tested in simulation).** The smoke run used fingerprint `ea03a72e485b`; the
final source is `7b92a5c5f4d2` (`results/task10/final_source_r2/`, with per-file SHA-256 in `task10_file_sha256.txt`).
In between (no diff of the intermediate state was stored):
1. Style only (intermediate fingerprint `1cae3a4c3578`, `results/task10/final_source/`): import grouping to the
   repository's flake8 convention, three `dict(...)` generators as comprehensions, four comment lines wrapped.
2. Behaviour, from the verification review: CLOCK_STALLED reporting and clock progress judged between evaluations; the
   injector's resolved-topic check; the faulted demo monitor moved to `/rar_fault/diagnostics`.

The smoke run was **not** repeated (the task allowed at most one). The final source was verified without Gazebo: 42 new
tests, the unit-only suite (235 / 0 / 27), and a Gazebo-free launch of the demo in which the graph showed `/diagnostics`
published only by the live monitor, `/rar_fault/diagnostics` by the faulted monitor, no `/cmd_vel` publisher, and all five
nodes "finished cleanly" on SIGINT (`final_source_r2/demo_graph_check.txt`, `demo_launch_check.log`).

## 8. Limitations

- Freshness and structure only: no accuracy, bias, drift or cross-sensor consistency checks.
- Thresholds are in simulation time and come from one idle machine at real-time factor ≈ 1 without Nav2. The risk is a
  real-time factor above 1 or heavy load, where the Python callback lags further behind simulation time: the IMU
  stamp-lag check (`max_stamp_lag_s` = 50 ms) could then mark valid messages INVALID. The smoke run did not record
  `latency_s`, so that margin is not measured; "callback latency dominates" is a hypothesis.
- Detection latency includes the 0.05 s wall-clock evaluation period and Python executor delay; the state is sampled,
  not latched (section 3).
- An all-`+inf` (or all-`-inf`) scan is HEALTHY. That is correct for open space but is also the signature of a blind or
  occluded LiDAR; telling them apart needs cross-sensor checks. The odometry speed bounds (5 m/s, 20 rad/s) are loose
  plausibility limits, far above the TurtleBot3's 0.26 m/s.
- Equal (duplicate) stamps are accepted; only strictly decreasing stamps are flagged. After a world reset to exactly
  t = 0 the clock reset is noticed only at the first positive clock value.
- The fault injector's windows are in the clock it runs on: under wall time (no `use_sim_time`) the simulation-second
  windows never match and nothing is injected.
- The demo's default sensor topics are relative (`scan`, `imu`, `odom`), so a namespace changes them.
- The node tests use short wall-clock waits (0.3–2 s) and could be timing-sensitive on a heavily loaded machine.
- The startup grace masks a sensor that never publishes for up to 10 s; after a forward clock jump the same grace applies.
- One simulation smoke run; no Nav2 run, no load test, no long-duration test.
- Not a safety mechanism: nothing acts on the diagnostics yet.

## 9. How the future supervisor will consume this

A reliability-aware supervisor (future task) should subscribe to `/diagnostics` (or call the core directly), map the
per-sensor states to navigation modes (e.g. LiDAR STALE/INVALID → stop and hold; odometry INVALID → no motion; IMU
UNKNOWN → degraded), and act **only through the existing safety architecture**: the collision monitor and the
actuator-side watchdog stay the final authority, and the single `/cmd_vel` owner rule is kept. It must treat UNKNOWN
(including `CLOCK_STALLED`) as "not known healthy", never as OK, and must not subscribe to `/rar_fault/diagnostics`,
which carries injected test faults only. This task deliberately leaves that integration point unimplemented.
